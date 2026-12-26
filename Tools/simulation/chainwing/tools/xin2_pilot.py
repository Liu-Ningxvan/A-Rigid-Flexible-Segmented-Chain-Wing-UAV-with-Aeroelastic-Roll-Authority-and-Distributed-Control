"""Small, loopback-only helpers for optional Xin2 SITL missions."""
import csv
import socket
import sys
import time
from pathlib import Path
from threading import Event, Thread

from pymavlink import mavutil
from pymavlink.dialects.v20 import common as MAV
from sitl_session import read_session

RUNTIME = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RUNTIME / "external_deps/scripts"))
from flight_test_dashboard import Dashboard
from stage5_telemetry import MODES


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def require_loopback():
    if {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Requires a dedicated SITL loopback namespace. Use tools/xin2_isolated.sh.")


def launch_ready(proc, run, mode):
    deadline = time.monotonic() + 115
    while not (run / "ready").exists():
        if proc.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError("Launcher did not reach ready")
        time.sleep(.15)
    data = read_session(run)
    if data.get("test_gcs_ports") != [18670, 14650] or data["arch_mode"] != mode:
        raise RuntimeError("Expected a matching isolated test session")


LOW,HIGH=1000,1900

class RawSwitch:
    def __init__(self, channel):
        require_loopback()
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',14650))
        self.sock.setblocking(False)
        self.tx=MAV.MAVLink(self,srcSystem=252,srcComponent=190)
        self.rx=MAV.MAVLink(None)
        self.rx.robust_parsing=True
        # [Chainwing Xin2] 隔离滑跑夹具使用 CH7 单独授权，CH6 校零开关保持独立。
        self.pivot_pwm=LOW
        self.pwm=LOW
        self.channel=channel
        self.stop=Event()
        self.text=[]
        self.errors=[]
        self.worker=Thread(target=self.service,name='rc-switch')
        self.worker.start()

    def write(self,payload):
        return self.sock.sendto(payload,('127.0.0.1',18670))

    def service(self):
        last=0.
        while not self.stop.is_set():
            try:
                now=time.monotonic()
                if now-last>.25:
                    self.tx.heartbeat_send(MAV.MAV_TYPE_GCS,MAV.MAV_AUTOPILOT_INVALID,0,0,MAV.MAV_STATE_ACTIVE)
                    last=now
                channels=[1500,1500,1000,1500,1000,LOW,1000,1000]
                channels[6]=self.pivot_pwm
                channels[self.channel-1]=self.pwm
                self.tx.rc_channels_override_send(1,1,*channels)
                while True:
                    try: data,origin=self.sock.recvfrom(65535)
                    except BlockingIOError: break
                    if origin!=('127.0.0.1',18670): continue
                    for msg in self.rx.parse_buffer(data) or ():
                        if msg.get_type()=='STATUSTEXT':
                            self.text.append(str(msg.text).rstrip(chr(0)))
            except OSError as error:
                self.errors.append(str(error))
            self.stop.wait(.026)

    def close(self):
        self.stop.set()
        self.worker.join(2)
        self.sock.close()

class Rig:
    def __init__(self, run):
        require_loopback()
        self.run = run
        self.dash = Dashboard(run)
        self.link = mavutil.mavlink_connection('udpin:127.0.0.1:14540',
                                               source_system=251, source_component=190)
        # One simulation second between heartbeats can exceed 8 s of wall time on a loaded host.
        beat = self.link.wait_heartbeat(timeout=30)
        if beat is None or beat.get_srcSystem() != 1:
            self.link.close()
            self.dash.close()
            raise RuntimeError('C0 MAVLink heartbeat missing')
        self.axes = (0, 0, 0, 0)  # pitch, roll, throttle, yaw
        self.last_heartbeat = 0.
        self.inbox, self.events, self.trace = [], {}, []

    def tick(self):
        now = time.monotonic()
        if now - self.last_heartbeat > .25:
            self.last_heartbeat = now
            self.link.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, MAV.MAV_STATE_ACTIVE)
        self.link.mav.manual_control_send(1, *self.axes, 0)
        self.inbox = []
        for _ in range(500):
            msg = self.link.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() == 1:
                self.inbox.append(msg)
        self.dash.sample()
        frame = self.dash.live_envelope()
        if frame is not None and (not self.trace or frame[0] > self.trace[-1][0]):
            self.trace.append(frame)
        time.sleep(.022)

    def wait(self, condition, desc, timeout=12.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.tick()
            answer = condition()
            if answer:
                return answer
        raise RuntimeError('Timeout waiting for ' + desc)

    def advance(self, seconds):
        deadline = self.clock() + seconds
        self.wait(lambda: self.clock() >= deadline, f'{seconds:g} seconds of Gazebo time', max(8, seconds*4))

    def clock(self):
        frame = self.dash.live_envelope()
        return frame[0] if frame is not None else 0.

    def all(self, test):
        return all(self.dash.telemetry.fresh(i) and test(self.dash.telemetry.boards[i]) for i in range(5))

    @property
    def c0(self):
        return self.dash.telemetry.boards.get(0, {})

    def cmd(self, command, p1, p2=0):
        self.link.mav.command_long_send(1, 1, command, 0, p1, p2, 0, 0, 0, 0, 0)
        ack = self.wait(lambda: next((m for m in self.inbox if m.get_type() == 'COMMAND_ACK'
                                      and m.command == command), None), f'command {command} acknowledgement')
        if ack.result != MAV.MAV_RESULT_ACCEPTED:
            raise RuntimeError(f'C0 refused command {command}, result {ack.result}')

    def mode(self, main, expected):
        self.cmd(MAV.MAV_CMD_DO_SET_MODE, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main)
        self.wait(lambda: self.all(lambda r: r['mode'] == expected), f'five board mode {MODES[expected]}')
        return dict(mode=MODES[expected], time_s=self.clock(),
                    nav_states=[r['nav_state'] for _,r in sorted(self.dash.telemetry.boards.items())])

    def close(self):
        self.link.close()
        self.dash.close()
        if self.trace:
            with (self.run/'smoke_envelope.csv').open('w',newline='') as f:
                csv.writer(f).writerows(self.trace)


class Pilot(Rig):
    def note(self,name,**values):
        self.events[name]=dict(time_s=self.clock(),**values)
        print(name,self.events[name],flush=True)

    def calibrate(self,wire):
        self.wait(lambda:self.all(lambda r:r['mask']==31 and not r['armed'] and r['attitude_ok']),
                  'five locked boards with valid EKF and CAN',timeout=30)
        self.wait(lambda:self.dash.live_envelope() is not None,'truth live')
        wire.pwm=LOW
        self.hold('ground_static',3.)
        for attempt in range(1,4):
            count=len(wire.text)
            wire.pwm=HIGH
            self.note(f'cal_request_{attempt}',pwm=HIGH)
            self.wait(lambda:any('RSLS CAL ' in line for line in wire.text[count:]),
                      'calibration notification',timeout=18)
            replies=wire.text[count:]
            wire.pwm=LOW
            self.advance(.65)
            self.note(f'cal_reply_{attempt}',messages=replies)
            if any('RSLS CAL OK (5/5 saved)' in msg for msg in replies):
                self.note('calibration',ack=31,mavlink_statustext=replies)
                return
            self.advance(3.)
        raise RuntimeError('Native ZeroCal failed three times')

    def start_stabilized(self):
        self.axes=(0,0,0,0)
        self.wait(lambda:self.all(lambda r:r['ready'] and r['mask']==31 and r['attitude_ok'])
                  and bool(self.c0.get('input_valid')), 'arming checks',timeout=25)
        self.events['manual']=self.mode(1,1)
        self.cmd(MAV.MAV_CMD_COMPONENT_ARM_DISARM,1)
        self.wait(lambda:self.all(lambda r:r['armed'] and r['output_armed']),
                  'five actual Commander arm states',timeout=15)
        rows=[self.dash.telemetry.boards[i] for i in range(5)]
        times=[r['armed_us'] for r in rows]
        if not all(t>0 for t in times) or not all(r['nav_state']==23 and not r['input_valid'] for r in rows[1:]):
            raise RuntimeError('Check the five simulated Commander states and follower input routes')
        self.note('arm',times_us=times,skew_ms=(max(times)-min(times))/1000)
        self.hold('manual_ground_idle',.7)
        self.events['stabilized']=self.mode(7,4)
        print('stabilized',self.events['stabilized'],flush=True)
        self.hold('stabilized_ground_idle',1.)

    def validate(self,frame):
        # Independent pilot abort. Firmware protection remains in force.
        if abs(frame[24])>55 or abs(frame[25])>36 or frame[22]<-.10:
            self.axes=(0,0,0,0)
            self.tick()
            raise RuntimeError(f'Simulation attitude/ground abort at {frame[0]:.3f}s '
                               f'roll {frame[24]:.2f} pitch {frame[25]:.2f} h {frame[22]:.2f}')

    def seed(self):
        # Keep the same release guards used by the interactive dashboard.
        self.axes = (0, 0, 0, 0)
        self.wait(lambda: self.dash.release_ready and self.dash.release_pub.has_connections(),
                  "deferred air-start guards and subscriber")
        self.dash.key("a")
        self.note("air_start")
