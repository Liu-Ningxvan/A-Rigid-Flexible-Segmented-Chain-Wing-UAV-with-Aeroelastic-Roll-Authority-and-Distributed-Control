#!/usr/bin/env python3
"""Isolated five-process PX4 SITL pilot. No radio or real CAN interfaces."""
import argparse, csv, json, os, re, socket, subprocess, sys, time, traceback
from contextlib import suppress
import xin2_pilot as base
from xin2_pilot import Pilot as Parent, RUNTIME
from sitl_session import instances
from xin2_missions import Missions
OUT = RUNTIME / 'runs' / 'captures'
# [Chainwing Xin2] native 不启动任何手飞助手。
GROUND = ('native', 'passive', 'ground', 'runway', 'trial', 'route', 'land', 'low', 'integrated')
AIR = ('clean', 'can', 'recheck', 'turn', 'axes', 'bank', 'pulse', 'yaw', 'minus',
       'landair', 'flare', 'glide', 'envelope', 'high')

class Pilot(Missions,Parent):
    # [Chainwing Xin2] 原生五板闭环。只在独立网络空间用真实 Commander 应答和 uORB 取证。
    def native(self, mode):
        from sitl_session import px4
        from smoke_xin2 import read_topic, require
        MAV = base.MAV
        base.require_loopback()
        rc = (self.run/'etc/init.d-posix/rcS').read_text()
        require('rsls_manual_tools start' not in rc, 'unexpected manual helper')
        self.note('native_only', helper_starts=0)
        for i in range(1,5):
            require(self.px(i, 'show','-q','COM_RC_IN_MODE')=='4', 'unexpected wing RC source')
        self.wait(lambda: self.clock() > 6., 'estimator startup', 60)
        def state(label):
            rows = []
            for i in range(5):
                a = read_topic(i, 'actuator_armed')
                v = read_topic(i, 'vehicle_status')
                can = read_topic(i, 'rsls_can_status')
                ctrl = read_topic(i, 'rsls_ctrl_status')
                reasons = px4(i, 'rsls_dualrate_ctrl', 'status').split('follower_deny=')[-1].split()[0]
                rows.append(dict(armed=a['armed'] in ('True','1'), ready=a['ready_to_arm'] in ('True','1'),
                                 nav=int(v['nav_state']), armed_us=int(v['armed_time']),
                                 mask=int(can['heartbeat_mask']), wd=int(ctrl['wd_state']),
                                 denied=int(reasons,16) if i else 0, throttle=float(ctrl['effective_throttle'])))
                self.tick()
            self.note(label, boards=rows)
            return rows
        def confirm(label, expected, delay=.6):
            self.advance(delay)
            rows = state(label)
            require([int(r['armed']) for r in rows] == expected, label+' arm mismatch')
            return rows
        def arm(on):
            self.cmd(MAV.MAV_CMD_COMPONENT_ARM_DISARM, int(on))
        off, on = [0]*5, [1]*5
        pre = confirm('ready_native', off)
        require(all(r['ready'] and r['mask']==31 and not r['denied'] for r in pre), 'preflight failed')
        self.cmd(MAV.MAV_CMD_DO_SET_MODE, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 1)
        arm(True)
        armed = confirm('arm_native', on)
        require(all(23 <= r['nav'] <= 30 for r in armed[1:]), 'not external mode')
        arm(False)
        confirm('disarm_native', off)
        # [Chainwing Xin2] 上锁时切错第 2 板的架构；不伪造传感器或 Commander 状态。
        self.px(2,'set','RSLS_ARCH_MODE',str(3-mode))
        bad = confirm('wrong_arch', off, 1.)
        require(bad[2]['denied'] & 32 and not bad[2]['ready'], 'no preflight veto')
        arm(True)
        self.axes = (0,0,230,0)
        self.note('power_requested')
        veto = confirm('veto_native', [1,1,0,1,1], 1.)
        require(veto[0]['throttle'] > .04 and veto[2]['denied'] & 32, 'insufficient veto evidence')
        self.axes = (0,0,0,0)
        self.px(2,'set','RSLS_ARCH_MODE',str(mode))
        latch = confirm('no_hot_join', [1,1,0,1,1], .8)
        require(latch[2]['denied'] & 256, 'missing disarm edge')
        arm(False)
        confirm('new_edge', off, 1.)
        arm(True)
        confirm('rejoined', on)
        self.cmd(MAV.MAV_CMD_DO_SET_MODE, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 7)
        self.advance(.5)
        self.can('cut_both_perm')
        lost = confirm('lost', on, .35)
        require(all(r['mask'] != 31 and r['wd'] != 0 for r in lost), 'watchdog did not trip')
        self.can('restore_all')
        restored = confirm('restored', on, 4.)
        require(all(r['mask']==31 and not r['wd'] for r in restored), 'watchdog did not recover')
        arm(False)
        confirm('secured', off)
        # [Chainwing Xin2] 读真实物理输入，不用状态位代替“未起转”。留出末端写缓冲。
        with (self.run/'xin0_truth.csv').open() as f:
            ta = self.events['power_requested']['time_s']
            tb = self.events['veto_native']['time_s']
            samples = [[abs(float(r[f'applied_{j}'])) for j in (2,6,9,3,12,15)]
                       for r in csv.DictReader(f) if ta <= float(r['time_s']) <= tb]
        require(len(samples) >= 300 and all(x == 0 for row in samples for x in row), 'asymmetric motor output')
        self.note('finished', veto_samples=len(samples), veto_peaks=list(map(max,zip(*samples))))

    def tick(self):
        super().tick()
        f=self.dash.live_envelope()
        if f and (not self.samples or f[0]>self.samples[-1][0]):
            self.samples.append([f[0],self.axes,[self.dash.telemetry.boards.get(i,{}).copy() for i in range(5)]])
    def _timed_hold(self, label, seconds_sim, pilot=None, until=None):
        begin = self.clock()
        frame = self.dash.live_envelope()
        if frame is None:
            raise RuntimeError(f'{label}: no ground truth')
        previous = frame
        vertical = 0
        span = {'start_s': begin}
        self.events[label] = span
        deadline = time.monotonic() + max(75, 45 * seconds_sim)
        while time.monotonic() < deadline:
            self.tick()
            frame = self.dash.live_envelope()
            if frame is None:
                continue
            span['end_s'] = frame[0]
            self.validate(frame)
            # The dashboard's UDP multicast is observational and can go quiet
            # while scheduled CAN is healthy. Audit all five boards' ULogs afterward.
            bus = self.dash.telemetry
            fresh = [i for i in range(5) if bus.fresh(i)]
            if len(fresh) < 5:
                span['dashboard_stale_checks'] = span.get('dashboard_stale_checks', 0) + 1
            if any(bus.boards[i]['mask'] != 31 for i in fresh):
                span['dashboard_incomplete_checks'] = span.get('dashboard_incomplete_checks', 0) + 1
            if frame[0] > previous[0]:
                estimate = (frame[22] - previous[22]) / (frame[0] - previous[0])
                vertical += .25 * (estimate - vertical)
                previous = frame
            if until is not None and until(frame, vertical):
                return frame
            if frame[0] >= begin + seconds_sim:
                if until is None:
                    return frame
                break
            if pilot is not None:
                self.axes = pilot(frame, vertical)
        raise RuntimeError(f'{label}: target not reached, last t={frame[0]:.3f} s h={frame[22]:.3f} m '
                           f'v={frame[23]:.3f} m/s roll={frame[24]:.3f} pitch={frame[25]:.3f}')

    def wait(self,condition,desc,timeout=12.):
        return super().wait(condition,desc,timeout*6)
    def hold(self,label,*args,**kwargs):
        f=self._timed_hold(label,*args,**kwargs)
        print(label, 't,h,Vh,R,P,H,b',*[round(f[i],3) for i in [0,22,23,24,25,26,27]],flush=True)
        return f
    def px(self,i,*cmd):
        return subprocess.check_output([str(RUNTIME/'build-sitl/bin/px4-param'),'--instance',str(i),*cmd],timeout=3,stderr=subprocess.STDOUT,text=True).strip()
    def check(self,mode):
        expected = dict(RSLS_ARCH_MODE=mode, RSLS_CAN_MODE=0, RSLS_V_NOM_NEW=15,
                        RSLS_TO_ACT_MS=14.8, RSLS_TO_ROT_MS=14, RSLS_LIFT_V_HI=24.5,
                        RSLS_TO_GND_MS=13.5, RSLS_TO_HOLD_S=.45, RSLS_TO_HOLD_MS=10,
                        # [Chainwing Xin2] 拒绝只用了 C++ 默认值、固件参数表却未注册的镜像。
                        RSLS_HOLD_PHI=15, FD_FAIL_R=60, RSLS_BANK_MAX=40,
                        RSLS_J_GUARD=float(os.getenv('PX4_PARAM_RSLS_J_GUARD','.015')),
                        RSLS_GND_RATE=float(os.getenv('PX4_PARAM_RSLS_GND_RATE','18')))
        for i in range(5):
            p=self.events['param'+str(i)]={}
            for key,value in expected.items():
                raw=self.px(i,'show','-q',key)
                p[key]=raw
                if not abs(float(raw)-value)<=.0001: raise RuntimeError(str(p))
        print('parameters',self.events['param0'])
    def can(self,cmd):
        with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as s:
            s.settimeout(2);s.connect(str(self.run/'can.sock'));s.sendall(cmd.encode())
            r=json.load(s.makefile())
            self.note(cmd,**r)
            if 'error' in r: raise RuntimeError(str(r))

def capture(record,run,answer):
    truth=run/'xin0_truth.csv'
    with (record/'capture.json').open('w') as stream:
        stream.write(json.dumps(answer,ensure_ascii=False)[:-1])
        if truth.exists() and truth.stat().st_size:
            with truth.open() as inp:
                reader=csv.reader(inp)
                hdr=next(reader)
                stream.write(',\n"columns":'+json.dumps(hdr)+',\n"ticks":[\n')
                count=0
                for row in reader:
                    if len(row)!=len(hdr): continue
                    stream.write((',' if count else '')+'['+','.join(v if v.lower().lstrip('-') not in ('nan','inf') else 'null' for v in row)+']\n')
                    count+=1
                stream.write('],\n"n":'+str(count))
        stream.write('}\n')

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tag', help="unique run identifier, for example x2-2test")
    parser.add_argument('mode', type=int, choices=(1, 2))
    parser.add_argument('job', help=", ".join(GROUND + AIR) + ", pitot<SPEED>")
    args = parser.parse_args()
    tag, mode, job = args.tag, args.mode, args.job
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', tag) or tag == 'captures':
        parser.error("Invalid run identifier")
    if job not in GROUND + AIR and not re.fullmatch(r'pitot[0-9]{1,2}(?:\.[0-9]+)?', job):
        parser.error("Unknown scenario")
    base.require_loopback()
    run = RUNTIME / 'runs' / tag
    record = OUT / tag
    if any(instances()) or run.exists():
        raise RuntimeError('Existing simulation or run')
    record.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1', XIN2_ACCEPT_TRACE='1')
    # [Chainwing Xin2] 只有隔离地面试验显式启用原地转向；普通启动默认禁止。
    if job == 'native':
        env.update(XIN2_NATIVE_ONLY='1')
    if job == 'ground':
        env.update(PX4_PARAM_RSLS_GND_PIVOT='1', PX4_PARAM_RSLS_GND_LK_CH='7')
    command = [str(RUNTIME / 'scripts' / f'run_xin2_mode{mode}.sh'),
               '--speed', os.getenv('XIN2_SPEED','1'), '--run-dir', str(run)]
    if job not in GROUND:
        command.append('--air-spawn')
    if job.startswith('pitot'): command+=['--no-air-truth','--pitot-freeze-mps',job[5:],'--fault-at-s',os.getenv('XIN2_FAULT','16')]
    if job.startswith('land'): command+=['--baro-bias-m','0.5','--fault-at-s',os.getenv('XIN2_BARO_FAULT','15')]
    if job=='landair': env['CHAINWING_TEST_AIR_HEIGHT_M']='14'
    if job=='flare': env['CHAINWING_TEST_AIR_HEIGHT_M']=os.getenv('XIN2_FLARE_HEIGHT','6.5')
    pilot=proc=witness=None
    wire=None
    result=dict(mode=mode,job=job,raw=str(run),command=command,completed=False)
    try:
        with (record/'launcher.log').open('w') as log:
            proc=subprocess.Popen(command,env=env,stdin=subprocess.DEVNULL,start_new_session=True,stdout=log,stderr=subprocess.STDOUT)
            base.launch_ready(proc,run,mode)
            witness=subprocess.Popen([sys.executable,str(RUNTIME/'tools/xin2_can_witness.py'),tag],stdin=subprocess.DEVNULL)
            if job == 'passive':
                # Log the two CAN mirrors without sending any simulated RC or arm command.
                from smoke_xin2 import verify_live
                verify_live(run, mode)
                time.sleep(4)
                verify_live(run, mode)
                result['events'] = {}
            else:
                wire = base.RawSwitch(channel=6)
                pilot = Pilot(run)
                pilot.samples = []
                pilot.check(mode)
                if job == 'ground':
                    for key, value in (('RSLS_GND_PIVOT',1), ('RSLS_GND_LK_CH',7)):
                        if int(pilot.px(0,'show','-q',key)) != value:
                            raise RuntimeError(f'Ground fixture not configured: {key}')
                    pilot.pivot_switch = wire
                # [Chainwing Xin2] 原生试验全程以独立 uORB 观测代替遥测助手。
                if job == 'native':
                    pilot.native(mode)
                else:
                    pilot.calibrate(wire)
                    pilot.start_stabilized()
                    pilot.mission(job)
            result['completed']=True
    except Exception as e:
        traceback.print_exc()
        result['error']=str(e)
    finally:
        if pilot:
            result['events']=pilot.events
            pilot.close()
        if wire:
            wire.close()
            result['mavlink_text']=wire.text
        if proc:
            if (run/'ready').exists():
                for i in range(5):
                    with suppress(OSError,subprocess.TimeoutExpired):
                        subprocess.run([str(RUNTIME/'build-sitl/bin/px4-logger'),'--instance',str(i),'off'],timeout=2,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            proc.terminate()
            try: result['launcher_exit']=proc.wait(25)
            except subprocess.TimeoutExpired:
                proc.kill()
                result['launcher_exit']=proc.wait()
        if witness:
            try:
                code = witness.wait(3)
            except subprocess.TimeoutExpired:
                witness.terminate()
                code = witness.wait(3)
            result['can_witness_exit'] = code
            if code:
                result.update(completed=False, error='CAN witness failed')
        result['cleaned']=(run/'stopped').exists()
        (record/'events.json').write_text(json.dumps(result,indent=2))
        if pilot:
            import gzip
            with gzip.open(record/'pilot.json.gz','wt') as f:json.dump(pilot.samples,f,default=str)
        capture(record,run,result)
        print(record/'capture.json',result['completed'],result['cleaned'])
    return 0 if result['completed'] and result['cleaned'] else 1
if __name__=='__main__':raise SystemExit(main())
