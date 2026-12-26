#!/usr/bin/env python3
"""Isolated five-process PX4 SITL pilot. No radio or real CAN interfaces."""
import argparse, csv, json, os, re, socket, subprocess, sys, time, traceback
from contextlib import suppress
import xin2_pilot as base
from xin2_pilot import Pilot as Parent, RUNTIME
from sitl_session import instances
from xin2_missions import Missions
OUT = RUNTIME / 'runs' / 'captures'
GROUND = ('passive', 'ground', 'runway', 'trial', 'route', 'land', 'low', 'integrated')
AIR = ('clean', 'can', 'recheck', 'turn', 'axes', 'bank', 'pulse', 'yaw', 'minus',
       'landair', 'flare', 'glide', 'envelope', 'high')

class Pilot(Missions,Parent):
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
                        RSLS_HOLD_PHI=15)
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
