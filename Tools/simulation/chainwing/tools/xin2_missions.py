"""Optional scenarios inside the five-board SITL namespace."""
import os

from xin2_pilot import clamp


class Missions:
    def mission(self,job):
        if job=='ground': return self.ground_test()
        if job in ('low','integrated'):
            # RC-only low-speed repeat. Cap acceleration through the original rotate gate.
            datum=self.dash.live_envelope()[22]
            self.hold('runway',12,lambda f,w:(0,0,535,0),lambda f,w:f[23]>=13.35)
            pilot_target=float(os.environ.get("XIN2_PILOT_SPEED","14.85"))
            self.note("pilot_rotation_target",speed=pilot_target)
            def pull(f,w):
                return (850,0,round(clamp(363+94*(pilot_target-f[23]),200,490)),0)
            try:
                self.hold('rotate',4.5,pull,lambda f,w:f[22]>datum+.35)
                self.hold('low_climb',3,lambda f,w:(280,0,round(clamp(436+70*(15-f[23]),220,610)),0))
            except RuntimeError as e:
                if 'target not reached' not in str(e): raise
                self.note('no_liftoff',reason=str(e))
                self.hold('abort_roll',1.2,lambda f,w:(0,0,0,0))
            if job=='integrated' and 'no_liftoff' not in self.events:
                self.hold('climb',16,lambda f,w:(round(clamp(100*(9-f[22])-118*w,-100,360)),0,round(clamp(442+70*(15-f[23]),220,930)),0),lambda f,w:f[22]>6.)
                def trim(f,w):
                    return 0,0,round(clamp(358+62*(15-f[23]),150,950)),0
                self.hold('level',4,trim)
                self.hold('cruise',10,trim)
                self.hold('turn-15',6.5,lambda f,w:(0,-231,trim(f,w)[2],0))
                self.hold('release-15',2.5,trim)
            return self.note('finished')
        if job not in ('runway','trial','route','land'): return self.air_suite(job)
        datum=self.dash.live_envelope()[22]
        def fly(f,w):
            return 0,0,round(clamp(358+62*(15-f[23]),150,950)),0
        self.hold('runway',22,lambda f,w:(0,0,680,0),lambda f,w:f[23]>14 or f[22]>datum+.35)
        self.hold('rotate',6,lambda f,w:(300,0,560,0),lambda f,w:f[22]>datum+.35)
        self.hold('climb',19,lambda f,w:(round(clamp(100*(10-f[22])-118*w,-100,375)),0,round(clamp(442+70*(15-f[23]),220,930)),0),lambda f,w:f[22]>8.)
        self.hold('level',5,fly)
        self.hold('cruise',10,fly)
        self.note('finished')

    def ground_test(self):
        # [Chainwing Xin2] 先以低位满舵验证禁转，再仅对原地转向窗口给出高位许可。
        self.hold('pivot_inhibited',.8,lambda f,w:(0,0,0,1000))
        self.hold('deadzone',1.5,lambda f,w:(0,1000,0,150))
        self.hold('release',.4,lambda f,w:(0,0,0,0))
        for speed in (0,230):
            for sign in (1,-1):
                name='ground_'+str(speed)+('_r' if sign>0 else '_l')
                self.pivot_switch.pivot_pwm = 1900 if speed == 0 else 1000
                psi=self.dash.live_envelope()[26]
                try:
                    try:
                        self.hold(name,14,lambda f,w:(0,0,speed,sign*1000),lambda f,w: sign*((f[26]-psi+180)%360-180)>=90)
                        self.note('target_'+name)
                    except RuntimeError as e:
                        if 'target not reached' not in str(e):raise
                        self.note('missed_'+name,reason=str(e))
                    # [Chainwing Xin2] 保持原有高位至零杆制动窗结束，带油门试验始终低位。
                    self.axes = (0,0,0,0)
                    self.hold('coast_'+name,1.7,lambda f,w:(0,0,0,0))
                finally:
                    self.pivot_switch.pivot_pwm = 1000
        self.note('finished')

    def air_suite(self,job):
        self.seed()
        self.axes=(0,0,360,0)
        def fly(f,w,roll=0,yaw=0,pitch=0,v=15,th=None):
            # Only RC axes. For turns the pilot holds speed with collective only.
            feed=358+26.3*(v-15)
            throttle=round(clamp(feed+72*(v-f[23]),80,900)) if th is None else round(th)
            return round(pitch*1000/12),round(roll*1000/65),throttle,yaw
        if job in ('clean','can','recheck'):
            self.hold('seed_duty',.4,lambda f,w:fly(f,w,th=360))
        self.hold('air_acquire',3.5,lambda f,w:fly(f,w,v=15.55))
        trimmed=self.hold('air_trim',2.5,fly)
        if trimmed[22]<1.:
            raise RuntimeError('air-start fixture remained on runway; invalid airborne trial')
        if job in ('clean','recheck'):
            # Use only small joystick yaw corrections before releasing all axes.
            def align(f,w):
                return fly(f,w,yaw=round(clamp(90*f[27],-230,230)))
            self.hold('align',5.,align)
            self.hold('neutral',2.5,fly)
            self.hold('turn3',6.,lambda f,w:fly(f,w,roll=3))
            self.hold('release3',2.5,fly)
        if job=='minus':
            self.hold('turn-15',6.5,lambda f,w:fly(f,w,roll=-15))
            self.hold('release-15',2.5,fly)
        if job in ('turn','axes','bank'):
            for roll in ([3,15,-15] if job!='bank' else [15,-15]):
                self.hold('turn'+str(roll),6 if roll==3 else 6.5,lambda f,w:fly(f,w,roll=roll))
                self.hold('release'+str(roll),2.5,fly)
        if job=='pulse':
            self.hold('pulse',1.,lambda f,w:fly(f,w,yaw=1000))
            self.hold('pulse_release',4.,fly)
        if job in ('yaw','axes'):
            self.hold('yaw',5,lambda f,w:fly(f,w,yaw=1000))
            self.hold('yaw_release',3,fly)
        if job in ('axes','can','recheck'):
            if job in ('can','recheck'):self.hold('pre_can_trim',2.,fly)
            self.can('cut_can1')
            self.hold('single',3,fly)
            self.can('restore_all')
            self.hold('single_recovery',1.5,fly)
            self.can('cut_both_2s')
            self.hold('both_and_recovery',5.5,fly)
            self.can('status')
        if job.startswith('pitot'):
            fault=float(os.getenv('XIN2_FAULT','16'))
            def freeze_input(f,w):
                # Optional idle window spans the fault onset to challenge the Hold gate.
                cut=os.getenv('XIN2_FREEZE_IDLE')=='1' and fault-.20 <= f[0] < fault+2.
                return fly(f,w,th=0) if cut else fly(f,w)
            self.hold('freeze',max(8.,fault+7.-self.clock()),freeze_input)
        if job=='landair': self.land(fly)
        if job=='flare': self.land(fly,flare=True)
        if job in ('glide','envelope'): self.wind_glide(fly)
        if job in ('high','envelope'): self.high(fly)
        self.note('finished')

    def wind_glide(self,fly):
        self.wait(self.dash.wind_pub.has_connections, 'wind transport', 3)
        def wind(e):
            self.dash.send_wind(float(e))
            self.note('wind_step_'+str(e))
        idle=lambda f,w:fly(f,w,th=0)
        self.hold('glide',.9,idle)
        wind(2)
        self.hold('wind2',1.1,idle)
        wind(3)
        self.hold('wind3',1.1,idle)
        t0=self.clock()
        self.hold('ramp',2,lambda f,w:fly(f,w,pitch=3*min(1,(f[0]-t0)/2),th=550*min(1,(f[0]-t0)/2)))
        wind(0)
        self.hold('recover_climb',2.5,lambda f,w:fly(f,w,pitch=3,v=15.4))
        self.hold('recover_trim',5,fly)
    def high(self,fly):
        # Pilot regulates true horizontal speed in still air through collective.
        def command(f,w):
            return fly(f,w,v=24.77)
        try:
            self.hold('accel',7,command,lambda f,w:f[23]>=24.58)
        except RuntimeError as e:
            if 'target not reached' not in str(e):raise
            self.note('accel_miss',reason=str(e))
        self.hold('high_settle',2,command)
        self.hold('high',10,command)
        self.hold('high_dive',.65,lambda f,w:fly(f,w,pitch=-4,v=24.93))
        self.hold('high_idle',1.5,lambda f,w:fly(f,w,pitch=-4,th=0))
        self.hold('high_recovery',4,fly)
    def land(self,fly,flare=False):
        import time
        if not flare: self.hold('baro',2,fly)
        # Watch actual C0 wheel witnesses, never proxy them by height or a land flag.
        t0=self.clock()
        self.c0_contact=None
        wheel_log=self.run/'wheel_contacts.csv'
        # Start after the last parked sample. A truncated CSV line must never count.
        start_byte=wheel_log.stat().st_size
        def witness(f,w):
            with wheel_log.open() as log:
                log.seek(start_byte)
                for line in log:
                    row=line.split(',')
                    if len(row)==6 and line.endswith('\n') and row[1]=='c0' and row[2] in ('left','right') and ('ground_c0_'+row[2]+'_wheel::tire') in row[3]:
                        try:t=float(row[0])
                        except ValueError:continue
                        if t0<t<=f[0] and f[22]<.42 and f[0]-t<.20:
                            self.c0_contact=(t,row[2])
                            return True
            return False
        def descent(f,w):
            if f[22]>1.4: return fly(f,w,pitch=-5.1,v=14.7)
            if f[22]>.6: return fly(f,w,pitch=-1.8,th=245)
            return fly(f,w,pitch=-1.5,th=0)
        if flare:
            # Unbiased, RC-only deceleration; no sensor or phase injection.
            pitch=float(os.getenv('XIN2_FLARE_PITCH','6.5'))
            assert 0 < pitch <= 12
            pull_speed=float(os.getenv('XIN2_FLARE_PULL_MPS','13.5'))
            assert 10. < pull_speed < 15.
            self.note('flare_setup',pitch=pitch,height=float(os.getenv('XIN2_FLARE_HEIGHT','6.5')),
                      pull_speed=pull_speed)
            self.hold('approach_idle',6,lambda f,w:fly(f,w,th=0),lambda f,w:f[23]<pull_speed)
            pull=self.clock()
            def roundout(f,w):
                return fly(f,w,pitch=pitch*clamp((f[0]-pull)/.8,0,1),th=0)
            self.hold('flare',16,roundout,witness)
        else:
            self.hold('approach',23,descent,witness)
        self.axes=(0,0,0,0)
        self.tick()
        self.note('contact',witness=self.c0_contact)
        output=self.px(0,'set','RSLS_GND_LOCK','1')
        self.note('lock',output=output,readback=self.px(0,'show','-q','RSLS_GND_LOCK'))
        self.hold('touchdown',3.5,lambda f,w:(0,0,0,0))
