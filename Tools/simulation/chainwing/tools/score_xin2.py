#!/usr/bin/env python3
"""Read immutable 3 ms JSON and PX4 slow-loop data. Angles in degrees, speeds m/s."""
from pathlib import Path
import argparse, csv, json, gzip, math
import numpy as np
import pyulog
ROOT=Path(__file__).resolve().parents[1]
DIR=ROOT/'runs'/'captures'
SERV=[0,4,5,7,8,1,10,11,13,14]
MOT=[2,6,9,3,12,15]
def pure(v):
    if isinstance(v,(np.floating,float)):return round(float(v),7) if math.isfinite(v) else None
    if isinstance(v,np.integer):return int(v)
    if isinstance(v,np.bool_):return bool(v)
    if isinstance(v,np.ndarray):return pure(v.tolist())
    if isinstance(v,(list,tuple)):return [pure(i) for i in v]
    if isinstance(v,dict):return {k:pure(i) for k,i in v.items()}
    return v
def q(x):return np.array([np.min(x),np.median(x),np.max(x)])
def mx(x):return np.max(np.abs(x))
def count(x):return int(np.count_nonzero(x))
def changes(t,x):
    return [(t[j],int(x[j])) for j in np.r_[0,1+np.where(np.diff(x))[0]]] if len(t) else []
def nearest(t,v):return int(np.argmin(abs(t-v)))
def get(row,x):
    k=np.flatnonzero(x)
    return row[k[0]] if len(k) else None
# [Chainwing Xin2] 任务正常退出也可能有未达到的转角。缺测、失败和达标须分开记录。
def ground_outcome(events, t, motors):
    goals = {}
    for key in ('ground_0_r', 'ground_0_l', 'ground_230_r', 'ground_230_l'):
        if 'missed_' + key in events:
            goals[key] = 'missed'
        elif 'target_' + key in events:
            goals[key] = 'reached'
        else:
            goals[key] = 'not_recorded'
    span = events.get('pivot_inhibited', {})
    peak = None
    if 'start_s' in span and 'end_s' in span and span['end_s'] > span['start_s']:
        samples = motors[(t >= span['start_s']) & (t <= span['end_s'])]
        if samples.size and np.isfinite(samples).all():
            peak = float(np.max(np.abs(samples)))
    if peak is not None and peak > 0:
        status = 'inhibit_failed'
    elif 'missed' in goals.values():
        status = 'target_missed'
    elif peak is None or 'not_recorded' in goals.values():
        status = 'incomplete'
    else:
        status = 'ok'
    return dict(turns=goals, inhibited_motor_peak=peak, status=status)


def score(record):
    cap=json.loads((record/'capture.json').read_text())
    if cap.get('mode') not in (1, 2) or len(cap.get('ticks', ())) < 2:
        raise ValueError(f'{record.name}: expected an Xin2 MODE 1/2 trace with at least two rows')
    run=ROOT/'runs'/record.name
    events=cap.get('events',{})
    raw=np.asarray(cap.pop('ticks'),dtype=float)
    ns=cap.pop('columns')
    rows={n:a for n,a in zip(ns,raw.T)}
    t=rows['time_s']
    if not np.all(np.isfinite(t)) or not np.all(np.diff(t)>0):
        raise ValueError('Truth timestamps are not strictly increasing')
    h=rows['altitude_m'];v=rows['tas_m_s']
    phi=rows['c0_roll_deg'];theta=rows['c0_pitch_deg']
    psi=np.rad2deg(np.unwrap(np.deg2rad(rows['c0_yaw_deg'])))
    beta=rows['beta_true_deg'];alpha=rows['alpha_true_deg']
    A=rows['propulsion_bus_a']
    M=lambda names:np.column_stack([rows[k] for k in names])
    s=M(['applied_'+str(k) for k in SERV]);m=M(['applied_'+str(k) for k in MOT])
    X,Y,Z=[M([j+'_'+k+'_deg' for j in ['lf1','lf2','rf1','rf2']]) for k in 'xyz']
    res={'tag':record.name,'meta':cap,'clock':[t[0],t[-1],len(t),np.max(np.diff(t)),count(abs(np.diff(t)-.003)>1e-7)],
         'params':{},'windows':{},'raw':{},'all':{},'timeline':{}}
    def read(file):
        with (run/file).open() as f:return list(csv.DictReader(f))
    wheels=read('wheel_contacts.csv');scr=read('scrapes.csv')
    main=[float(r['sim_time']) for r in wheels if r['panel']=='c0' and r['wheel'] in ('left','right')]
    res['scrapes']=[len(scr),scr[:2]]
    logs=[]
    series=['rsls_ctrl_status','rsls_can_status','rsls_integral_gate_status','rsls_xin1_status','airspeed',
            'airspeed_validated','differential_pressure','sensor_baro','vehicle_air_data','manual_control_setpoint']
    for i in range(5):
        files = sorted((run/f'board{i}/log').glob('*/*.ulg'))
        if len(files) != 1:
            raise ValueError(f'{record.name}: expected one PX4 ULog on board {i}, found {len(files)}')
        file = files[0]
        u=pyulog.ULog(str(file),series if i==0 else series[:2])
        if i==0:res['params']={k:a for k,a in u.initial_parameters.items() if k.startswith('RSLS_')}
        res['raw'][i]=[str(file.relative_to(run)),len(u.dropouts),sum(o.duration for o in u.dropouts)]
        data={a.name:a.data for a in u.data_list if a.multi_id==0}
        logs.append(data)
    d=logs[0];g=d.get('rsls_integral_gate_status');c=d['rsls_ctrl_status'];x=d.get('rsls_xin1_status')
    T=lambda u:u['timestamp']*1e-6
    s0=T(c)
    if g is None or x is None:
        raise ValueError(f'{record.name}: missing C0 topics {[k for k in series[2:4] if k not in d]}')
    else:
        tt=T(x)
        res['timeline']['phase']=changes(tt,x['takeoff_phase'])
        res['timeline']['fallback']=changes(tt,x['pitot_fallback'])
        res['timeline']['lock']=changes(tt,x['sw_gnd_lock'])
        res['timeline']['air_slot']=changes(tt,x['air_observation_valid'])
        res['timeline']['reason']=changes(T(g),g['landing_reason'])
    def sample(j):
        return dict(t=t[j],h=h[j],tas=v[j],R=phi[j],P=theta[j],H=psi[j],beta=beta[j],alpha=alpha[j],amp=A[j],servo=s[j],motor=m[j],Z=Z[j])
    def window(name,a,b):
        I=(t>=a)&(t<=b)
        if not np.any(I):return
        J=(tt>=a)&(tt<=b);L=(s0>=a)&(s0<=b)
        st=I&(t>=b-1)
        if not st.any():st=I
        y=psi[I];r=phi[I];p=theta[I];z=beta[I];w=v[I];idx=np.flatnonzero(I)
        deg=np.diff(y)/np.diff(t[I])
        zpk=idx[abs(z).argmax()]
        pk=idx[np.argmax(np.max(abs(Z[I]),axis=1))]
        result=dict(start=a,end=b,dt=b-a,count=len(y),speed=q(w),speedSD=np.std(w),speedTail=np.median(v[st]),alt=q(h[I]),dh=h[I][-1]-h[I][0],loss=h[I][0]-np.min(h[I]),
                    beta=q(z),beta0=z[0],betaPk=mx(z),betaPkTime=t[zpk],betaTail=np.median(beta[st]),betaTailAbs=np.median(abs(beta[st])),betaEnd=z[-1],
                    R=q(r),Rpk=mx(r),Rtail=np.median(phi[st]),Rend=r[-1],P=q(p),Ppk=mx(p),alpha=q(alpha[I]),H=y[-1]-y[0],Hdot=q(deg) if len(deg) else None,
                    Hreverse=(np.sum(abs(np.diff(y)))-abs(y[-1]+(-y[0])))/2,amp=q(A[I]),X=np.median(X[I],axis=0),Y=np.median(Y[I],axis=0),
                    Xpk=mx(X[I]),Ypk=mx(Y[I]),Zpk=mx(Z[I]),ZpkTime=t[pk],Z4=np.max(abs(Z[I]),axis=0),servo=np.median(s[I],axis=0),servoPk=mx(s[I]),
                    servoRipple=np.ptp(s[I],axis=0).max(),servoStep=mx(np.diff(s[I],axis=0)) if len(y)>1 else 0,motorStep=mx(np.diff(m[I],axis=0)) if len(y)>1 else 0,
                    motor=q(m[I]),motorTail=m[I][-1],motorMed=np.median(m[I],axis=0),motorTailPk=mx(m[st]),rpmEnd=mx(raw[idx[-1],77:100:4]),
                    windE=q(rows['wind_e'][I]),scrapes=sum(a<=float(z['sim_time'])<=b for z in scr),minClearance=rows['prop_arm_clearance_est_m'][I].min())
        if J.any():
            result.update(phase=changes(tt[J],x['takeoff_phase'][J]),hold=count(x['takeoff_phase'][J]==4),active=count(x['active'][J]),samples=count(J),slot=count(x['air_observation_valid'][J]),
                          fallback=count(x['pitot_fallback'][J]),idle=count(x['air_idle_active'][J]),lift=q(x['airmode_lift'][J]),ground=count(x['ground_mode'][J]),
                          slowQ=q(x['q_slow'][J]),qscale=q(x['q_scale'][J]),sat=count(x['sat_mask'][J]),saturatedGap=mx(x['du_sat_max'][J]),swLock=count(x['sw_gnd_lock'][J]))
        if L.any():
            result.update(schedule=q(c['schedule_airspeed_m_s'][L]),schedEnd=c['schedule_airspeed_m_s'][L][-1],Rref=q(np.rad2deg(c['roll_reference_rad'][L])),
                          Pref=q(np.rad2deg(c['pitch_reference_rad'][L])),Rpqr=[mx(np.rad2deg(c['rate_ref_body_c0['+str(k)+']'][L])) for k in range(3)],
                          gyroZpk=mx(np.rad2deg(c['yaw_gyro_rad_s[2]'][L])),throttle=q(c['effective_throttle'][L]))
        result['can']=[]
        for board in logs:
            ca=board['rsls_can_status'];ct=board['rsls_ctrl_status']
            K=(T(ca)>=a)&(T(ca)<=b);C=(T(ct)>=a)&(T(ct)<=b)
            if not K.any() or not C.any():continue
            seq=ca['seq'][K].astype(int);ds=np.diff(seq)%256
            # [Chainwing Xin2] 旧字段没有生产者，不将预留的零计入裁剪成绩。
            result['can'].append(dict(n=count(K),gaps=np.sum(np.where((ds>1)&(ds<128),ds-1,0)),dup=count(ds==0),miss=ca['can_miss_count'][K].max(),
                                  mask=count(ca['heartbeat_mask'][K]!=31),rxDrop=np.ptp(ca['rx_drop_count'][K]),rxError=np.ptp(ca['rx_transport_error_count'][K]),
                                  fail=count(ct['wd_state'][C]==1),wd=changes(T(ct)[C],ct['wd_state'][C]),stale=count(ct['reference_valid'][C]==0),
                                  lane1=count(ca['can1_lost'][K]),lane2=count(ca['can2_lost'][K]),clips='not_instrumented',
                                  maxTick=mx(np.diff(T(ct)[C])) if count(C)>1 else 0))
        result['grid']={k:count(rows[k][I]) for k in ('cfdspeed','cfdaoa','cfdbeta','cfdflap')}
        res['windows'][name]=result
    if cap.get('job') == 'passive':
        window('passive', float(t[0]), float(t[-1]))
    for key,e in events.items():
        if isinstance(e,dict) and 'start_s' in e and 'end_s' in e:window(key,e['start_s'],e['end_s'])
    if 'runway' in events and main:
        a=events['runway']['start_s']
        leave=max(main);j=nearest(t,leave)
        if leave>a and leave<t[-1]-.2:
            res['liftoff']=sample(j)
            res['last_any_wheel']=sample(nearest(t,max(float(w['sim_time']) for w in wheels)))
            res['last_nose']=max([float(w['sim_time']) for w in wheels if w['panel']=='c0' and w['wheel']=='nose'])
            window('liftoff_span',a,leave+2)
            for k in [14.,14.8,15.,18.,20.]:
                cut=np.flatnonzero((t>=a)&(v>=k))
                if len(cut):res[str(k)]=sample(cut[0])
            R=(t>=a)&(t<=leave+3)
            for field,val in [('dutyDiff',abs(m[:,0]-m[:,3])>.05),('yaw1',abs(psi-psi[nearest(t,a)])>1),('beta2',abs(beta)>2),('beta5',abs(beta)>5),('pitch1',theta>1)]:
                k=np.flatnonzero(val&R)
                if len(k):res[field]=sample(k[0])
    if 'single' in events and 'both_and_recovery' in events:
        a=events['both_and_recovery']['start_s'];b=events['both_and_recovery']['end_s']
        timed=events.get('status',{})
        seconds=2.01
        if timed.get('restored_tick') and timed.get('start_tick'):
            seconds=(timed['restored_tick']-timed['start_tick'])*(.006 if cap['mode']==2 else .015)
        window('dual',a,a+seconds);window('restore',a+seconds,b)
        window('edge',a+1.96,a+2.41);window('postCAN',b-1,b)
        window('single_core',events['single']['start_s']+.10,events['single']['end_s']-.05)
        window('preCAN',events['single']['start_s']-1.,events['single']['start_s'])
    if 'touchdown' in events and events['contact']['witness'][0] in main and any(k and stamp>=events['contact']['witness'][0] for stamp,k in res['timeline']['lock']):
        a=events['contact']['witness'][0]
        window('after_ground',a,a+3)
        window('last_ground',a+2.6,a+3)
        res['land']=sample(nearest(t,a))
        res['zero_motor']=get(t,(t>a)&(np.max(abs(m),axis=1)<1e-5))
    if 'high_idle' in events:
        a,b=[events['high_idle'][k] for k in ('start_s','end_s')]
        U=(tt>=a)&(tt<=b)&(x['air_idle_active']!=0)
        sh=np.sqrt(x['q_slow'].clip(min=0)/.6025)
        K=U&(sh>=24.5)
        res['hi_cut']=dict(idle=count(U),above=count(K),above_lift=mx(x['airmode_lift'][K]) if K.any() else None,
                   max_step=mx(np.diff(x['airmode_lift'][U])) if count(U)>1 else None,first=get(tt,U),last=get(tt,U&(sh<24.5)),vmax=sh[U].max() if U.any() else None)
    if 'wind3' in events:window('glide_to_recover',events['glide']['start_s'],events['recover_trim']['end_s'])
    if 'freeze' in events:
        a=float(cap['command'][-1]);b=events['freeze']['end_s']
        window('fault',a,b);window('fault_tail',b-1,b)
        res['pitot']={'fall':get(tt,(tt>=a)&(x['pitot_fallback']!=0)),'slow':get(s0,(s0>=a+1.5)&(abs(c['schedule_airspeed_m_s']-15)<.05))}
        for topic,key in [('airspeed','true_airspeed_m_s'),('airspeed_validated','true_airspeed_m_s'),('differential_pressure','differential_pressure_pa')]:
            if topic in d:
                z=d[topic];K=(T(z)>=a+.25)&(T(z)<=b)
                if K.any():res['pitot'][topic]=q(z[key][K])
    if 'air_start' in events:
        a=events['air_start']['time_s']
        window('seed_transient',a,min(t[-1],a+1.5))
    res['status']=cap.get('error','ok')
    # [Chainwing Xin2] 原始执行错误优先。地面试验还需保留转角超时和六路禁转实测。
    if cap.get('job') == 'ground':
        res['ground'] = ground_outcome(events, t, m)
        # [Chainwing Xin2] 单独记录松杆后最大同向过冲和末速，不用任务退出码替代 90° 达标。
        coast = res['ground']['coast'] = {}
        for name in res['ground']['turns']:
            if name not in events or 'coast_'+name not in events: continue
            turn, release = events[name], events['coast_'+name]
            i = nearest(t,turn['end_s'])
            end = nearest(t,release['end_s'])
            yaw = (1 if name.endswith('_r') else -1)*(psi[i:end+1]-psi[i])
            if len(yaw):
                coast[name] = dict(speed_m_s=rows['groundspeed_m_s'][i],peak_deg=np.max(yaw),
                                   delta_deg=yaw[-1],end_speed_m_s=rows['groundspeed_m_s'][end])
        if res['status'] == 'ok':
            res['status'] = res['ground']['status']
    res=pure(res)
    (record/'score.json').write_text(json.dumps(res,indent=1,ensure_ascii=False,allow_nan=False))
    # Compact separate slow clocks. No interpolated nor manufactured controller frames.
    for i,board in enumerate(logs):
        path=record/('board'+str(i)+'_slow.csv.gz')
        with gzip.open(path,'wt') as file:
            c1=board['rsls_ctrl_status'];cols=dict(c1)
            for name in ('rsls_can_status','rsls_integral_gate_status','rsls_xin1_status'):
                if name not in board:continue
                blk=board[name]
                if not np.array_equal(blk['timestamp'],c1['timestamp']):continue
                cols.update({name[5:]+'_'+k:arr for k,arr in blk.items()})
            w=csv.writer(file);w.writerow(cols.keys());w.writerows(zip(*cols.values()))
    print(record.name,res['status'],res['clock'],res['scrapes'][0],flush=True)
if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tags', nargs='+', help='one or more capture tags from the isolated runner')
    for tag in parser.parse_args().tags:
        record = DIR / tag
        if record.resolve().parent != DIR.resolve() or not (record/'capture.json').is_file():
            parser.error(f'No local capture for {tag}')
        score(record)
