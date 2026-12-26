#!/usr/bin/env python3
"""Independent replay of raw FD datagrams from the isolated SITL witness."""
from pathlib import Path
from collections import Counter,defaultdict
import argparse, struct, json, csv, binascii, gzip, hashlib
import numpy as np
import score_xin2 as sx
ROOT=Path(__file__).resolve().parents[1]
if not __debug__:
    raise SystemExit('Remove -O / PYTHONOPTIMIZE to run the trace checks.')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def validate(p):
    m=json.loads((p/'events.json').read_text())
    assert m['mode'] in (1, 2) and m['completed'] and m['cleaned']
    run = ROOT/'runs'/p.name
    score=json.loads((p/'score.json').read_text())
    session=json.loads((run/'session.json').read_text())
    assert session['test_gcs_ports']==[18670,14650] and session['qgc']=='127.0.0.1'
    assert session['arch_mode']==m['mode'] and session['payload_kg']==2 and session['physical_step_ms']==.125
    raw=(p/'fd.bin').read_bytes()
    ports=defaultdict(dict);dups=0;errors=0
    for wall,port,eid,n,brs,rsv,a in struct.iter_unpack('<QHIBBH64s',raw):
        ident=eid&0x1fffffff
        rec=ident>>23&7
        seq=ident&65535
        if (eid>>26!=35 or rec>5 or n!=(64 if rec<2 else 48) or brs!=1 or rsv or any(a[n:]) or
           binascii.crc_hqx(struct.pack('<IB',ident,n)+a[:n-2],65535)!=int.from_bytes(a[n-2:n],'little')):
            errors+=1;continue
        d=ports[port];dups+=int((seq,rec) in d)
        d[seq,rec]=(ident,a)
    assert set(ports)=={19401,19402,19501,19502}
    slots=Counter(t for t,k in ports[19401])
    assert len(slots) >= 3, 'Capture too short'
    nlow=min(slots)+1;nhigh=max(slots)-1
    interior=lambda q: {k:v for k,v in q.items() if nlow<=k[0]<=nhigh}
    a,b=interior(ports[19401]),interior(ports[19402])
    mismatch=sum(a.get(x)!=b.get(x) for x in set(a)|set(b))
    dt=6 if m['mode']==2 else 15
    audit=dict(tag=p.name,mode=m['mode'],job=m['job'],binary=session['binary_sha256'],plugin=session['gazebo_plugin_sha256'],
        packets=len(raw)//82,bad_crc_or_format=errors,dups=dups,tx_mirror_mismatch=mismatch,slots=[nlow,nhigh],
        peak_packets=max(slots.values()),wire_lengths=[64,64,48,48,48,48],
        TX_counts=dict(Counter(slots[t] for t in range(nlow,nhigh+1))),clock=score['clock'],
        sha256_capture=sha(p/'capture.json'),sha256_fd=sha(p/'fd.bin'),sha256_ulog={k:sha(run/row[0]) for k,row in score['raw'].items()})
    ev=m['events']
    if 'single' in ev:
        st=ev['status']
        first=ev['cut_can1']['tick'];end=ev['restore_all']['tick'];start=st['start_tick']-1;stop=st['restored_tick']-1
        def counts(port,start,end):
            q=ports[port];return [sum((s,k) in q for s in range(start,end)) for k in range(6)]
        single={str(port):counts(port,first,end) for port in sorted(ports)}
        gap={str(port):counts(port,start,stop) for port in sorted(ports)}
        restored=ev['cut_both_2s']['time_s']+(stop-start)*dt/1000
        # C0 slot numbering starts at zero. Confirm with both physical RX mirrors.
        assert st['sequence']==(st['tick']-1)&255
        audit.update(single=single,one_slots=end-first,both=gap,both_range=[start,stop],gap_ms=(stop-start)*dt,restore_s=restored,
                 missing_survivor=sum(end-first-x for x in single['19502']))
        assert all((t,0) in ports[19501] for t in (start-1,stop))
        status=[]
        for i in range(5):
            with gzip.open(p/f'board{i}_slow.csv.gz','rt') as fp:
                rows=list(csv.DictReader(fp))
            tt=np.array([int(c['timestamp']) for c in rows])*1.e-6
            w=np.array([int(c['wd_state']) for c in rows])
            seq=np.array([int(c['reference_seq']) for c in rows])
            seq1=seq[(tt>=ev['single']['start_s'])&(tt<ev['single']['end_s'])]
            def firsttime(col,after):
                return float(tt[(tt>=after)&(w==col)][0])
            trip=firsttime(1,ev['cut_both_2s']['time_s'])
            recover=firsttime(2,restored);normal=firsttime(0,recover)
            status.append(dict(board=i,trip_ms=round(1000*(trip-ev['cut_both_2s']['time_s']),3),
                    recovery_s=round(recover-restored,6),normal_s=round(normal-restored,6),
                    single_samples=len(seq1),single_logged_skips=int(sum(np.diff(seq1)%256!=1)),
                    single_median_dt_us=int(round(1e6*np.median(np.diff(tt[tt>=ev['single']['start_s']]))))))
        # Compare normalized 27-channel terms separately from the four motor fields.
        def getz(s):
            x=[]
            for rec in (0,2,3,4,5):
                r=ports[19502].get((s,rec))
                if not r or not (r[0]&(1<<21)):return None
                x.extend(struct.unpack_from('<7h' if rec==0 else '<5h',r[1],40 if rec==0 else 28))
            return np.asarray(x)/1024
        def stats(name,lo,hi):
            allz=[(s,z) for s in range(lo,hi) if (z:=getz(s)) is not None]
            if not allz:return dict(n=0)
            X=np.array([z for s,z in allz]);T=np.array([s for s,z in allz])
            dx=np.diff(X,axis=0)[np.diff(T)==1]
            return dict(n=len(X),slots=[int(T[0]),int(T[-1])],absmax=float(abs(X).max()),absstep=float(abs(dx).max()) if len(dx) else None,
                        clip_hits=int(np.sum(abs(X)>=32767/1024)))
        audit.update(watchdog=status,innovation=dict(pre=stats('pre',start-167,start),restore=stats('restore',stop,stop+167),
                         transition=stats('transition',stop+480,stop+560),post=stats('post',stop,nhigh+1)))
    (p/'fd_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
    print(p.name,audit['packets'],errors,dups,mismatch,audit['TX_counts'],audit.get('missing_survivor',''))
    return audit
if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tags', nargs='+', help='one or more capture tags from the isolated runner')
    for tag in parser.parse_args().tags:
        p = sx.DIR / tag
        if p.resolve().parent != sx.DIR.resolve() or not (p/'capture.json').is_file():
            parser.error(f'No local capture for {tag}')
        if not (p/'score.json').exists():
            sx.score(p)
        result = validate(p)
        if any(result[k] for k in ('bad_crc_or_format','dups','tx_mirror_mismatch')):
            raise SystemExit('CAN FD capture failed integrity checks')
