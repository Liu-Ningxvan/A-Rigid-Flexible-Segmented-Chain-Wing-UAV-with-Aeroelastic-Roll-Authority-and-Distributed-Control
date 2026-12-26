from pathlib import Path
import hashlib,struct,math
if not __debug__:
    raise SystemExit("Parity requires assertions. Remove -O / PYTHONOPTIMIZE.")
base=Path(__file__).resolve().parent/'data'
build=base.parents[2]/'build-control'
for line in (base/'SHA256SUMS').read_text(encoding='utf-8-sig').splitlines():
    sha,fn=line.split();assert hashlib.sha256((base/fn).read_bytes()).hexdigest()==sha
with (build/'cpp_profile.bin').open('rb') as f:
    for k in range(3):
        data=f.read(struct.unpack('<I',f.read(4))[0]*4)
    assert data==(base/'D.bin').read_bytes()
print('D.bin match',len(data),hashlib.sha256(data).hexdigest())
def load(p,n):
    b=p.read_bytes()
    a=struct.unpack('<%df'%(n*200),b)
    assert all(math.isfinite(x) for x in a)
    return [a[i:i+n] for i in range(0,len(a),n)]
a,b=[load(build/('cpp_'+k+'.bin'),64) for k in ('commands','dual')]
ok=True
for m in (1,2):
    g=load(base/('golden%d.bin'%m),48)
    for k,name in enumerate(['core','update','dual']):
        start=16*(m-1+(2 if k else 0))
        r=max((abs(p[j+start]-q[j+k*16]),i,j,p[j+start],q[j+k*16]) for i,(p,q) in enumerate(zip(b if k==2 else a,g)) for j in range(16))
        ok &= r[0]<1e-5
        print('%s%d 200x16 max=%g row=%d port=%d cpp=%.9g matlab=%.9g'%(name,m,*r))
assert ok
