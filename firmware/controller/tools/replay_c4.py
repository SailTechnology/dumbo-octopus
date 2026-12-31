"""Replay recorded requests. Compare the firmware port with the Windows preview."""
import json, csv, hashlib, subprocess, sys, tempfile, statistics
from pathlib import Path
base,log,out=map(Path,sys.argv[1:])
out.mkdir(exist_ok=True,parents=True)
inc=Path(__file__).resolve().parents[1]/'include'
model=base/'R66_组合耦合研究_C1/response_972.json'
assert hashlib.sha256(model.read_bytes()).hexdigest() in (inc/'r66_c4_model.h').read_text()
original=(base/'R66_拍内策略_P1/deploy/p1.h').read_text()
layer=(inc/'r66_c4_model.h').read_text().split('static const float c4_w0',1)[1].split('#define C4_TAU')[0]
reference=original[:original.index('static const float p1_w0')]+'static const float p1_w0'+layer.replace('c4_', 'p1_')+original[original.index('/* Hz, signed A'):]
code="""
#include "r66_c4.h"
#include "ref.h"
#include <stdio.h>
#include <assert.h>
int main(void){
    float x,z,m,w,b;
    while(scanf("%f%f%f%f%f",&x,&z,&m,&w,&b)==5){
        c4_goal_t v; p1_goal_t ref; float proxy[3];
        assert(c4_allocate(x,z,m,w,b,&v) && p1_allocate(x,z,m,w,b,&ref));
        assert(c4_forward(&v.q,w!=0,proxy));
        #define MATCH(k) assert(v.q.k==ref.q.k)
        MATCH(f);MATCH(a);MATCH(b);MATCH(c);MATCH(d);MATCH(r0);MATCH(rp);MATCH(l0);MATCH(lp);
        printf("%.6f %.6f %.6f %.6f %.6f\\n",v.q.f,v.q.a,v.q.b,proxy[1],c4_bound(v.q));
    }
}
"""
samples=[s for s in map(json.loads,log.read_text().splitlines()) if s['type']=='sample']
def row(s):
    x,z,m=(s['target_wrench'][k]*1000 for k in (4,2,3))
    return (x,z,m,int(s['pwm_us'][2]!=500),.5)
cases=[row(s) for s in samples]
assert len(samples)==3969
with tempfile.TemporaryDirectory() as tmp:
    temp=Path(tmp)
    (temp/'ref.h').write_text(reference)
    subprocess.run(['cc','-I',str(inc),'-I',tmp,'-ffp-contract=off','-x','c','-','-lm','-o',str(temp/'check')],input=code,text=True,check=True)
    values=subprocess.check_output([str(temp/'check')],input=''.join(' '.join(map(str,r))+'\n' for r in cases),text=True)
result=[list(map(float,s.split())) for s in values.splitlines()]
assert len(result)==len(cases)
with (out/'C4-replay.csv').open('w') as f:
    writer=csv.writer(f)
    writer.writerow('seq s2_us fx_mN fz_mN mz_mNm wrist beta Hz A_deg B_deg Fz_proxy_mN bound_dps'.split())
    for s,cmd,v in zip(samples,cases,result):writer.writerow([s['seq'],s['pwm_us'][2],*cmd,*v])
first=next(i for i,s in enumerate(samples) if s['allocation_flags']>>31)
group=result[first+100:first+750]
print('frames',len(result),'open',sum(not r[3] for r in cases),'partial',sum(500<s['pwm_us'][2]<2500 for s in samples),'folded',sum(s['pwm_us'][2]==2500 for s in samples))
print('mean lift seconds 2-15',list(map(statistics.mean,zip(*group))))
print('max bound',max(r[-1] for r in result))
