"""WP4 production-header tests, provenance and independent WP3 load comparison."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--cc',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
root=Path(__file__).resolve().parents[1]
project=root.parents[1]
out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',TEMP=str(out),TMP=str(out),
         PATH=str(a.cc.parent)+os.pathsep+os.environ.get('PATH',''))

def run(args,**kwargs):
    return subprocess.run(list(map(str,args)),check=True,env=env,**kwargs)

run([sys.executable,root/'tools/generate_wp4_tables.py','--check'])
reference=project/'仿真对比/WaterLily_多工况优化_20261110/offline_control/fin_gait_v2.h'
assert reference.read_bytes()==(root/'include/fin_gait_v2.h').read_bytes(), 'Trajectory reference diverged'
exe=out/'test_wp4.exe'
run([a.cc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',root/'include',root/'tests/test_wp4_control.c','-lm','-o',exe])
result=run([exe,out/'replay.jsonl'],capture_output=True,text=True)
data=json.loads(result.stdout)
frames=[json.loads(line) for line in (out/'replay.jsonl').read_text().splitlines()]
assert len(frames)==1600 and {f['mode'] for f in frames}=={0,1,2,3}
assert {1,2,3}.issubset({f['state'] for f in frames})
assert all(not f['hardware_ready'] for f in frames)
assert all(len(f['pwm_us'])==5 and all(0<=x<=4096 for x in f['pwm_us']) for f in frames)
assert any(not f['motion_valid'] and f['imu_valid'] for f in frames)

# Use the original WP3 Model/load implementation, not the exporter's arithmetic.
# This evaluates one load point, without stepping or re-running its dynamics.
model_python=Path(os.environ.get('WP4_MODEL_PYTHON','H:/Runtimes/plane-capture-py312/python.exe'))
if not model_python.is_file():
    model_python=Path(sys.executable)
code="""
import json,runpy,sys
ns=runpy.run_path(sys.argv[1],run_name='wp4_reference')
np=ns['np'];m=ns['Model']()
b,D,up,dn=m.nominal(np.array([False]))
u=np.array([[.82-.75,3.,0.,.14,.096607,0.,0.,0.]])
print(json.dumps(ns['load'](b,D,up,dn,u)[0].tolist()))
"""
expected=json.loads(run([model_python,'-B','-X','utf8','-c',code,project/'WP3_降阶闭环_20261114/rom.py'],
                        capture_output=True,text=True).stdout)
max_error=max(abs(x-y) for x,y in zip(expected,data['prediction_reference']))
assert max_error<1e-12
data.update(hardware_io=False,closed_loop_plant_validation=False,wp3_load_max_error_SI=max_error,
            trajectory_sha256=hashlib.sha256(reference.read_bytes()).hexdigest(),
            model_input_sha256=hashlib.sha256((project/'WP3_降阶闭环_20261114/inputs/model_inputs.json').read_bytes()).hexdigest(),
            compile_flags=['-std=c11','-O2','-Wall','-Wextra','-Werror'],
            replay='replay.jsonl',calibration='nominal_unmeasured',hardware_ready=False)
(out/'result.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print(json.dumps(data,ensure_ascii=False))
