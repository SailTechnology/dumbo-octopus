"""One command validates parameter contracts, production C and ground-station logic."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--cc',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
a=p.parse_args();root=Path(__file__).resolve().parents[1];station=root.parents[1]/'地面站'
out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',TEMP=str(out),TMP=str(out),PATH=str(a.cc.parent)+os.pathsep+os.environ.get('PATH',''))
def run(args,cwd=root):subprocess.run(list(map(str,args)),cwd=cwd,env=env,check=True)
run([sys.executable,root/'tools/generate_parameters.py','--check'])
run([sys.executable,'-m','unittest','test_parameters','test_motion','test_station','test_unification','-q'],station)
for name in ('test_motion_offline.py','test_servo_group_offline.py','test_wp4_offline.py'):
    run([sys.executable,root/'tools'/name,'--cc',a.cc,'--output',out/Path(name).stem])
stubs=out/'sdk';stubs.mkdir(exist_ok=True)
for name in ('esp_err.h','nvs.h'):(stubs/name).write_text('/* Harness supplies declarations. */\n')
cjson=Path.home()/'.platformio/packages/framework-espidf/components/json/cJSON'
exe=out/'test_parameter_store.exe'
run([a.cc,'-std=c11','-Wall','-Wextra','-Werror','-I',stubs,'-I',root/'include','-I',cjson,root/'tests/test_parameter_store.c',root/'main/parameter_codec.c',cjson/'cJSON.c','-o',exe])
run([exe])
for file in ('parameters.js','app.js','motion-math.js','control-algorithms.js','servo-group.js'):run(['node','--check',station/'web'/file])
run(['node',station/'test_sine_stroke.cjs'])
run([sys.executable,root/'tools/compare_algorithms.py','--cc',a.cc,'--output',out/'comparison','--smoke'])
print('PASS all offline checks; hardware output was not exercised.')
