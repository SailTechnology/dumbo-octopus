"""Host analytic phase checks plus the C / browser generator parity trace."""
import argparse
import json
import os
from pathlib import Path
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cc', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=True)
env = dict(os.environ, PATH=str(args.cc.parent)+os.pathsep+os.environ.get('PATH', ''))
outputs = {}
stable=out/'test_motion_stability.exe'
subprocess.run([str(args.cc.with_name('g++.exe')),'-std=c++20','-O2','-Wall','-Wextra','-Werror',
                '-I',str(root/'include'),str(root/'tests/test_motion_stability.cpp'),'-o',str(stable)],check=True,env=env)
outputs['stability']=subprocess.run([str(stable)],check=True,env=env,capture_output=True,text=True).stdout
for name in ('test_control_algorithms', 'test_unified_control', 'test_motion_frequency', 'test_motion_trace'):
    exe = out/(name+'.exe')
    subprocess.run([str(args.cc), '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I', str(root/'include'), str(root/'tests'/(name+'.c')), '-o', str(exe)],
                   check=True, env=env)
    result = subprocess.run([str(exe)], env=env, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stderr or result.stdout or f'{name}: {result.returncode}')
    outputs[name] = result.stdout
trace = out/'motion_trace.json'
trace.write_text(outputs['test_motion_trace'], encoding='utf-8')
parity = subprocess.run(['node', str(root.parents[1]/'地面站/test_motion_math.cjs'), str(trace)],
                        check=True, capture_output=True, text=True, encoding='utf-8', env=env)
report = dict(passed=True, hardware_io=False, unified=outputs['test_unified_control'].strip(), analytic=outputs['test_motion_frequency'].strip(),
              stability=outputs['stability'].strip(),parity=json.loads(parity.stdout))
(out/'result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
print(json.dumps(report))
