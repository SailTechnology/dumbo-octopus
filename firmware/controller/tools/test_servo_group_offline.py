"""Compile/run fault injection against the production five-channel servo controller."""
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
stubs = out/'sdk'
for name in ('esp_err.h','esp_http_server.h','driver/gpio.h','driver/ledc.h','esp_log.h','esp_timer.h','esp_sleep.h',
             'freertos/FreeRTOS.h','freertos/semphr.h','freertos/task.h'):
    path = stubs/name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('/* Definitions are supplied by the fault-injection harness. */\n', encoding='utf-8')
env = dict(os.environ)
env['PATH'] = str(args.cc.parent)+os.pathsep+env.get('PATH','')
exe = out/'test_servo_group.exe'
subprocess.run([str(args.cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-variable',
    '-I',str(stubs),'-I',str(root/'include'),str(root/'tests/test_servo_group_runtime.c'),'-lm','-o',str(exe)],
    check=True,env=env)
completed = subprocess.run([str(exe)],check=True,env=env,capture_output=True,text=True)
print(completed.stdout.strip())
for name in ('test_water_envelope', 'test_water_online', 'test_water_coord',
             'test_r66_coord_adaptive', 'test_r66_coord_adaptive_loop',
             'test_maneuver_depth', 'test_r66_maneuver', 'test_r66_maneuver_loop', 'test_r66_wrist_assist',
             'test_r66_wrist_pool', 'test_r66_grasp', 'test_r66_c5', 'test_r66_w480_loop'):
    water=out/(name+'.exe')
    subprocess.run([str(args.cc),'-std=c11','-O2','-Wall','-Wextra','-Werror',
        '-I',str(root/'include'),str(root/'tests'/(name+'.c')),'-lm','-o',str(water)],
        check=True,env=env)
    if name in ('test_r66_maneuver_loop','test_r66_w480_loop'):
        with (out/(name.removeprefix('test_r66_')+'.csv')).open('wb') as csv:
            subprocess.run([str(water)],check=True,env=env,stdout=csv)
    else:
        subprocess.run([str(water)],check=True,env=env)
(out/'result.json').write_text(json.dumps({'passed':True,'evidence':'host_fault_injection_not_physical_stall',
    'output':completed.stdout},indent=2),encoding='utf-8')
