"""Host logger -> both transfer formats -> station export and offline review."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

parser = argparse.ArgumentParser()
for name in ('cc', 'cjson', 'output'):
    parser.add_argument('--' + name, type=Path, required=True)
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
sdk = args.output.resolve() / 'sdk'
for name in ('esp_err.h', 'esp_http_server.h', 'esp_heap_caps.h', 'esp_timer.h',
             'freertos/FreeRTOS.h', 'freertos/task.h', 'freertos/semphr.h', 'driver/gpio.h'):
    stub = sdk / name
    stub.parent.mkdir(parents=True, exist_ok=True)
    stub.touch()
exe = sdk.parent / 'test_movement_log.exe'
env = dict(os.environ, PATH=str(args.cc.parent)+os.pathsep+os.environ['PATH'], R66_LOG_HARNESS=str(exe))
subprocess.run([args.cc, '-std=gnu11', '-O2', '-Wall', '-Werror', '-Wno-unused-variable',
                '-I', sdk, '-I', root/'include', '-I', args.cjson.parent,
                root/'tests/test_movement_log.c', args.cjson, '-lm', '-o', exe], check=True, env=env)
subprocess.run([exe], check=True, env=env)
subprocess.run([sys.executable, '-B', '-m', 'unittest', 'test_yaw_pipeline', 'test_movement_logs'],
               cwd=root.parents[1]/'地面站', check=True, env=env)
