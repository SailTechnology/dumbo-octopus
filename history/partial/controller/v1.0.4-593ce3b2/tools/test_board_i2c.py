import argparse
import os
from pathlib import Path
import subprocess

parser=argparse.ArgumentParser()
parser.add_argument('--cc',type=Path,required=True)
parser.add_argument('--output',type=Path,required=True)
args=parser.parse_args()
root=Path(__file__).resolve().parents[1]
out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
sdk=out/'sdk'
for name in ('esp_err.h','driver/gpio.h','driver/i2c_master.h','esp_timer.h','freertos/FreeRTOS.h','freertos/semphr.h'):
    target=sdk/name;target.parent.mkdir(parents=True,exist_ok=True)
    target.write_text('/* Test declarations supplied by test_board_i2c.c */\n',encoding='utf-8')
env=dict(os.environ,PATH=str(args.cc.parent)+os.pathsep+os.environ.get('PATH',''))
exe=out/'test_board_i2c.exe'
subprocess.run([str(args.cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',str(sdk),'-I',str(root/'include'),
                str(root/'tests/test_board_i2c.c'),'-o',str(exe)],check=True,env=env)
result=subprocess.run([str(exe)],check=True,env=env,capture_output=True,text=True)
(out/'result.txt').write_text(result.stdout,encoding='utf-8')
print(result.stdout.strip())
