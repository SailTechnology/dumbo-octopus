"""Host test of the production HTTP admission path using real cJSON."""
import argparse
import os
from pathlib import Path
import subprocess

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--cc',type=Path,required=True)
p.add_argument('--output',type=Path,required=True)
p.add_argument('--cjson',type=Path,required=True)
a=p.parse_args();root=Path(__file__).resolve().parents[1];out=a.output.resolve();stubs=out/'sdk'
for name in ('esp_err.h','esp_http_server.h','driver/gpio.h','driver/ledc.h','esp_log.h','esp_timer.h','esp_sleep.h','nvs.h',
             'freertos/FreeRTOS.h','freertos/semphr.h','freertos/task.h','mbedtls/sha256.h'):
    file=stubs/name;file.parent.mkdir(parents=True,exist_ok=True);file.write_text('/* Host declarations supplied by harness. */\n')
env=dict(os.environ);env['PATH']=str(a.cc.parent)+os.pathsep+env.get('PATH','')
exe=out/'test_control_http.exe'
subprocess.run([str(a.cc),'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-variable',
    '-I',str(stubs),'-I',str(root/'include'),'-I',str(a.cjson.parent),
    str(root/'tests/test_control_http_runtime.c'),str(a.cjson),'-lm','-o',str(exe)],check=True,env=env)
result=subprocess.run([str(exe)],check=True,env=env,capture_output=True,text=True)
(out/'control_http.log').write_text(result.stdout,encoding='utf-8');print(result.stdout.strip())
