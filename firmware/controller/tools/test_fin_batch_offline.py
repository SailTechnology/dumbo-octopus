"""Host test of the production A55 batch using a compiled synthetic full plan."""
import argparse, hashlib, os, subprocess, sys
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--cc',required=True,type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--bundle',required=True,type=Path)
p.add_argument('--cjson',type=Path,default=Path.home()/'.platformio/packages/framework-espidf/components/json/cJSON')
a=p.parse_args();root=Path(__file__).resolve().parents[1];out=a.output.resolve();stubs=out/'sdk'
for name in ('esp_err.h','esp_http_server.h','driver/gpio.h','driver/ledc.h','esp_log.h','esp_timer.h','esp_sleep.h',
             'freertos/FreeRTOS.h','freertos/semphr.h','freertos/task.h','nvs.h','mbedtls/sha256.h'):
    f=stubs/name;f.parent.mkdir(parents=True,exist_ok=True);f.touch()
env=dict(os.environ,PATH=str(a.cc.parent)+os.pathsep+os.environ.get('PATH',''),TMP=str(out),TEMP=str(out))
js=a.cjson;exe=out/'fin_batch.exe';libs=['-lbcrypt'] if sys.platform=='win32' else []
subprocess.run(list(map(str,[a.cc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-Wno-unused-variable',
    '-Wno-deprecated-declarations','-I',stubs,'-I',root/'include','-I',js,root/'tests/test_fin_batch.c',js/'cJSON.c',*libs,'-o',exe])),env=env,check=True)
(a.bundle/'collected').mkdir(exist_ok=True)
result=subprocess.run([str(exe),str(a.bundle),hashlib.sha256((a.bundle/'manifest.json').read_bytes()).hexdigest()],env=env,capture_output=True,text=True)
(out/'result.txt').write_text(result.stdout+'\n'+result.stderr,encoding='utf-8');print(result.stdout);print(result.stderr);result.check_returncode()
