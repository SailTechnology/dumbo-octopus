import subprocess
from pathlib import Path
root = Path(__file__).resolve().parents[1]
out = Path(r'H:\Temp\Codex\小飞象章鱼仿生\refactor_20261130')
out.mkdir(parents=True, exist_ok=True)
stubs = out / 'depth_http_sdk'
stubs.mkdir(exist_ok=True)
for name in ('esp_err.h', 'esp_http_server.h'):
    (stubs / name).write_text('#include "test_depth_sdk.h"\n', encoding='utf-8')
cc = Path(r'C:\Users\Sail\.codex\tmp\octopus-lbm-runtime\llvm-mingw-20261006-ucrt-x86_64\bin\clang.exe')
cjson = Path(r'C:\Users\Sail\.platformio\packages\framework-espidf\components\json\cJSON')
exe = out / 'test_depth_http.exe'
subprocess.run([str(cc), '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(stubs), '-I', str(root/'tests'), '-I', str(root/'include'), '-I', str(cjson), str(root/'tests/test_depth_http.c'), str(cjson/'cJSON.c'), '-lm', '-o', str(exe)], check=True)
subprocess.run([str(exe)], check=True)
