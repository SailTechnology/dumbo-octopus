import subprocess
import argparse
from pathlib import Path
root = Path(__file__).resolve().parents[1]
p = argparse.ArgumentParser()
p.add_argument('--output',type=Path,default=Path('H:/Temp/Codex/dumbo-depth-tests'))
p.add_argument('--cc',type=Path,default=Path.home()/'.codex/tmp/octopus-lbm-runtime/llvm-mingw-20261006-ucrt-x86_64/bin/clang.exe')
a = p.parse_args()
out = a.output
out.mkdir(parents=True, exist_ok=True)
stubs = out / 'depth_state_sdk'
for name in ('esp_err.h', 'esp_http_server.h', 'driver/gpio.h', 'driver/i2c_master.h', 'esp_attr.h', 'esp_log.h', 'esp_timer.h', 'freertos/FreeRTOS.h', 'freertos/task.h', 'freertos/semphr.h'):
    path = stubs / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('#include "test_depth_sdk.h"\n', encoding='utf-8')
cc = a.cc
exe = out / 'test_depth_state.exe'
subprocess.run([str(cc), '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(stubs), '-I', str(root/'tests'), '-I', str(root/'include'), str(root/'tests/test_depth_state.c'), str(root/'main/depth_i2c_protocol.c'), '-lm', '-o', str(exe)], check=True)
subprocess.run([str(exe)], check=True)
