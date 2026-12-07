"""Compile and fault-inject the production OTA implementation; no network/hardware."""
import argparse
import os
from pathlib import Path
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--cc', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
p.add_argument('--cjson', type=Path, required=True)
a = p.parse_args()
root = Path(__file__).resolve().parents[1]
out = a.output.resolve()
stubs = out / 'sdk'
for name in ('board_config.h', 'servo_test.h', 'navigation.h', 'optical_link.h', 'esp_err.h', 'esp_http_server.h',
             'esp_app_desc.h', 'esp_app_format.h', 'esp_log.h', 'esp_ota_ops.h', 'esp_system.h',
             'esp_timer.h', 'esp_wifi.h', 'esp_netif.h', 'mbedtls/sha256.h',
             'freertos/FreeRTOS.h', 'freertos/semphr.h'):
    target = stubs / name
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text('/* Host declarations supplied by the test harness. */\n')
# Deliberately synthetic, not the device credential.
(stubs / 'ota_credentials.local.h').write_text('#define DUMBO_OTA_TOKEN "' + 'a' * 64 + '"\n')
env = dict(os.environ, PATH=str(a.cc.parent) + os.pathsep + os.environ.get('PATH', ''))
exe = out / 'test_ota.exe'
subprocess.run([str(a.cc), '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                '-Wno-unused-parameter', '-Wno-unused-variable', '-I', str(stubs),
                '-I', str(root / 'include'), '-I', str(a.cjson.parent),
                str(root / 'tests/test_ota_runtime.c'), str(a.cjson), '-o', str(exe)], check=True, env=env)
result = subprocess.run([str(exe)], check=True, env=env, capture_output=True, text=True)
(out / 'ota.log').write_text(result.stdout, encoding='utf-8')
print(result.stdout.strip())
