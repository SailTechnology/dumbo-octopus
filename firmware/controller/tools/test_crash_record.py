"""Host fault injection of the production RTC crash recorder; no device access."""
import argparse
import os
from pathlib import Path
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--cc', type=Path, required=True)
p.add_argument('--cjson', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
root = Path(__file__).resolve().parents[1]
sdk = a.output/'sdk'
for name in ('esp_http_server.h','esp_attr.h','esp_app_desc.h','esp_idf_version.h',
             'esp_memory_utils.h','esp_private/panic_internal.h','esp_system.h',
             'freertos/FreeRTOS.h','freertos/task.h','xtensa/xtensa_context.h'):
    target = sdk/name
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text('/* Declarations in test_crash_record.c. */\n')
exe = a.output/('crash-test.exe' if os.name=='nt' else 'crash-test')
subprocess.run([a.cc,'-std=c11','-O2','-Wall','-Wextra','-Werror','-I',sdk,
                '-I',root/'include','-I',a.cjson.parent,root/'tests/test_crash_record.c',
                a.cjson,'-o',exe],check=True)
subprocess.run([exe],check=True)
