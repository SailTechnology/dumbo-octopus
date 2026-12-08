"""Run production C recorder plus CLI archive tests on a Linux host.

Example: python test_optical_link_record_runner.py --output /mnt/h/Temp/Codex/optical-link-test
Requires an existing C compiler and libcjson.so.1; installs nothing.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys

p = argparse.ArgumentParser(description=__doc__)
p.add_argument("--output", type=Path, required=True)
p.add_argument("--cc", default="gcc")
p.add_argument("--cjson-link", default="-l:libcjson.so.1")
a = p.parse_args()
root = Path(__file__).resolve().parents[1]
out = a.output.resolve(); sdk = out / "sdk"
for name in ("esp_err.h", "esp_http_server.h", "esp_timer.h", "cJSON.h", "freertos/FreeRTOS.h"):
    path = sdk / name; path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("/* declarations provided by test harness */\n")
env = dict(os.environ, TMPDIR=str(out), PYTHONDONTWRITEBYTECODE="1", OPTICAL_LINK_FIXTURE=str(out))
exe = out / "test_recorder"
subprocess.run([a.cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-I", str(root / "include"), "-I", str(sdk),
                str(root / "tests/test_optical_link_record.c"), str(root / "main/optical_link_decoder.c"),
                str(root / "main/optical_link_pool.c"),
                str(root / "main/optical_link_strength.c"),
                a.cjson_link, "-lm", "-o", str(exe)], check=True, env=env)
subprocess.run([str(exe), str(out)], check=True, env=env)
subprocess.run([sys.executable, str(root / "tests/test_optical_link_record_cli.py")], check=True, env=env)
