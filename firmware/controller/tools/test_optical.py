"""Build/run production optical math and sampler tests with a host C compiler."""
import argparse
import json
import os
import re
import subprocess
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", type=Path, default=Path.home()/".codex/tmp/octopus-lbm-runtime/llvm-mingw-20261006-ucrt-x86_64/bin/clang.exe")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    source = Path(__file__).resolve().parents[1]
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=True)
    stubs = out/"sdk_stubs"; stubs.mkdir(exist_ok=True)
    for name in ["esp_err.h", "esp_http_server.h", "driver/i2c_master.h", "driver/gptimer.h", "esp_attr.h", "esp_heap_caps.h", "esp_log.h", "esp_random.h", "esp_rom_sys.h", "esp_timer.h", "freertos/FreeRTOS.h", "freertos/queue.h", "freertos/task.h", "nvs.h", "driver/gpio.h", "freertos/semphr.h", "esp_adc/adc_oneshot.h", "esp_adc/adc_cali.h", "esp_adc/adc_cali_scheme.h"]:
        target = stubs/name; target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text('#include "test_sdk.h"\n', encoding="utf-8")
    env = dict(os.environ); env["PATH"] = str(args.cc.parent)+os.pathsep+env.get("PATH", "")
    results = {}
    for name in ("calibration", "runtime"):
        exe = out/("test_optical_"+name+(".exe" if os.name=="nt" else ""))
        command = [str(args.cc), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-variable", "-I", str(stubs), "-I", str(source/"tests/optical_sdk"), "-I", str(source/"include"), str(source/"main/optical_calibration.c"), str(source/f"tests/test_optical_{name}.c"), "-o", str(exe)]
        subprocess.run(command, check=True, env=env)
        result = subprocess.run([str(exe)], check=True, env=env, capture_output=True, text=True)
        results[name] = result.stdout.strip(); print(result.stdout.strip())
    html = (source/"main/web/index.html").read_text(encoding="utf-8")
    script = out/"web_script.js"
    script.write_text(re.search(r"<script>(.*?)</script>", html, re.S)[1], encoding="utf-8")
    subprocess.run(["node", "--check", str(script)], check=True)
    results["javascript_syntax"] = "pass"
    (out/"native_tests.json").write_text(json.dumps(results, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
