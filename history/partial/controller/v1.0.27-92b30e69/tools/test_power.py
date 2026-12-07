"""Offline host test of the production power polling task; no hardware access."""
import argparse
import json
import os
from pathlib import Path
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", type=Path, default=Path.home() / ".codex/tmp/octopus-lbm-runtime/llvm-mingw-20261006-ucrt-x86_64/bin/clang.exe")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    source = Path(__file__).resolve().parents[1]
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    stubs = output / "sdk_stubs"
    for name in ("esp_err.h", "esp_http_server.h", "driver/gpio.h", "driver/i2c_master.h", "esp_adc/adc_oneshot.h",
                 "esp_adc/adc_cali.h", "esp_adc/adc_cali_scheme.h", "esp_log.h", "esp_timer.h",
                 "freertos/FreeRTOS.h", "freertos/task.h", "freertos/semphr.h"):
        target = stubs / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text("/* Host declarations live in the test source. */\n", encoding="utf-8")
    executable = output / ("test_power_schedule.exe" if os.name == "nt" else "test_power_schedule")
    environment = dict(os.environ)
    environment["PATH"] = str(args.cc.parent) + os.pathsep + environment.get("PATH", "")
    subprocess.run([str(args.cc), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-variable", "-Wno-unused-parameter",
                    "-I", str(stubs), "-I", str(source / "include"),
                    str(source / "tests/test_power_schedule.c"), "-o", str(executable)],
                   check=True, env=environment)
    result = subprocess.run([str(executable)], check=True, capture_output=True, text=True, env=environment)
    print(result.stdout.strip())
    (output / "native_tests.json").write_text(json.dumps({"power_schedule": result.stdout.strip()}, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
