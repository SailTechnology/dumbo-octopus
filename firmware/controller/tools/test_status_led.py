"""Host checks of production LED timing and task interlocks; never access hardware."""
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
    environment = dict(os.environ)
    environment["PATH"] = str(args.cc.parent) + os.pathsep + environment.get("PATH", "")
    results = {}
    for name in ("policy", "runtime"):
        stubs = output / (name + "_stubs")
        for filename in ("esp_err.h", "esp_http_server.h", "driver/gpio.h", "driver/rmt_tx.h",
                         "driver/rmt_encoder.h", "esp_log.h", "esp_timer.h", "freertos/FreeRTOS.h", "freertos/task.h"):
            target = stubs / filename
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text("typedef int esp_err_t;\n" if name == "policy" and filename == "esp_err.h"
                              else "/* Host doubles are supplied in the test source. */\n", encoding="utf-8")
        executable = output / ("test_status_led_" + name + (".exe" if os.name == "nt" else ""))
        command = [str(args.cc), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                   "-Wno-unused-parameter", "-Wno-unused-variable", "-I", str(stubs),
                   "-I", str(source / "include"), str(source / "tests" / ("test_status_led_" + name + ".c")),
                   "-lm", "-o", str(executable)]
        subprocess.run(command, env=environment, check=True)
        result = subprocess.run([str(executable)], env=environment, check=True, capture_output=True, text=True)
        results[name] = result.stdout.strip()
        print(results[name])
    (output / "native_tests.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
