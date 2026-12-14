"""Build and run the hardware installation NVS and HTTP host tests."""
import argparse
import os
import subprocess
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", "--cc", type=Path, required=True)
    parser.add_argument("--cjson-root", type=Path, required=True)
    parser.add_argument("--build-dir", "--output", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    compiler = args.compiler.resolve()
    cjson = args.cjson_root.resolve()
    out = args.build_dir.resolve()
    if not compiler.is_file():
        parser.error(f"compiler not found: {compiler}")
    if not (cjson / "cJSON.c").is_file() or not (cjson / "cJSON.h").is_file():
        parser.error(f"cJSON.c and cJSON.h required in: {cjson}")
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env["PATH"] = str(compiler.parent) + os.pathsep + env.get("PATH", "")
    common = [str(compiler), "-std=c11", "-Wall", "-Wextra", "-Werror",
              "-I", str(root / "tests/hardware_installation_stubs"),
              "-I", str(root / "include"), "-I", str(cjson),
              str(root / "main/hardware_installation.c")]
    cases = {
        "nvs": [root / "tests/test_hardware_installation.c"],
        "http": [root / "main/hardware_installation_http.c",
                 root / "tests/test_hardware_installation_http.c"],
    }
    for name, sources in cases.items():
        executable = out / ("test_hardware_installation_" + name + (".exe" if os.name == "nt" else ""))
        command = common + [str(p) for p in sources] + [str(cjson / "cJSON.c"), "-lm", "-o", str(executable)]
        subprocess.run(command, check=True, env=env)
        subprocess.run([str(executable)], check=True, env=env)


if __name__ == "__main__":
    main()
