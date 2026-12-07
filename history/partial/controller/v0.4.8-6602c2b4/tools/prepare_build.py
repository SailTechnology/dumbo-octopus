"""Stage repository sources in a real ASCII directory for Windows ESP tools."""
import json
from pathlib import Path
import shutil
import sys

sys.stdout.reconfigure(encoding="utf-8")
source = Path(__file__).resolve().parents[1]
stage = Path(sys.argv[1]).absolute()
assert stage == Path.home() / "esp-projects/dumbo-controller-build"
assert stage.resolve() == stage, "Build directory must be a real directory, not a junction"
marker = stage / ".dumbo-build-source.json"
previous = json.loads(marker.read_text(encoding="utf-8")) if marker.exists() else {}
if previous:
    assert previous["source"] == str(source), "Build directory belongs to another source tree"
else:
    assert not any(stage.iterdir()), "Refusing to use an unmarked nonempty build directory"

excluded_dirs = {".git", ".pio", ".vscode", "build", "hardware", "__pycache__", ".pytest_cache"}
excluded_files = {"compile_commands.json", ".dumbo-build-source.json", "controller.code-workspace"}
files = []
for path in source.rglob("*"):
    relative = path.relative_to(source)
    if any(part in excluded_dirs for part in relative.parts) or path.name in excluded_files:
        continue
    if not path.is_file():
        continue
    # Generated SDK settings are kept with the compiler output, not copied back in.
    if path.name.startswith("sdkconfig") and not path.name.endswith(".defaults"):
        continue
    target = stage / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.exists() or target.read_bytes() != path.read_bytes():
        shutil.copy2(path, target)
    files.append(relative.as_posix())
private_wifi = Path.home() / ".cache/dumbo-controller/private/wifi_credentials.local.h"
if private_wifi.is_file():
    private_target = stage / "include/wifi_credentials.local.h"
    private_target.parent.mkdir(parents=True, exist_ok=True)
    if not private_target.exists() or private_target.read_bytes() != private_wifi.read_bytes():
        shutil.copy2(private_wifi, private_target)
    files.append("include/wifi_credentials.local.h")
for name in set(previous.get("files", [])) - set(files):
    target = stage / name
    assert target.resolve().is_relative_to(stage)
    if target.is_file():
        target.unlink()
marker.write_text(json.dumps({"source": str(source), "files": files}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print("Build sources synchronized to " + str(stage))
