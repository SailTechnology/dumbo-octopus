"""Stage repository sources in a real ASCII directory for Windows ESP tools."""
import json
import hashlib
import re
from pathlib import Path
import shutil
import sys

sys.stdout.reconfigure(encoding="utf-8")
source = Path(__file__).resolve().parents[1]
stage = Path(sys.argv[1]).absolute()
build_root = Path("H:/Temp/Codex/dumbo-controller-bench")
relative = stage.relative_to(build_root)
assert relative.name == "source" and len(relative.parts) in (1, 2)
if len(relative.parts) == 2:
    assert re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,47}", relative.parts[0])
assert stage.resolve() == stage, "Build directory must be a real directory, not a junction"
marker = stage / ".dumbo-build-source.json"
previous = json.loads(marker.read_text(encoding="utf-8")) if marker.exists() else {}
if previous:
    assert previous["source"] == str(source), "Build directory belongs to another source tree"
else:
    assert not any(stage.iterdir()), "Refusing to use an unmarked nonempty build directory"

excluded_dirs = {".git", ".pio", ".vscode", "build", "hardware", "__pycache__", ".pytest_cache"}
excluded_files = {"compile_commands.json", ".dumbo-build-source.json", "controller.code-workspace"}
# ESP-IDF keeps previously generated sdkconfig values ahead of defaults. Regenerate
# only when the authoritative defaults change; otherwise socket/console fixes can
# silently disappear from the actual image.
defaults_hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in source.glob('sdkconfig*.defaults')}
if previous.get('defaults_hashes') != defaults_hashes:
    for generated_name in ('sdkconfig.esp32s3_zero_n8r8', 'sdkconfig.esp32s3_zero'):
        generated = stage / generated_name
        assert generated.resolve().is_relative_to(stage)
        if generated.is_file():
            generated.unlink()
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
for private_name in ("wifi_credentials.local.h", "ota_credentials.local.h"):
    private_source = Path.home() / ".cache/dumbo-controller/private" / private_name
    if private_source.is_file():
        private_target = stage / "include" / private_name
        private_target.parent.mkdir(parents=True, exist_ok=True)
        if not private_target.exists() or private_target.read_bytes() != private_source.read_bytes():
            shutil.copy2(private_source, private_target)
        files.append("include/" + private_name)
for name in set(previous.get("files", [])) - set(files):
    target = stage / name
    assert target.resolve().is_relative_to(stage)
    if target.is_file():
        target.unlink()
marker.write_text(json.dumps({"source": str(source), "files": files, "defaults_hashes": defaults_hashes}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print("Build sources synchronized to " + str(stage))
