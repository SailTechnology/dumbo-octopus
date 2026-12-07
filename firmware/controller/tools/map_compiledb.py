"""Map source identities for the editor while keeping compiler arguments ASCII."""
import json
from pathlib import Path
import sys

database, target, stage, source = map(Path, sys.argv[1:])
commands = json.loads(database.read_text(encoding="utf-8"))
count = 0
for command in commands:
    filename = Path(command["file"])
    if not filename.is_absolute():
        filename = (Path(command["directory"]) / filename).resolve()
    if filename.is_relative_to(stage):
        command["file"] = str(source / filename.relative_to(stage))
        count += 1
if not count:
    raise RuntimeError("No project sources found in the compilation database")
target.write_text(json.dumps(commands, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print("Editor compile commands mapped:", count, "source files")
