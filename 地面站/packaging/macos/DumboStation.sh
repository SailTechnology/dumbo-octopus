#!/bin/sh
set -eu
CONTENTS=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
PYTHON="$CONTENTS/Resources/runtime/bin/python3.12"
if [ ! -f "$PYTHON" ]; then
  /usr/bin/osascript -e 'display dialog "运行环境不完整，请重新解压原始 ZIP 包。" with title "章鱼地面站" buttons {"好"} default button 1'
  exit 1
fi
# Archive Utility should preserve the ZIP mode; repair this one executable if needed.
if [ ! -x "$PYTHON" ]; then /bin/chmod u+x "$PYTHON"; fi
unset PYTHONHOME PYTHONPATH PYTHONSTARTUP
export PYTHONDONTWRITEBYTECODE=1
exec "$PYTHON" -I -X utf8 "$CONTENTS/Resources/portable_launcher.py" "$@"
