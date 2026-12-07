#!/bin/sh
set -u
BASE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
APP=""
for DIR in "$BASE" "$HOME/Desktop" "$HOME/Applications" /Applications; do
  if [ -d "$DIR/章鱼地面站.app" ]; then APP="$DIR/章鱼地面站.app"; break; fi
done
if [ -z "$APP" ]; then echo "找不到章鱼地面站.app，请把本工具放到应用旁边。"; else
  "$APP/Contents/MacOS/DumboStation" --diagnose
fi
printf "\n按回车关闭此窗口…"
read -r ANSWER
