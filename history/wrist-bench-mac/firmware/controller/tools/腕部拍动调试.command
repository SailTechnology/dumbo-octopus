#!/bin/zsh
# 双击启动腕部拍动调试台；主板地址可在打开后的页面里修改。
cd "$(dirname "$0")/../../.." || exit 1
exec python3 firmware/controller/tools/wrist_flap_debug.py --url http://172.20.10.2 --open
