#!/bin/zsh
set -eu
umask 077
cd "${0:A:h}/地面站"
python_bin="$HOME/.cache/dumbo-controller/pio-venv/bin/python"
[[ -x "$python_bin" ]] || python_bin=/usr/bin/python3
data="$HOME/Library/Application Support/DumboGroundStation-Sessions/R66-1.9.6-V1"

# 旧版 app.py 检测到版本不同时会尝试关闭原服务。这里保留现有会话。
if /usr/sbin/lsof -nP -iTCP:8894 -sTCP:LISTEN >/dev/null 2>&1; then
  print '8894 端口正在使用。请先核对已开启的地面站，本次未替换任何服务。'
  exit 1
fi
args=(--port 8894 --page motion --no-discovery --data "$data")
if [[ "${1:-}" == --no-browser ]]; then
  args+=(--no-browser)
fi
print 'V1 地面站 1.9.6 启动时不自动连接主板。关闭本窗口或网页不会停止板上任务。'
print '结束任务请先执行急停并核实 PWM 已关闭。停止本地服务请按 Control+C。'
exec "$python_bin" -B -X utf8 app.py "${args[@]}"
