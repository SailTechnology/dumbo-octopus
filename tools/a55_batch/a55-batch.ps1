[CmdletBinding()]
param([Parameter(ValueFromRemainingArguments=$true)][string[]]$Arguments)
$ErrorActionPreference='Stop'
$python='H:\CodexData\HomeData\tmp\octopus-hover-env\Scripts\python.exe'
$scratch='H:\Temp\Codex\dumbo-controller-bench\runtime'
if (-not (Test-Path -LiteralPath $python)) { throw "缺少项目Python环境：$python" }
New-Item -ItemType Directory -Path $scratch -Force | Out-Null
$env:PYTHONUTF8='1'
$env:PYTHONDONTWRITEBYTECODE='1'
$env:TEMP=$scratch
$env:TMP=$scratch
& $python (Join-Path $PSScriptRoot 'batch.py') @Arguments
if ($LASTEXITCODE -ne 0) { throw '台架操作未完成；已经发出ARM时请先读状态，不要重复启动。' }
