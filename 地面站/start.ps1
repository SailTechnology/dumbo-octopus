[CmdletBinding()]
param([int]$Port = 8870, [switch]$NoBrowser, [switch]$Console, [switch]$Restart, [switch]$V1Pool,
    [ValidateSet('installation','parameters','overview','motion','mapping','servos','optical','navigation','logs','monitor','diagnostics','calibrate','beacons','fusion','layout','sensors','mission','simulation','records','settings','engineering','wrist')][string]$Page='overview')
$ErrorActionPreference = 'Stop'
$stationRoot = $PSScriptRoot
if ($V1Pool) {
    $Page = 'motion'
    if (-not $PSBoundParameters.ContainsKey('Port')) { $Port = 8882 }
    $poolData = Join-Path (Split-Path -Parent $stationRoot) '设备配置\地面站'
}
if ($Page -eq 'wrist' -and -not $PSBoundParameters.ContainsKey('Port')) { $Port = 8876 }
if (-not (Test-Path -LiteralPath 'H:\')) { throw 'AI Workshop H: is unavailable.' }
$env:TEMP='H:\Temp\Codex\小飞象章鱼仿生\refactor_20261130'
if ($Page -eq 'wrist') { $env:TEMP='H:\Temp\Codex\r66-wrist-depth-20261226' }
if ($V1Pool) { $env:TEMP='H:\Temp\Codex\R66V1-wrist\station' }
$env:TMP=$env:TEMP
$env:PYTHONDONTWRITEBYTECODE='1'
New-Item -ItemType Directory -Path $env:TEMP -Force | Out-Null
$candidates = @(
    (Join-Path $stationRoot 'runtime\python.exe'),
    'H:\Cache\user-cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe',
    (Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'),
    (Join-Path $env:LOCALAPPDATA 'Programs\Python\Python312\python.exe'),
    (Join-Path $env:LOCALAPPDATA 'Programs\Python\Python311\python.exe')
)
$stationPython = $candidates | Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
if (-not $stationPython) {
    $detectedPython = Get-Command python.exe -ErrorAction SilentlyContinue
    if ($detectedPython -and $detectedPython.Source -notlike '*\WindowsApps\*') { $stationPython = $detectedPython.Source }
}
if (-not $stationPython) { throw 'Python 3.10+ was not found. This station uses only the Python standard library; use a portable Python runtime in the runtime folder.' }
$stationArguments = @('-X', 'utf8', ('"' + (Join-Path $stationRoot 'app.py') + '"'), '--port', $Port, '--page', $Page)
if ($NoBrowser) { $stationArguments += '--no-browser' }
if ($Restart) { $stationArguments += '--restart' }
if ($Page -eq 'wrist') { $stationArguments += @('--no-discovery','--data',(Join-Path $env:TEMP 'station')) }
if ($V1Pool) { $stationArguments += @('--no-discovery','--data',('"' + $poolData + '"')) }
if ($Console) {
    $stationArguments[2] = Join-Path $stationRoot 'app.py'
    if ($V1Pool) { $stationArguments[-1] = $poolData }
    & $stationPython @stationArguments
    exit $LASTEXITCODE
}
$stationLogs = 'H:\Projects\小飞象章鱼仿生\设备配置\地面站\service'
if ($Page -eq 'wrist') { $stationLogs=Join-Path $env:TEMP 'service' }
if ($V1Pool) { $stationLogs=Join-Path $env:TEMP 'service' }
New-Item -ItemType Directory -Path $stationLogs -Force | Out-Null
$launchId = Get-Date -Format 'yyyyMMdd_HHmmss_ffff'
Start-Process -FilePath $stationPython -ArgumentList $stationArguments -WorkingDirectory $stationRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $stationLogs "out_$launchId.log") -RedirectStandardError (Join-Path $stationLogs "error_$launchId.log") | Out-Null
