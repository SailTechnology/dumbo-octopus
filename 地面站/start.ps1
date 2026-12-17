[CmdletBinding()]
param([int]$Port = 8870, [switch]$NoBrowser, [switch]$Console, [switch]$Restart,
    [ValidateSet('installation','parameters','overview','motion','mapping','servos','optical','navigation','logs','monitor','diagnostics','calibrate','beacons','fusion','layout','sensors','mission','simulation','records','settings','engineering')][string]$Page='overview')
$ErrorActionPreference = 'Stop'
$stationRoot = $PSScriptRoot
if (-not (Test-Path -LiteralPath 'H:\')) { throw 'AI Workshop H: is unavailable.' }
$env:TEMP='H:\Temp\Codex\小飞象章鱼仿生\refactor_20261130'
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
if ($Console) {
    & $stationPython -X utf8 (Join-Path $stationRoot 'app.py') --port $Port --page $Page @($(if ($NoBrowser) { '--no-browser' })) @($(if ($Restart) { '--restart' }))
    exit $LASTEXITCODE
}
$stationLogs = 'H:\Projects\小飞象章鱼仿生\设备配置\地面站\service'
New-Item -ItemType Directory -Path $stationLogs -Force | Out-Null
$launchId = Get-Date -Format 'yyyyMMdd_HHmmss_ffff'
Start-Process -FilePath $stationPython -ArgumentList $stationArguments -WorkingDirectory $stationRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $stationLogs "out_$launchId.log") -RedirectStandardError (Join-Path $stationLogs "error_$launchId.log") | Out-Null
