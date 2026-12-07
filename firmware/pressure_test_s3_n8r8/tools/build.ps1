[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent $PSScriptRoot
$stage = 'H:\Temp\Codex\esp32-pressure\source'
$cache = 'H:\Cache\esp32-pressure'
if (-not (Test-Path -LiteralPath 'H:\')) { throw 'H: unavailable; no C: fallback.' }
New-Item -ItemType Directory -Path $stage,$cache -Force | Out-Null
# Rebuild the authoritative H: sources in an ASCII path for ESP-IDF/CMake.
foreach ($name in @('platformio.ini','CMakeLists.txt','partitions.csv','sdkconfig.defaults')) {
    Copy-Item -LiteralPath (Join-Path $source $name) -Destination $stage -Force
}
New-Item -ItemType Directory -Path (Join-Path $stage 'main') -Force | Out-Null
Copy-Item -Path (Join-Path $source 'main\*') -Destination (Join-Path $stage 'main') -Force
$env:TEMP = 'H:\Temp\Codex\esp32-pressure'
$env:TMP = $env:TEMP
$env:PYTHONUTF8 = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PLATFORMIO_CACHE_DIR = 'H:\Cache\PlatformIO'
$env:PLATFORMIO_BUILD_DIR = Join-Path $cache 'build'
$pio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\platformio.exe'
& $pio run --project-dir $stage -e zero_n8r8
if ($LASTEXITCODE -ne 0) { throw 'Build failed.' }
Write-Host "Build: $cache\build\zero_n8r8"
Write-Host 'No hardware has been flashed.'

