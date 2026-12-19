[CmdletBinding()]
param(
    [ValidateSet('info', 'build', 'clean', 'compiledb', 'menuconfig', 'ports', 'backup', 'upload', 'ota', 'monitor')]
    [string]$Action = 'build',
    [string]$Port,
    [ValidateSet('esp32s3_zero_n8r8', 'esp32s3_zero')]
    [string]$BoardEnv = 'esp32s3_zero_n8r8',
    [ValidatePattern('^[A-Za-z0-9][A-Za-z0-9_-]{0,47}$')]
    [string]$BuildTag,
    [string]$Url = 'http://172.20.10.11'
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$pio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\platformio.exe'
$python = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $pio)) {
    throw 'PlatformIO Core is missing. Install the PlatformIO IDE extension and initialize Core first.'
}

& $python -X utf8 (Join-Path $projectRoot 'tools/generate_parameters.py')
if ($LASTEXITCODE -ne 0) { throw 'Parameter generation failed' }
& $python -X utf8 (Join-Path $projectRoot 'tools/generate_controls.py')
if ($LASTEXITCODE -ne 0) { throw 'Command catalog generation failed' }

# Keep authoritative sources in the repository; stage a real ASCII build directory.
$aliasParent = 'H:\Temp\Codex\dumbo-controller-bench'
$cacheRoot = 'H:\Cache\dumbo-controller-bench'
if ($BuildTag) {
    $aliasParent = Join-Path $aliasParent $BuildTag
    $cacheRoot = Join-Path $cacheRoot $BuildTag
}
$projectAlias = Join-Path $aliasParent 'source'
if (-not (Test-Path -LiteralPath 'H:\')) { throw 'AI Workshop H: is unavailable; no C: fallback.' }
New-Item -ItemType Directory -Path $aliasParent, $cacheRoot -Force | Out-Null
$aliasItem = Get-Item -LiteralPath $projectAlias -Force -ErrorAction SilentlyContinue
if ($aliasItem) {
    if ($aliasItem.LinkType) {
        throw "The build directory must not be a junction: $projectAlias"
    }
} else {
    New-Item -ItemType Directory -Path $projectAlias | Out-Null
}

$oldUtf8 = $env:PYTHONUTF8
$oldIoEncoding = $env:PYTHONIOENCODING
$oldBuildDir = $env:PLATFORMIO_BUILD_DIR
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:TEMP = $aliasParent
$env:TMP = $aliasParent
$env:PLATFORMIO_CACHE_DIR = 'H:\Cache\PlatformIO'
$env:PLATFORMIO_BUILD_DIR = Join-Path $cacheRoot 'build-ascii'

function Invoke-Pio {
    param([string[]]$PioArguments)
    & $pio @PioArguments
    if ($LASTEXITCODE -ne 0) {
        throw "PlatformIO failed with exit code $LASTEXITCODE"
    }
}

function Confirm-UsbPort {
    if ($Port -notmatch '^COM[1-9][0-9]*$') {
        throw 'Pass the current board port explicitly, for example: -Port COM12'
    }
    $portsJson = & $pio device list --json-output
    if ($LASTEXITCODE -ne 0) { throw 'Unable to enumerate serial ports.' }
    $parsedPorts = ($portsJson -join [Environment]::NewLine) | ConvertFrom-Json
    $selected = $parsedPorts | Where-Object { $_.port -ieq $Port } | Select-Object -First 1
    if (-not $selected) { throw "Serial port is not present: $Port" }
    if ($selected.hwid -notmatch 'USB') {
        throw "The selected port is not a USB serial device: $Port ($($selected.hwid))"
    }
    Write-Host "Selected $Port : $($selected.description) [$($selected.hwid)]"
}

function Backup-Flash {
    $esptool = Join-Path $env:USERPROFILE '.platformio\packages\tool-esptoolpy\esptool.py'
    if (-not (Test-Path -LiteralPath $esptool)) {
        throw 'esptool is missing. Run the build action first.'
    }
    $backupDir = Join-Path $cacheRoot 'flash-backups'
    New-Item -ItemType Directory -Path $backupDir -Force | Out-Null
    $stamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
    $backup = Join-Path $backupDir ("esp32s3_${Port}_${stamp}_full.bin")
    $expectedFlashBytes = if ($BoardEnv -eq 'esp32s3_zero_n8r8') { 8388608 } else { 4194304 }
    & $python -X utf8 (Join-Path $PSScriptRoot 'backup_flash.py') --port $Port --output $backup --expected-bytes $expectedFlashBytes
    if ($LASTEXITCODE -ne 0) { throw 'Flash backup failed. Upload has been stopped.' }
    $hash = (Get-FileHash -LiteralPath $backup -Algorithm SHA256).Hash.ToLowerInvariant()
    [System.IO.File]::WriteAllText("$backup.sha256", "$hash  $([IO.Path]::GetFileName($backup))`n")
    Write-Host "Flash backup: $backup"
    Write-Host "SHA256: $hash"
    if ((Get-Item -LiteralPath $backup).Length -ne $expectedFlashBytes) {
        throw "Flash capacity does not match profile $BoardEnv. Backup kept; upload stopped."
    }
}

try {
    & $python -X utf8 (Join-Path $PSScriptRoot 'prepare_build.py') $projectAlias
    if ($LASTEXITCODE -ne 0) { throw 'Unable to synchronize build sources.' }
    Push-Location -LiteralPath $projectAlias
    try {
        switch ($Action) {
            'info' {
                Invoke-Pio -PioArguments @('--version')
                Write-Host "Source: $projectRoot"
                Write-Host "Build entry: $projectAlias"
                Write-Host "Build output: $env:PLATFORMIO_BUILD_DIR"
                Invoke-Pio -PioArguments @('pkg', 'list', '--project-dir', $projectAlias, '-e', $BoardEnv)
            }
            'ports' { Invoke-Pio -PioArguments @('device', 'list') }
            'build' { Invoke-Pio -PioArguments @('run', '--project-dir', $projectAlias, '-e', $BoardEnv) }
            'clean' { Invoke-Pio -PioArguments @('run', '--project-dir', $projectAlias, '-e', $BoardEnv, '-t', 'clean') }
            'compiledb' {
                Invoke-Pio -PioArguments @('run', '--project-dir', $projectAlias, '-e', $BoardEnv, '-t', 'compiledb')
                $database = Join-Path $projectAlias 'compile_commands.json'
                $target = Join-Path $projectRoot 'compile_commands.json'
                & $python -X utf8 (Join-Path $PSScriptRoot 'map_compiledb.py') $database $target $projectAlias $projectRoot
                if ($LASTEXITCODE -ne 0) { throw 'Unable to prepare editor compile commands.' }
            }
            'menuconfig' {
                Invoke-Pio -PioArguments @('run', '--project-dir', $projectAlias, '-e', $BoardEnv, '-t', 'menuconfig')
                Copy-Item -LiteralPath (Join-Path $projectAlias "sdkconfig.$BoardEnv") -Destination (Join-Path $projectRoot "sdkconfig.$BoardEnv") -Force
                $defaultsFile = if ($BoardEnv -eq 'esp32s3_zero_n8r8') { 'sdkconfig.n8r8.defaults' } else { 'sdkconfig.defaults' }
                Write-Host "Copy lasting configuration changes to $defaultsFile."
            }
            'backup' {
                Confirm-UsbPort
                Backup-Flash
            }
            'upload' {
                Confirm-UsbPort
                Invoke-Pio -PioArguments @('run', '--project-dir', $projectAlias, '-e', $BoardEnv, '-t', 'upload', '--upload-port', $Port)
            }
            'ota' {
                Invoke-Pio -PioArguments @('run', '--project-dir', $projectAlias, '-e', $BoardEnv)
                $image = Join-Path $env:PLATFORMIO_BUILD_DIR "$BoardEnv\firmware.bin"
                & $python -X utf8 (Join-Path $PSScriptRoot 'ota_upload.py') --url $Url --image $image --output (Join-Path $cacheRoot 'ota-last-result.json')
                if ($LASTEXITCODE -ne 0) { throw 'Wireless update or boot verification failed.' }
            }
            'monitor' {
                Confirm-UsbPort
                Invoke-Pio -PioArguments @('device', 'monitor', '--project-dir', $projectAlias, '-e', $BoardEnv, '--port', $Port)
            }
        }
    } finally {
        Pop-Location
    }
} finally {
    $env:PYTHONUTF8 = $oldUtf8
    $env:PYTHONIOENCODING = $oldIoEncoding
    $env:PLATFORMIO_BUILD_DIR = $oldBuildDir
}
