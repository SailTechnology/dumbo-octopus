[CmdletBinding()]
param(
    [ValidateSet('build', 'clean', 'ports', 'upload', 'ota', 'monitor')]
    [string]$Action = 'build',
    [ValidateSet('esp32s3_zero', 'esp32s3_zero_n8r8')]
    [string]$BoardEnv = 'esp32s3_zero',
    [string]$Port,
    [string]$Url,
    [string]$DeviceId
)
$ErrorActionPreference = 'Stop'
$pio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\platformio.exe'
$python = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
$stage = Join-Path $env:USERPROFILE 'esp-projects\dumbo-beacon-build'
$cache = Join-Path $env:USERPROFILE '.cache\dumbo-beacon'
if (-not (Test-Path -LiteralPath $pio)) { throw 'PlatformIO Core is required.' }
$oldEncoding = $env:PYTHONIOENCODING
$oldUtf8 = $env:PYTHONUTF8
$oldBuildDir = $env:PLATFORMIO_BUILD_DIR
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'
$env:PLATFORMIO_BUILD_DIR = Join-Path $cache 'build-ascii'
try {
    & $python (Join-Path $PSScriptRoot 'prepare_build.py') $stage
    if ($LASTEXITCODE -ne 0) { throw 'Beacon source synchronization failed.' }
    if ($Action -in @('upload', 'monitor')) {
        if ($Port -notmatch '^COM[1-9][0-9]*$') { throw 'Pass the current beacon USB port explicitly with -Port.' }
        $portData = & $pio device list --json-output
        if ($LASTEXITCODE -ne 0) { throw 'Serial enumeration failed.' }
        $selected = (($portData -join [Environment]::NewLine) | ConvertFrom-Json) | Where-Object { $_.port -ieq $Port } | Select-Object -First 1
        if (-not $selected -or $selected.hwid -notmatch 'USB') { throw 'Selected USB serial port is not present.' }
        Write-Host "$Port : $($selected.description) [$($selected.hwid)]"
    }
    if ($Action -eq 'upload') {
        if ($DeviceId -notmatch '^[0-9a-fA-F]{12}$') { throw 'First USB installation requires the explicitly identified beacon MAC with -DeviceId. Do not select the robot controller.' }
        $capacity = if ($BoardEnv -eq 'esp32s3_zero') { '4MB' } else { '8MB' }
        & $python (Join-Path $PSScriptRoot 'check_usb.py') --port $Port --device-id $DeviceId --flash-size $capacity
        if ($LASTEXITCODE -ne 0) { throw 'USB beacon identity / flash capacity mismatch.' }
    }
    switch ($Action) {
        'ports' { & $pio device list }
        'monitor' { & $pio device monitor --project-dir $stage -e $BoardEnv --port $Port }
        'clean' { & $pio run --project-dir $stage -e $BoardEnv -t clean }
        'upload' { & $pio run --project-dir $stage -e $BoardEnv -t upload --upload-port $Port }
        'build' { & $pio run --project-dir $stage -e $BoardEnv }
        'ota' {
            if (-not $Url -or $DeviceId -notmatch '^[0-9a-fA-F]{12}$') { throw 'OTA requires the beacon -Url and previously confirmed -DeviceId.' }
            & $pio run --project-dir $stage -e $BoardEnv
            if ($LASTEXITCODE -ne 0) { throw 'Beacon build failed.' }
            $image = Join-Path $env:PLATFORMIO_BUILD_DIR "$BoardEnv\firmware.bin"
            & $python (Join-Path $PSScriptRoot 'ota_upload.py') --url $Url --device-id $DeviceId --image $image --output (Join-Path $cache 'ota-last-result.json')
        }
    }
    if ($LASTEXITCODE -ne 0) { throw "Beacon $Action failed, exit code $LASTEXITCODE" }
} finally {
    $env:PYTHONUTF8 = $oldUtf8
    $env:PYTHONIOENCODING = $oldEncoding
    $env:PLATFORMIO_BUILD_DIR = $oldBuildDir
}
