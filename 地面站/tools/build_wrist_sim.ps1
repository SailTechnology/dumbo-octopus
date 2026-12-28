param([string]$Zig='H:\Runtimes\B80-dfm\ziglang\zig.exe')
$ErrorActionPreference='Stop'
$env:ZIG_GLOBAL_CACHE_DIR='H:\Cache\r66-wrist-zig'
$env:TEMP='H:\Temp\Codex\r66-wrist-depth-20261226'
$env:TMP=$env:TEMP
$env:ZIG_LOCAL_CACHE_DIR=Join-Path $env:TEMP 'zig'
New-Item -ItemType Directory -Force -Path $env:TEMP | Out-Null
$station=Split-Path $PSScriptRoot
Push-Location (Join-Path (Split-Path $station) 'firmware\controller')
try {
    & $Zig cc -target wasm32-wasi -mexec-model=reactor -std=c11 -O3 -DNDEBUG -Iinclude tools/sim_r66_wrist_depth.c `
        '-Wl,--export=wrist_simulate' '-Wl,--export=wrist_trace' '-Wl,--strip-all' -o (Join-Path $station 'web\r66-wrist.wasm')
    if ($LASTEXITCODE) { throw 'Wrist preview build failed' }
} finally { Pop-Location }
