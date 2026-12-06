param([string]$Compiler = 'g++')

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$output = Join-Path $root 'target/release/AirPodsBluetooth.dll'
New-Item -ItemType Directory -Path (Split-Path -Parent $output) -Force | Out-Null

& $Compiler -std=c++20 -O2 -Wall -Wextra -Wpedantic -Werror -static -shared -s `
    (Join-Path $PSScriptRoot 'AirPodsBluetooth.cpp') `
    (Join-Path $PSScriptRoot 'podmotion/tracker.cpp') `
    -lbthprops -lws2_32 -ladvapi32 -o $output
if ($LASTEXITCODE -ne 0) { throw 'Could not build AirPodsBluetooth.dll with MinGW-w64.' }
Get-Item -LiteralPath $output
