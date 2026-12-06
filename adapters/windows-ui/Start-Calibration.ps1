param(
    [string]$Address = '192.168.1.8',
    [string]$KeyFile,
    [switch]$Direct,
    [ValidatePattern('^(?:[0-9A-Fa-f]{12}|[0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5}|[0-9A-Fa-f]{2}(?:-[0-9A-Fa-f]{2}){5})$')]
    [string]$BluetoothAddress,
    [switch]$StemClicks,
    [string]$ScreenCm
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
if (!$KeyFile) { $KeyFile = Join-Path $root 'build/ios/v0.2.0/lan-test-key.txt' }
$KeyFile = [IO.Path]::GetFullPath($KeyFile)
$ui = Join-Path $PSScriptRoot 'bin/Release/net10.0-windows/AirPodsCalibration.exe'
if (!(Test-Path -LiteralPath $ui)) {
    throw 'Build adapters/windows-ui/AirPodsCalibration.csproj in Release first.'
}

$start = [Diagnostics.ProcessStartInfo]::new($ui)
$start.UseShellExecute = $false
if ($ScreenCm) { $start.Environment['AIRMOUSE_SCREEN_CM'] = $ScreenCm }
if ($Direct) {
    foreach ($argument in $root, '--direct') { $start.ArgumentList.Add($argument) }
    if ($BluetoothAddress) { $start.ArgumentList.Add($BluetoothAddress) }
    if ($StemClicks) { $start.ArgumentList.Add('--stem-clicks') }
} else {
    if ($BluetoothAddress) { throw '-BluetoothAddress requires -Direct.' }
    if ($StemClicks) { throw '-StemClicks requires -Direct.' }
    foreach ($argument in $root, $Address, $KeyFile) { $start.ArgumentList.Add($argument) }
}
[Diagnostics.Process]::Start($start) | Out-Null
