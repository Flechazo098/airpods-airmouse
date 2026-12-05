param(
    [ValidateSet('Status', 'Install', 'Update', 'Uninstall')]
    [string]$Action = 'Status',
    [string]$AdapterInstance,
    [switch]$RecoverLatched
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$setup = Join-Path $root 'build/windows-bluetooth/Setup-PodMotionRadio.ps1'
if (!(Test-Path -LiteralPath $setup -PathType Leaf)) {
    throw 'The PodMotion backend package is missing from build/windows-bluetooth.'
}
$windowsPowerShell = Join-Path $env:SystemRoot 'System32/WindowsPowerShell/v1.0/powershell.exe'
if ($RecoverLatched -and $Action -ne 'Install') { throw '-RecoverLatched requires -Action Install.' }

if ($Action -eq 'Install') {
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    try {
        $principal = [Security.Principal.WindowsPrincipal]::new($identity)
        if (!$principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
            throw 'Run PowerShell as administrator for Bluetooth backend setup.'
        }
    } finally { $identity.Dispose() }
    if (!(Confirm-SecureBootUEFI)) { throw 'Enable Secure Boot before installing the Bluetooth backend.' }
    & $windowsPowerShell -NoProfile -File $setup -Action InstallUsbip
    if ($LASTEXITCODE -eq 3010) {
        Write-Host 'Restart Windows, then run this Install command again to finish setup.'
        return
    }
    if ($LASTEXITCODE -ne 0) { throw "USB/IP setup failed with exit code $LASTEXITCODE." }
}

$setupArguments = @('-NoProfile', '-File', $setup, '-Action', $Action)
if ($Action -eq 'Install' -and $AdapterInstance) { $setupArguments += @('-AdapterInstance', $AdapterInstance) }
if ($RecoverLatched) { $setupArguments += '-RecoverLatched' }
& $windowsPowerShell @setupArguments
if ($LASTEXITCODE -ne 0) { throw "PodMotion setup failed with exit code $LASTEXITCODE." }
