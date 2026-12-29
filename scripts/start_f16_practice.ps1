# Open the practice profile; select its verified mission through DCS's native menu.
param(
    [string]$Mission = (Join-Path $env:USERPROFILE 'Saved Games\DCS.openbeta\Missions\93rd-F16-LT-PG-v1-20260807-230011.miz'),
    [string]$DcsRoot = $(if ($env:DCS_ROOT) { $env:DCS_ROOT } else { 'C:\Program Files\Eagle Dynamics\DCS World OpenBeta' }),
    [ValidatePattern('^DCS[.A-Za-z0-9_-]{0,60}$')]
    [string]$Variant = 'DCS.openbeta'
)
$ErrorActionPreference = 'Stop'
if (Get-Process -Name DCS -ErrorAction SilentlyContinue) {
    throw 'DCS is already running; inspect that session before launching another.'
}
$missionPath = $Mission
$expectedHash = 'D907915904ED7B9903FD974190A12DAAF255877DB3DE5459C806AA905F6B53CE'
if ((Get-FileHash -LiteralPath $missionPath -Algorithm SHA256).Hash -ne $expectedHash) {
    throw 'The practice mission changed; inspect its playable slots before continuing.'
}
$pilotRoot = Split-Path -Parent $PSScriptRoot
if (-not (Get-NetUDPEndpoint -LocalPort 34392 -ErrorAction SilentlyContinue)) {
    $overlay = Start-Process -FilePath (Join-Path $pilotRoot '.venv\Scripts\pythonw.exe') -ArgumentList @('-m', 'dcs_ai_pilot.overlay', '--host', '127.0.0.1', '--port', '34392') -WorkingDirectory $pilotRoot -WindowStyle Hidden -PassThru
    Write-Output ('Overlay launcher PID: ' + $overlay.Id)
}
# Cold --mission launch did not initialize the single-player server/slot state.
# The native Missions menu does; subsequent resets use the existing practice hook.
$game = Start-Process -FilePath (Join-Path $DcsRoot 'bin-mt\DCS.exe') -WorkingDirectory $DcsRoot -ArgumentList @('-w', $Variant, '--force_disable_VR') -WindowStyle Hidden -PassThru
Write-Output ('Practice DCS PID: ' + $game.Id)
