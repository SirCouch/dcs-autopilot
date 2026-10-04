# One supervised attempt, with local startup and automatic cockpit restoration.
# Run from the repository root after stopping any other flight-session owner.
param(
    [Parameter(Mandatory = $true)][int]$DcsProcessId,
    [Parameter(Mandatory = $true)][string]$Confirmation,
    [string]$Airbase = '',
    [string]$Runway = '',
    [ValidateSet('auto', 'left', 'right')][string]$TrafficSide = 'auto',
    [switch]$BreakOnly,
    [switch]$Qualify
)
$ErrorActionPreference = 'Stop'
if ($Confirmation -cne 'ARM DCS AI PILOT') { throw 'Exact arming phrase required.' }
$game = Get-Process -Id $DcsProcessId
if ($game.ProcessName -ne 'DCS' -or $game.MainWindowHandle -eq 0) { throw 'Expected a visible DCS window.' }
# Refuse a competing controller before changing simulator state. FlightSession
# also binds exclusively before it resumes, closing the race with another owner.
uv run python -c "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind(('127.0.0.1',34390)); s.close()"
if ($LASTEXITCODE -ne 0) { throw 'Stop the other DCS flight-session owner before this runner.' }
$before = uv run python -c "from dcs_ai_pilot.practice import PracticeClient; import json; print(json.dumps(PracticeClient().request()))"
if ($LASTEXITCODE -ne 0) { throw 'Practice status unavailable.' }
$state = $before | ConvertFrom-Json
if (-not $state.offline -or -not $state.paused) { throw 'Expected a paused offline mission.' }
if ($state.reset_state -eq 'ready') {
    & "$PSScriptRoot\restore_f16_practice_cockpit.ps1" -DcsProcessId $DcsProcessId
}
& "$PSScriptRoot\focus_dcs_practice.ps1" -DcsProcessId $DcsProcessId
$attemptLog = 'logs\f16_attempt_' + (Get-Date -Format 'yyyyMMdd_HHmmss') + '.log'
if ($Qualify) {
    if ($BreakOnly) { throw 'A break-only probe cannot qualify a complete landing.' }
    uv run python scripts/assess_landing_attempt.py snapshot $attemptLog
    if ($LASTEXITCODE -ne 0) { throw 'Could not capture the qualification preflight.' }
}
$landingArgs = @('run', 'python', 'scripts/live_al_dhafra_landing.py', '--arm', '--confirmation', $Confirmation,
    '--traffic-side', $TrafficSide, '--resume-before', '--reset-after', '--trace')
if ($Airbase) { $landingArgs += @('--airbase', $Airbase) }
if ($Runway) { $landingArgs += @('--runway', $Runway) }
if ($BreakOnly) { $landingArgs += '--break-only' }
& uv @landingArgs > $attemptLog
$attemptExitCode = $LASTEXITCODE
$after = uv run python -c "from dcs_ai_pilot.practice import PracticeClient; import json; print(json.dumps(PracticeClient().request()))"
if ($LASTEXITCODE -ne 0) { throw 'Could not verify the mission after the attempt.' }
$state = $after | ConvertFrom-Json
if ($state.offline -and $state.paused -and $state.reset_state -eq 'ready') {
    & "$PSScriptRoot\restore_f16_practice_cockpit.ps1" -DcsProcessId $DcsProcessId
}
Write-Output ('Attempt log: ' + $attemptLog)
if ($Qualify) {
    uv run python scripts/assess_landing_attempt.py assess $attemptLog --strict
    if ($LASTEXITCODE -ne 0) { $attemptExitCode = 2 }
}
exit $attemptExitCode
