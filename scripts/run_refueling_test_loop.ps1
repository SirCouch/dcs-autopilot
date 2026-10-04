# One command: automatic training, held-out evaluation, recorded DCS replay,
# then three real DCS shadow resets/captures. Never arms flight control.
param(
    [string]$Output = '',
    [int]$Seed = 20261002,
    [int]$TrainCases = 16,
    [int]$HoldoutCases = 32,
    [int]$Rounds = 2,
    [int]$ShadowAttempts = 3,
    [double]$ShadowDuration = 5,
    [switch]$PrepareCockpit,
    [switch]$CallReady,
    [switch]$OfflineOnly,
    # Current accepted fixture (V7 derives from the hash-verified V6). Keep the
    # path short: the generation-prefixed mission ID is limited to 160 chars.
    [string]$Mission = 'logs\refueling_fixture_v7_from_v6_20261003\DCS-AI-Refueling-Shadow-20261003-v7.miz',
    [string]$DcsLog = (Join-Path $env:USERPROFILE 'Saved Games\DCS.openbeta\Logs\dcs.log'),
    # Most recent live controlled capture (V6 60-second station-holding pass).
    [string]$Replay = 'logs\refueling_v6_post_poll_live_20261003\attempt-001.ndjson',
    # Plant identified from live traces (refuel identify); '' to skip.
    [string]$Identified = 'logs\refueling_plant_id_20261003\identification.json',
    [string]$Tanker = '- Arco Tanker'
)
$ErrorActionPreference = 'Stop'
if ($CallReady -and -not $PrepareCockpit) { throw '-CallReady requires -PrepareCockpit.' }
if ($CallReady -and -not $PSBoundParameters.ContainsKey('ShadowDuration')) { $ShadowDuration = 30 }
if (-not $Output) { $Output = 'logs\refueling_pipeline_' + (Get-Date -Format 'yyyyMMdd_HHmmss') }
if (Test-Path -LiteralPath $Output) { throw 'Use a new output directory; attempt evidence is never overwritten.' }
foreach ($required in @($Replay, $Identified)) {
    if ($required -and -not (Test-Path -LiteralPath $required)) { throw "Missing input: $required" }
}
$null = New-Item -ItemType Directory -Path $Output
# Keep station control active throughout the native radio exchange in the
# independent simulator, including cancellation and uncertain-dispatch faults.
$radioValidation = Join-Path $Output 'radio-station-tests.txt'
$radioResult = 1
$priorErrorPreference = $ErrorActionPreference
try {
    # Windows PowerShell treats unittest's normal stderr progress as errors.
    # Capture it and decide from the process exit code, not the output stream.
    $ErrorActionPreference = 'Continue'
    $env:PYTHONPATH = 'src'
    & uv run python -m unittest discover -s tests -p 'test_refueling*.py' -v *> $radioValidation
    $radioResult = $LASTEXITCODE
}
finally { $ErrorActionPreference = $priorErrorPreference }
if ($radioResult -ne 0) { throw "Radio/station integration failed; see $radioValidation. DCS was not started." }
$offlineArgs = @('run', 'python', '-u', '-m', 'dcs_ai_pilot', 'refuel', 'test-loop', '--output', (Join-Path $Output 'offline'), '--seed', $Seed, '--train-cases', $TrainCases, '--holdout-cases', $HoldoutCases, '--rounds', $Rounds)
if ($Replay) { $offlineArgs += @('--replay', $Replay, ('--tanker=' + $Tanker)) }
if ($Identified) { $offlineArgs += @('--identified', $Identified) }
& uv @offlineArgs
if ($LASTEXITCODE -ne 0) { throw 'Offline qualification failed; see report.json. DCS trials were not started.' }
if (-not $OfflineOnly) {
    if (-not (Test-Path -LiteralPath $Mission)) { throw "Missing mission fixture: $Mission" }
    if (-not (Get-Process -Name DCS -ErrorAction SilentlyContinue)) {
        & "$PSScriptRoot\start_refueling_practice.ps1" -Mission $Mission -WaitReadySeconds 900 -StartupEvidence (Join-Path $Output 'dcs-startup')
    }
    $shadowArgs = @('run', 'python', '-u', '-m', 'dcs_ai_pilot', 'refuel', 'shadow-loop', '--output', (Join-Path $Output 'dcs-shadow'), '--log', $DcsLog, '--mission', $Mission, ('--tanker=' + $Tanker), '--attempts', $ShadowAttempts, '--duration', $ShadowDuration, '--wait-ready', 120)
    if ($PrepareCockpit) { $shadowArgs += '--prepare-cockpit' }
    if ($CallReady) { $shadowArgs += '--call-ready' }
    & uv @shadowArgs
    if ($LASTEXITCODE -ne 0) { throw 'DCS shadow qualification blocked; see dcs-shadow/report.json.' }
}
Write-Output ('Test loop completed. Reports: ' + (Resolve-Path -LiteralPath $Output).Path)
