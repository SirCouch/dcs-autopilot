# Launch the verified offline fixture through DCS's --mission command-line mode.
# Does not select multiplayer, inject inputs, or arm the AI pilot.
param(
    [string]$Mission = (Join-Path $env:USERPROFILE 'Saved Games\DCS.openbeta\Missions\DCS-AI-Refueling-Shadow-20261001-v4.miz'),
    [string]$DcsRoot = $(if ($env:DCS_ROOT) { $env:DCS_ROOT } else { 'C:\Program Files\Eagle Dynamics\DCS World OpenBeta' }),
    [ValidatePattern('^DCS[.A-Za-z0-9_-]{0,60}$')]
    [string]$Variant = 'DCS.openbeta',
    [int]$RestartProcessId = 0,
    [string]$CurrentMission = '',
    [ValidateRange(0,900)][int]$WaitReadySeconds = 0,
    [string]$StartupEvidence = ''
)
$ErrorActionPreference = 'Stop'
if ($RestartProcessId -eq 0 -and (Get-Process -Name DCS -ErrorAction SilentlyContinue)) {
    throw 'DCS is already running; use the existing offline practice session.'
}
$missionFile = (Resolve-Path -LiteralPath $Mission).Path
$sidecar = [IO.Path]::ChangeExtension($missionFile, '.json')
$metadata = Get-Content -LiteralPath $sidecar -Raw | ConvertFrom-Json
if ((Get-FileHash -LiteralPath $missionFile -Algorithm SHA256).Hash -ne $metadata.output_sha256) {
    throw 'Refueling fixture hash differs from its recorded setup.'
}
if ($WaitReadySeconds -gt 0) {
    if (-not $StartupEvidence) {
        $StartupEvidence = 'logs\refueling_startup_' + (Get-Date -Format 'yyyyMMdd_HHmmssfff')
    }
    if (Test-Path -LiteralPath $StartupEvidence) { throw 'Startup evidence already exists.' }
    . "$PSScriptRoot\wait_refueling_startup.ps1"
}
if ($RestartProcessId -ne 0) {
    $expectedCurrent = $missionFile
    if ($CurrentMission) {
        $expectedCurrent = (Resolve-Path -LiteralPath $CurrentMission).Path
        $currentMetadata = Get-Content -LiteralPath ([IO.Path]::ChangeExtension($expectedCurrent, '.json')) -Raw | ConvertFrom-Json
        if ((Get-FileHash -LiteralPath $expectedCurrent -Algorithm SHA256).Hash -ne $currentMetadata.output_sha256) {
            throw 'Current fixture hash differs from its recorded setup.'
        }
    }
    $previous = Get-Process -Id $RestartProcessId -ErrorAction Stop
    if ($previous.ProcessName -ne 'DCS' -or $previous.Path -ne (Join-Path $DcsRoot 'bin-mt\DCS.exe')) {
        throw 'Refusing to stop a different process.'
    }
    $stateText = & uv run python -m dcs_ai_pilot practice status
    if ($LASTEXITCODE -ne 0) { throw 'Practice status unavailable; refusing restart.' }
    $state = $stateText | ConvertFrom-Json
    if (-not $state.offline -or -not $state.paused -or $state.mission -ne $expectedCurrent) {
        throw 'Restart requires the verified paused offline fixture.'
    }
    if (Get-NetUDPEndpoint -LocalPort 34390 -ErrorAction SilentlyContinue) {
        throw 'A flight-session owner is still running; refusing restart.'
    }
    Stop-Process -Id $RestartProcessId -ErrorAction Stop
    $deadline = [DateTime]::UtcNow.AddSeconds(20)
    while (Get-Process -Id $RestartProcessId -ErrorAction SilentlyContinue) {
        if ([DateTime]::UtcNow -gt $deadline) { throw 'Previous DCS process has not exited.' }
        Start-Sleep -Milliseconds 200
    }
}
$game = Start-Process -FilePath (Join-Path $DcsRoot 'bin-mt\DCS.exe') -WorkingDirectory $DcsRoot -ArgumentList @('-w', $Variant, '--force_disable_VR', '--mission', ('"' + $missionFile + '"')) -WindowStyle Hidden -PassThru
$startup = $null
if ($WaitReadySeconds -gt 0) {
    $startup = Wait-RefuelingStartup -ExpectedProcessId $game.Id -ExpectedStartTicks ($game.StartTime.ToUniversalTime().Ticks) -ExecutablePath (Join-Path $DcsRoot 'bin-mt\DCS.exe') -Mission $missionFile -ExpectedHash $metadata.output_sha256 -WaitSeconds $WaitReadySeconds -EvidencePath $StartupEvidence
}
[pscustomobject]@{process_id=$game.Id; variant=$Variant; mission=$missionFile; sha256=$metadata.output_sha256; axes_armed=$false; startup=$startup} | ConvertTo-Json -Depth 6
if ($startup -and $startup.status -ne 'ready') {
    throw ('DCS startup readiness failed; see ' + (Join-Path $StartupEvidence 'report.json'))
}
