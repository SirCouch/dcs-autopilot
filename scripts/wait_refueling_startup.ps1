# Read-only startup wait. Dot-source this file; it never launches or stops DCS.
function Wait-RefuelingStartup {
    param(
        [Parameter(Mandatory=$true)][int]$ExpectedProcessId,
        [Parameter(Mandatory=$true)][long]$ExpectedStartTicks,
        [Parameter(Mandatory=$true)][string]$ExecutablePath,
        [Parameter(Mandatory=$true)][string]$Mission,
        [Parameter(Mandatory=$true)][string]$ExpectedHash,
        [Parameter(Mandatory=$true)][ValidateRange(1,900)][int]$WaitSeconds,
        [Parameter(Mandatory=$true)][string]$EvidencePath,
        [scriptblock]$ReadStatus
    )
    $ErrorActionPreference = 'Stop'
    $missionPath = [IO.Path]::GetFullPath($Mission)
    $executable = [IO.Path]::GetFullPath($ExecutablePath)
    if (Test-Path -LiteralPath $EvidencePath) { throw 'Startup evidence already exists.' }
    $null = New-Item -ItemType Directory -Path $EvidencePath
    $utf8 = New-Object Text.UTF8Encoding($false)
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $report = [ordered]@{
        mode='read_only_refueling_startup'; status='waiting'; authority=$false
        process_id=$ExpectedProcessId; process_start_ticks=$ExpectedStartTicks
        executable=$executable; mission=$missionPath; sha256=$ExpectedHash
        maximum_wait_s=$WaitSeconds; observations=0; elapsed_s=0; reason=$null
    }
    [IO.File]::WriteAllText((Join-Path $EvidencePath 'setup.json'),
        ($report | ConvertTo-Json -Depth 6), $utf8)
    $stream = New-Object IO.StreamWriter((Join-Path $EvidencePath 'observations.ndjson'), $false, $utf8)
    if (-not $ReadStatus) {
        $pythonPath = Join-Path (Split-Path -Parent $PSScriptRoot) '.venv\Scripts\python.exe'
        $ReadStatus = {
            # Use the existing uv environment; startup readiness must not sync
            # dependencies or wait indefinitely for a separate CLI process.
            if (-not (Test-Path -LiteralPath $pythonPath)) { throw 'Run uv sync before startup readiness.' }
            $readProcess = New-Object Diagnostics.Process
            $readProcess.StartInfo = New-Object Diagnostics.ProcessStartInfo
            $readProcess.StartInfo.FileName = $pythonPath
            $readProcess.StartInfo.Arguments = '-m dcs_ai_pilot practice status'
            $readProcess.StartInfo.UseShellExecute = $false
            $readProcess.StartInfo.CreateNoWindow = $true
            $readProcess.StartInfo.RedirectStandardOutput = $true
            $readProcess.StartInfo.RedirectStandardError = $true
            try {
                $null = $readProcess.Start()
                $stdout = $readProcess.StandardOutput.ReadToEndAsync()
                $stderr = $readProcess.StandardError.ReadToEndAsync()
                $budget = [int][Math]::Max(1, [Math]::Min(3000, ($WaitSeconds-$watch.Elapsed.TotalSeconds)*1000))
                if (-not $readProcess.WaitForExit($budget)) {
                    # Only this owned status reader is stopped, never DCS.
                    $readProcess.Kill()
                    if (-not $readProcess.WaitForExit(1000)) {
                        throw [IO.InvalidDataException]::new('Owned status reader did not exit after cancellation.')
                    }
                    throw 'Practice status reader reached its bounded deadline.'
                }
                if ($readProcess.ExitCode -ne 0) { throw 'Practice status is not available yet.' }
                return ($stdout.Result | ConvertFrom-Json)
            }
            finally { $readProcess.Dispose() }
        }
    }
    function Assert-StartupProcess {
        $candidate = Get-Process -Id $ExpectedProcessId -ErrorAction Stop
        if ($candidate.HasExited -or $candidate.Id -ne $ExpectedProcessId -or
            $candidate.StartTime.ToUniversalTime().Ticks -ne $ExpectedStartTicks -or
            [IO.Path]::GetFullPath($candidate.Path) -ne $executable) {
            throw 'Spawned DCS process exited or its identity changed.'
        }
    }
    function Assert-StartupFixture {
        $metadata = Get-Content -LiteralPath ([IO.Path]::ChangeExtension($missionPath, '.json')) -Raw | ConvertFrom-Json
        if ($metadata.output_sha256 -ne $ExpectedHash -or
            (Get-FileHash -LiteralPath $missionPath -Algorithm SHA256).Hash -ne $ExpectedHash) {
            throw 'Startup mission or sidecar hash changed.'
        }
    }
    function Get-StartupHookOwner {
        $owners = @(Get-NetUDPEndpoint -LocalPort 34393 -ErrorAction SilentlyContinue)
        if (@($owners | Where-Object {
            $_.OwningProcess -ne $ExpectedProcessId -or $_.LocalAddress -ne '127.0.0.1'
        }).Count -gt 0) {
            throw 'Practice port does not belong exclusively to the spawned localhost DCS process.'
        }
        return ($owners.Count -gt 0)
    }
    try {
        Assert-StartupFixture
        while ($watch.Elapsed.TotalSeconds -lt $WaitSeconds) {
            Assert-StartupProcess
            $observation = [ordered]@{
                utc=[DateTime]::UtcNow.ToString('o'); elapsed_s=$watch.Elapsed.TotalSeconds
                status='waiting_for_hook'; reason=$null; practice=$null
            }
            if (Get-StartupHookOwner) {
                $state = $null
                try { $state = & $ReadStatus }
                catch [IO.InvalidDataException] { throw }
                catch { $observation.reason = $_.Exception.Message }
                Assert-StartupProcess
                $ownerStillPresent = Get-StartupHookOwner
                if ($watch.Elapsed.TotalSeconds -ge $WaitSeconds) { $state = $null }
                if (-not $ownerStillPresent) { $state = $null }
                if ($null -ne $state) {
                    foreach ($field in @('ok','offline','paused','loading','aircraft_present','reset_available')) {
                        if ($state.$field -isnot [bool]) { throw ('Invalid startup status Boolean: ' + $field) }
                    }
                    if (-not $state.ok) { throw 'Practice status did not confirm a successful read.' }
                    # Keep one-use mutation tickets out of persisted evidence.
                    $observation.practice = $state | Select-Object offline,paused,loading,mission,
                        generation,aircraft_present,player_unit,reset_available,reset_state,error
                    if ($state.offline -ne $true) { throw 'Startup session is not offline.' }
                    if ($state.mission -and [IO.Path]::GetFullPath($state.mission) -ne $missionPath) {
                        throw 'Startup loaded a different mission.'
                    }
                    if ($state.reset_state -eq 'failed') { throw 'Practice lifecycle reported a failed reset.' }
                    $observation.status = 'waiting_for_occupied_paused_fixture'
                    if ($state.mission -and $state.loading -eq $false -and $state.paused -eq $true -and
                        $state.aircraft_present -eq $true -and $state.player_unit -and $state.reset_available -eq $true -and
                        $state.reset_state -in @('idle','ready')) {
                        Assert-StartupFixture
                        Assert-StartupProcess
                        if ((Get-StartupHookOwner) -and $watch.Elapsed.TotalSeconds -lt $WaitSeconds) {
                            $observation.status = 'ready'
                        }
                    }
                }
            }
            $stream.WriteLine(($observation | ConvertTo-Json -Compress -Depth 6))
            $stream.Flush()
            $report.observations += 1
            if ($observation.status -eq 'ready') { $report.status = 'ready'; break }
            $remaining = $WaitSeconds-$watch.Elapsed.TotalSeconds
            if ($remaining -gt 0) { Start-Sleep -Milliseconds ([int][Math]::Min(500, $remaining*1000)) }
        }
        if ($report.status -ne 'ready') {
            $report.status = 'timeout'
            $report.reason = 'Spawned DCS did not reach the verified paused cockpit before the startup deadline.'
        }
    }
    catch {
        $report.status = 'failed'
        $report.reason = $_.Exception.Message
    }
    finally {
        $stream.Dispose()
        $watch.Stop()
        $report.elapsed_s = $watch.Elapsed.TotalSeconds
        [IO.File]::WriteAllText((Join-Path $EvidencePath 'report.json'),
            ($report | ConvertTo-Json -Depth 6), $utf8)
    }
    return [pscustomobject]$report
}
