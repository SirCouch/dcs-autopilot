# Select one of the nine observed rows in this mission's native role chooser.
# A second reset captures the selected unit for the existing guarded restore hook.
param(
    [Parameter(Mandatory = $true)][int]$DcsProcessId,
    [Parameter(Mandatory = $true)][ValidateRange(1, 9)][int]$Slot,
    [string]$Mission = '93rd-F16-LT-PG-v1-20260807-230011.miz'
)
$ErrorActionPreference = 'Stop'
$expectedMission = $Mission
uv run python -c "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind(('127.0.0.1',34390)); s.close()"
if ($LASTEXITCODE -ne 0) { throw 'A controller owns the telemetry port.' }
$before = uv run python -c "from dcs_ai_pilot.practice import PracticeClient; import json; print(json.dumps(PracticeClient().request()))"
if ($LASTEXITCODE -ne 0) { throw 'Practice status unavailable.' }
$state = $before | ConvertFrom-Json
if (-not $state.offline -or -not $state.paused -or $state.loading -or $state.aircraft_present -or $state.reset_state -notin @('idle', 'ready') -or [IO.Path]::GetFileName($state.mission) -ne $expectedMission) {
    throw 'Expected the paused, empty role chooser after resetting this exact practice mission.'
}
$game = Get-Process -Id $DcsProcessId
if ($game.ProcessName -ne 'DCS' -or $game.MainWindowHandle -eq 0) { throw 'Expected visible DCS.' }
if (-not ('DcsSlotSelection' -as [type])) {
Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class DcsSlotSelection {
    [StructLayout(LayoutKind.Sequential)] public struct Rect { public int Left, Top, Right, Bottom; }
    [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr window, out Rect rect);
    [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] public static extern bool SetCursorPos(int x, int y);
    [DllImport("user32.dll")] public static extern void mouse_event(uint flags, uint dx, uint dy, uint data, UIntPtr extra);
}
'@
}
& "$PSScriptRoot\focus_dcs_practice.ps1" -DcsProcessId $DcsProcessId
$bounds = New-Object DcsSlotSelection+Rect
if (-not [DcsSlotSelection]::GetWindowRect($game.MainWindowHandle, [ref]$bounds)) { throw 'No DCS bounds.' }
$width = $bounds.Right - $bounds.Left
$height = $bounds.Bottom - $bounds.Top
if ($width -ne 3440 -or $height -ne 1440) {
    throw 'Window shape changed; inspect the role chooser before selecting another slot.'
}
# Coordinates come from the inspected 2026-09-07 role-chooser screenshot.
# DCS may spawn immediately after OK; confirm pause before resetting again.
foreach ($point in @(@(1850, (530 + 21 * ($Slot - 1))), @(2130, 980))) {
    if ([DcsSlotSelection]::GetForegroundWindow() -ne $game.MainWindowHandle) { throw 'DCS lost focus.' }
    [void][DcsSlotSelection]::SetCursorPos([int]($bounds.Left + $point[0]), [int]($bounds.Top + $point[1]))
    # Let DCS consume the mouse position before the button transition. Without
    # this dwell, the OK click can be processed at the preceding row position.
    Start-Sleep -Milliseconds 250
    if ([DcsSlotSelection]::GetForegroundWindow() -ne $game.MainWindowHandle) { throw 'DCS lost focus.' }
    [DcsSlotSelection]::mouse_event(2, 0, 0, 0, [UIntPtr]::Zero)
    Start-Sleep -Milliseconds 80
    [DcsSlotSelection]::mouse_event(4, 0, 0, 0, [UIntPtr]::Zero)
    Start-Sleep -Milliseconds 250
}
$after = uv run python -c "from dcs_ai_pilot.practice import PracticeClient; import json; c=PracticeClient(timeout_s=5); print(json.dumps(c.request('pause')))"
if ($LASTEXITCODE -ne 0) { throw 'Could not confirm pause after row selection.' }
$state = $after | ConvertFrom-Json
if (-not $state.offline -or -not $state.paused -or $state.player_unit -ne [string]$Slot) {
    throw ('DCS selected unit ' + $state.player_unit + '; expected ' + $Slot + '. Inspect the chooser.')
}
uv run dcs-ai-pilot practice reset
if ($LASTEXITCODE -ne 0) { throw 'Could not capture the selected slot in a fresh reset.' }
& "$PSScriptRoot\restore_f16_practice_cockpit.ps1" -DcsProcessId $DcsProcessId
