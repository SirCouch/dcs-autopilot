param([Parameter(Mandatory = $true)][int]$DcsProcessId)
$ErrorActionPreference = 'Stop'
$game = Get-Process -Id $DcsProcessId
if ($game.ProcessName -ne 'DCS' -or $game.MainWindowHandle -eq 0) {
    throw 'The requested process is not a visible DCS window.'
}
$before = uv run python -c "from dcs_ai_pilot.practice import PracticeClient; import json; print(json.dumps(PracticeClient().request()))"
if ($LASTEXITCODE -ne 0) { throw 'Practice status unavailable.' }
$state = $before | ConvertFrom-Json
if (-not $state.offline -or -not $state.paused -or $state.reset_state -ne 'ready' -or $state.restore_unit -notmatch '^[0-9]{1,12}$' -or $state.aircraft_present) {
    throw 'Expected a fresh paused offline reset with a saved F-16 slot.'
}
if (-not ('DcsRestoreKey' -as [type])) {
Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class DcsRestoreKey {
    [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] public static extern uint MapVirtualKey(uint code, uint type);
    [DllImport("user32.dll")] public static extern void keybd_event(byte key, byte scan, uint flags, UIntPtr extra);
}
'@
}
& "$PSScriptRoot\focus_dcs_practice.ps1" -DcsProcessId $DcsProcessId
try {
    # Pause in the same local process as soon as native cockpit restoration
    # succeeds. Keyboard dwell must not consume the low spawn's arming margin.
    uv run python -c "from dcs_ai_pilot.practice import PracticeClient; import json; c=PracticeClient(); c.request('resume'); print(json.dumps(c.request('pause')))"
    if ($LASTEXITCODE -ne 0) { throw 'Cockpit restore failed.' }
    if ([DcsRestoreKey]::GetForegroundWindow() -ne $game.MainWindowHandle) { throw 'Foreground changed during restore.' }
    $scan = [byte][DcsRestoreKey]::MapVirtualKey(0x1B, 0)
    [DcsRestoreKey]::keybd_event(0x1B, $scan, 0, [UIntPtr]::Zero)
    Start-Sleep -Milliseconds 200
    [DcsRestoreKey]::keybd_event(0x1B, $scan, 2, [UIntPtr]::Zero)
} finally {
    uv run python -c "from dcs_ai_pilot.practice import PracticeClient; import json; print(json.dumps(PracticeClient().request('pause')))"
    if ($LASTEXITCODE -ne 0) { throw 'Could not confirm pause after cockpit restore.' }
}
