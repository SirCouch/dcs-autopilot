param([Parameter(Mandatory = $true)][int]$DcsProcessId)
$ErrorActionPreference = 'Stop'
$game = Get-Process -Id $DcsProcessId
if ($game.ProcessName -ne 'DCS' -or $game.MainWindowHandle -eq 0) {
    throw 'Expected a visible DCS window.'
}
if (-not ('DcsPracticeWindowFocus' -as [type])) {
    Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class DcsPracticeWindowFocus {
    [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, IntPtr pid);
    [DllImport("kernel32.dll")] public static extern uint GetCurrentThreadId();
    [DllImport("user32.dll")] public static extern bool AttachThreadInput(uint first, uint second, bool attach);
    [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
    [DllImport("user32.dll")] public static extern bool BringWindowToTop(IntPtr h);
    [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int command);
}
'@
}
$window = $game.MainWindowHandle
if ([DcsPracticeWindowFocus]::GetForegroundWindow() -ne $window) {
    $callingThread = [DcsPracticeWindowFocus]::GetCurrentThreadId()
    $foregroundThread = [DcsPracticeWindowFocus]::GetWindowThreadProcessId(
        [DcsPracticeWindowFocus]::GetForegroundWindow(), [IntPtr]::Zero)
    $attached = $false
    try {
        if ($foregroundThread -and $foregroundThread -ne $callingThread) {
            $attached = [DcsPracticeWindowFocus]::AttachThreadInput($callingThread, $foregroundThread, $true)
        }
        [void][DcsPracticeWindowFocus]::ShowWindow($window, 9)
        [void][DcsPracticeWindowFocus]::BringWindowToTop($window)
        [void][DcsPracticeWindowFocus]::SetForegroundWindow($window)
    } finally {
        if ($attached) {
            [void][DcsPracticeWindowFocus]::AttachThreadInput($callingThread, $foregroundThread, $false)
        }
    }
}
Start-Sleep -Milliseconds 2500
if ([DcsPracticeWindowFocus]::GetForegroundWindow() -ne $window) {
    throw 'DCS is not foreground.'
}
