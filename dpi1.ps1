Add-Type @"
using System;
using System.Runtime.InteropServices;
public class Dpi1 {
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr after, int x, int y, int cx, int cy, uint flags);
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern uint GetDpiForWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern bool MoveWindow(IntPtr h, int x, int y, int w, int hh, bool repaint);
  [DllImport("user32.dll")] public static extern int GetSystemMetrics(int i);
  [DllImport("dwmapi.dll")] public static extern int DwmGetWindowAttribute(IntPtr h, int attr, out RECT r, int size);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
}
"@
$r3 = Get-Process -Name R3Frontend | Select-Object -First 1
$h = $r3.MainWindowHandle
"screen metrics: x=" + [Dpi1]::GetSystemMetrics(0) + " y=" + [Dpi1]::GetSystemMetrics(1)
"dpi=" + [Dpi1]::GetDpiForWindow($h)
$r = New-Object Dpi1+RECT
[Dpi1]::GetWindowRect($h, [ref]$r) | Out-Null
"GetWindowRect before: $($r.L),$($r.T) w=$($r.R-$r.L) h=$($r.B-$r.T)"
$rf = New-Object Dpi1+RECT
[Dpi1]::DwmGetWindowAttribute($h, 9, [ref]$rf, 16) | Out-Null
"DWM frame before: $($rf.L),$($rf.T) w=$($rf.R-$rf.L) h=$($rf.B-$rf.T)"
[Dpi1]::SetWindowPos($h, [IntPtr](-1), 1700, -7, 1730, 1447, 0x0040) | Out-Null
Start-Sleep -Milliseconds 300
[Dpi1]::GetWindowRect($h, [ref]$r) | Out-Null
"GetWindowRect after: $($r.L),$($r.T) w=$($r.R-$r.L) h=$($r.B-$r.T)"
[Dpi1]::DwmGetWindowAttribute($h, 9, [ref]$rf, 16) | Out-Null
"DWM frame after: $($rf.L),$($rf.T) w=$($rf.R-$rf.L) h=$($rf.B-$rf.T)"