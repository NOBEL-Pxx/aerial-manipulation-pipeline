param([string]$out, [int]$px = 1700, [int]$py = 0, [int]$pw = 1730, [int]$ph = 1447)
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public class W32d {
  [DllImport("user32.dll")] public static extern bool SetProcessDpiAwarenessContext(IntPtr ctx);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr after, int x, int y, int cx, int cy, uint flags);
  [DllImport("user32.dll")] public static extern bool GetClientRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool ClientToScreen(IntPtr h, ref POINT p);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int cmd);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern int GetSystemMetrics(int i);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
  [StructLayout(LayoutKind.Sequential)] public struct POINT { public int X,Y; }
}
"@
# 必须先切 DPI-aware，否则坐标会被 175% 缩放虚拟化，窗口跑到屏幕外
$ok = [W32d]::SetProcessDpiAwarenessContext([IntPtr](-4))
if (-not $ok) { [W32d]::SetProcessDPIAware() | Out-Null }
"dpiAware=$ok screen=" + [W32d]::GetSystemMetrics(0) + "x" + [W32d]::GetSystemMetrics(1)
$r3 = Get-Process -Name R3Frontend | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
$db = Get-Process -Name Doubao | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
if ($db) { [W32d]::ShowWindow($db.MainWindowHandle, 6) | Out-Null }
$h = $r3.MainWindowHandle
[W32d]::ShowWindow($h, 9) | Out-Null
[W32d]::SetWindowPos($h, [IntPtr](-1), $px, $py, $pw, $ph, 0x0040) | Out-Null
[W32d]::SetForegroundWindow($h) | Out-Null
Start-Sleep -Milliseconds 1200
$r = New-Object W32d+RECT
[W32d]::GetClientRect($h, [ref]$r) | Out-Null
$pt = New-Object W32d+POINT; $pt.X = 0; $pt.Y = 0
[W32d]::ClientToScreen($h, [ref]$pt) | Out-Null
$w = $r.R - $r.L; $hh = $r.B - $r.T
"client=${w}x${hh} origin=$($pt.X),$($pt.Y)"
$bmp = New-Object System.Drawing.Bitmap($w, $hh)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen($pt.X, $pt.Y, 0, 0, (New-Object System.Drawing.Size($w, $hh)))
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
"saved $out size=${w}x${hh}"