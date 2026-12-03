param([string]$out, [int]$procId = 0)
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public class W32i {
  [DllImport("user32.dll")] public static extern bool SetProcessDpiAwarenessContext(IntPtr ctx);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool GetClientRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool ClientToScreen(IntPtr h, ref POINT p);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int cmd);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern int GetSystemMetrics(int i);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
  [StructLayout(LayoutKind.Sequential)] public struct POINT { public int X,Y; }
}
"@
$ok = [W32i]::SetProcessDpiAwarenessContext([IntPtr](-4))
if (-not $ok) { [W32i]::SetProcessDPIAware() | Out-Null }
"dpiAware=$ok screen=" + [W32i]::GetSystemMetrics(0) + "x" + [W32i]::GetSystemMetrics(1)
$db = Get-Process -Name Doubao -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
if ($db) { [W32i]::ShowWindow($db.MainWindowHandle, 6) | Out-Null; "doubao minimized" }
$target = Get-Process -Id $procId -ErrorAction Stop
$h = $target.MainWindowHandle
"hwnd=$h"
[W32i]::ShowWindow($h, 9) | Out-Null
[W32i]::SetForegroundWindow($h) | Out-Null
Start-Sleep -Milliseconds 1500
$r = New-Object W32i+RECT
[W32i]::GetClientRect($h, [ref]$r) | Out-Null
$pt = New-Object W32i+POINT; $pt.X = 0; $pt.Y = 0
[W32i]::ClientToScreen($h, [ref]$pt) | Out-Null
$w = $r.R - $r.L; $hh = $r.B - $r.T
"client=${w}x${hh} origin=$($pt.X),$($pt.Y)"
$bmp = New-Object System.Drawing.Bitmap($w, $hh)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen($pt.X, $pt.Y, 0, 0, (New-Object System.Drawing.Size($w, $hh)))
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
"saved $out size=${w}x${hh}"
