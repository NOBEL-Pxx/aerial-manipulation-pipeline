param([string]$out)
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public class W32c {
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr after, int x, int y, int cx, int cy, uint flags);
  [DllImport("user32.dll")] public static extern bool GetClientRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool ClientToScreen(IntPtr h, ref POINT p);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int cmd);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
  [StructLayout(LayoutKind.Sequential)] public struct POINT { public int X,Y; }
}
"@
$r3 = Get-Process -Name R3Frontend | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
$db = Get-Process -Name Doubao | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
$h = $r3.MainWindowHandle
# 豆包最小化：它是 topmost，只取消置顶仍会盖住 Unity
if ($db) { [W32c]::ShowWindow($db.MainWindowHandle, 6) | Out-Null }
Start-Sleep -Milliseconds 500
[W32c]::ShowWindow($h, 9) | Out-Null
[W32c]::SetWindowPos($h, [IntPtr](-1), 1700, -7, 1730, 1447, 0x0040) | Out-Null
[W32c]::SetForegroundWindow($h) | Out-Null
Start-Sleep -Milliseconds 900
$r = New-Object W32c+RECT
[W32c]::GetClientRect($h, [ref]$r) | Out-Null
$pt = New-Object W32c+POINT; $pt.X = 0; $pt.Y = 0
[W32c]::ClientToScreen($h, [ref]$pt) | Out-Null
$w = $r.R - $r.L; $hh = $r.B - $r.T
$bmp = New-Object System.Drawing.Bitmap($w, $hh)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen($pt.X, $pt.Y, 0, 0, (New-Object System.Drawing.Size($w, $hh)))
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
"client=${w}x${hh} origin=$($pt.X),$($pt.Y) saved=$out"
