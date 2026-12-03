param([string]$out, [int]$px = 1700, [int]$py = -7, [int]$pw = 1730, [int]$ph = 1447)
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public class W32b {
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr after, int x, int y, int cx, int cy, uint flags);
  [DllImport("user32.dll")] public static extern bool GetClientRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool ClientToScreen(IntPtr h, ref POINT p);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int cmd);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
  [StructLayout(LayoutKind.Sequential)] public struct POINT { public int X,Y; }
}
"@
$r3 = Get-Process -Name R3Frontend | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
$db = Get-Process -Name Doubao | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
# 豆包取消置顶，避免它盖在 Unity 上
if ($db) { [W32b]::SetWindowPos($db.MainWindowHandle, [IntPtr](-2), 0,0,0,0, 0x0013) | Out-Null }
if (-not $r3) { throw "no R3Frontend window" }
$h = $r3.MainWindowHandle
[W32b]::ShowWindow($h, 9) | Out-Null
# 位置可以给负值：让标题栏上移 7px，客户区正好落到屏幕底
[W32b]::SetWindowPos($h, [IntPtr](-1), $px, $py, $pw, $ph, 0x0040) | Out-Null
Start-Sleep -Milliseconds 1200
$r = New-Object W32b+RECT
[W32b]::GetClientRect($h, [ref]$r) | Out-Null
$pt = New-Object W32b+POINT; $pt.X = 0; $pt.Y = 0
[W32b]::ClientToScreen($h, [ref]$pt) | Out-Null
$w = $r.R - $r.L; $hh = $r.B - $r.T
"client=${w}x${hh} origin=$($pt.X),$($pt.Y)"
if ($w -le 0 -or $hh -le 0) { throw "bad client rect" }
$bmp = New-Object System.Drawing.Bitmap($w, $hh)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen($pt.X, $pt.Y, 0, 0, (New-Object System.Drawing.Size($w, $hh)))
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
"saved $out bytes=" + (Get-Item -LiteralPath $out).Length
