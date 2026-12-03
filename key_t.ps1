param([string]$out, [int]$presses = 1)
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public class W32e {
  [DllImport("user32.dll")] public static extern bool SetProcessDpiAwarenessContext(IntPtr ctx);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr after, int x, int y, int cx, int cy, uint flags);
  [DllImport("user32.dll")] public static extern bool GetClientRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool ClientToScreen(IntPtr h, ref POINT p);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int cmd);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern bool PostMessageW(IntPtr h, uint msg, IntPtr w, IntPtr l);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
  [StructLayout(LayoutKind.Sequential)] public struct POINT { public int X,Y; }
}
"@
$ok = [W32e]::SetProcessDpiAwarenessContext([IntPtr](-4))
if (-not $ok) { [W32e]::SetProcessDPIAware() | Out-Null }
$r3 = Get-Process -Name R3Frontend | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
$h = $r3.MainWindowHandle
[W32e]::ShowWindow($h, 9) | Out-Null
[W32e]::SetWindowPos($h, [IntPtr](-1), 1700, -34, 1740, 1474, 0x0040) | Out-Null
[W32e]::SetForegroundWindow($h) | Out-Null
Start-Sleep -Milliseconds 600
for ($i = 0; $i -lt $presses; $i++) {
  [W32e]::PostMessageW($h, 0x0100, [IntPtr]0x54, [IntPtr]0x001E0001) | Out-Null   # WM_KEYDOWN VK_T
  Start-Sleep -Milliseconds 120
  [W32e]::PostMessageW($h, 0x0101, [IntPtr]0x54, [IntPtr]0xC01E0001) | Out-Null   # WM_KEYUP
  Start-Sleep -Milliseconds 900
}
$r = New-Object W32e+RECT
[W32e]::GetClientRect($h, [ref]$r) | Out-Null
$pt = New-Object W32e+POINT; $pt.X = 0; $pt.Y = 0
[W32e]::ClientToScreen($h, [ref]$pt) | Out-Null
$w = $r.R - $r.L; $hh = $r.B - $r.T
$bmp = New-Object System.Drawing.Bitmap($w, $hh)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen($pt.X, $pt.Y, 0, 0, (New-Object System.Drawing.Size($w, $hh)))
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
"client=${w}x${hh} origin=$($pt.X),$($pt.Y) saved=$out"