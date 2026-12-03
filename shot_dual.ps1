param([string]$out)
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System;
using System.Runtime.InteropServices;
public class W3d {
  [DllImport("user32.dll")] public static extern bool SetProcessDpiAwarenessContext(IntPtr ctx);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool SetWindowPos(IntPtr h, IntPtr after, int x, int y, int cx, int cy, uint flags);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int cmd);
  [DllImport("user32.dll")] public static extern int GetSystemMetrics(int i);
}
"@
$ok = [W3d]::SetProcessDpiAwarenessContext([IntPtr](-4))
if (-not $ok) { [W3d]::SetProcessDPIAware() | Out-Null }
$sw = [W3d]::GetSystemMetrics(0); $sh = [W3d]::GetSystemMetrics(1)
"screen=${sw}x${sh}"
$db = Get-Process -Name Doubao -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
if ($db) { [W3d]::ShowWindow($db.MainWindowHandle, 6) | Out-Null }
$isaac = Get-Process -Id 8872 -ErrorAction Stop
$unity = Get-Process -Name R3Frontend -ErrorAction Stop | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
[W3d]::ShowWindow($isaac.MainWindowHandle, 9) | Out-Null
[W3d]::ShowWindow($unity.MainWindowHandle, 9) | Out-Null
# 左 Isaac 缩到 1560 宽，右 Unity 保持原生 1740 外框（客户区 1716×1410）
[W3d]::SetWindowPos($isaac.MainWindowHandle, [IntPtr](-1), 0, -24, 1570, 1230, 0x0040) | Out-Null
[W3d]::SetWindowPos($unity.MainWindowHandle, [IntPtr](-1), 1570, -34, 1740, 1474, 0x0040) | Out-Null
Start-Sleep -Milliseconds 2500
$bmp = New-Object System.Drawing.Bitmap($sw, $sh)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen(0, 0, 0, 0, (New-Object System.Drawing.Size($sw, $sh)))
$bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose()
"saved $out size=${sw}x${sh}"
