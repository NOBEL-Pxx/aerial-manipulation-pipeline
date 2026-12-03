Add-Type @"
using System;
using System.Text;
using System.Collections.Generic;
using System.Runtime.InteropServices;
public class Enum1 {
  public delegate bool EnumProc(IntPtr h, IntPtr l);
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc cb, IntPtr l);
  [DllImport("user32.dll")] public static extern uint GetWindowThreadProcessId(IntPtr h, out uint pid);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  [DllImport("user32.dll")] public static extern int GetWindowTextW(IntPtr h, StringBuilder s, int n);
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern int GetWindowLongW(IntPtr h, int i);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L,T,R,B; }
  public static List<string> ForPid(uint target) {
    var list = new List<string>();
    EnumWindows((h, l) => {
      uint pid; GetWindowThreadProcessId(h, out pid);
      if (pid == target) {
        var sb = new StringBuilder(256); GetWindowTextW(h, sb, 256);
        RECT r; GetWindowRect(h, out r);
        int ex = GetWindowLongW(h, -20);
        list.Add(string.Format("hwnd={0} vis={1} rect={2},{3},{4},{5} exstyle=0x{6:X} title={7}",
          h, IsWindowVisible(h), r.L, r.T, r.R-r.L, r.B-r.T, ex, sb.ToString()));
      }
      return true;
    }, IntPtr.Zero);
    return list;
  }
}
"@
$p = Get-Process -Name R3Frontend | Select-Object -First 1
"pid=$($p.Id)"
[Enum1]::ForPid([uint32]$p.Id) | ForEach-Object { $_ }