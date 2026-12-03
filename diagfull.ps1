Add-Type -AssemblyName System.Drawing
$bmp = New-Object System.Drawing.Bitmap(3440, 1440)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen(0, 0, 0, 0, (New-Object System.Drawing.Size(3440, 1440)))
$small = New-Object System.Drawing.Bitmap($bmp, 1376, 576)
$path = "C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\_diag_full.png"
$small.Save($path, [System.Drawing.Imaging.ImageFormat]::Png)
$g.Dispose(); $bmp.Dispose(); $small.Dispose()
"saved $path bytes=" + (Get-Item -LiteralPath $path).Length
$r3 = Get-Process -Name R3Frontend | Select-Object -First 1
"r3 responding=" + $r3.Responding + " cpu=" + [math]::Round($r3.CPU,1) + " ws(MB)=" + [math]::Round($r3.WorkingSet64/1MB,1)