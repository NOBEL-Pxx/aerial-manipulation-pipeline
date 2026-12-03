# 等扫描结束，然后自动出表，写就绪标记
$log  = "C:\Users\Administrator\Documents\ChatGPT\青苗计划\sweep_out\_progress.txt"
$base = "C:\Users\Administrator\Documents\ChatGPT\青苗计划"
$py   = "D:\Software\Miniconda3\envs\vla\python.exe"
$start = Get-Date

while (-not ((Get-Content -LiteralPath $log -Tail 1) -match "ALL DONE")) {
    Start-Sleep -Seconds 20
    if (((Get-Date) - $start).TotalMinutes -gt 90) { break }
}
Set-Location $base
& $py "$base\analyze_sweep.py" *> "$base\sweep_out\table.txt"
"ready " + (Get-Date -Format "HH:mm:ss") | Set-Content -LiteralPath "$base\sweep_out\_table_ready.txt" -Encoding utf8
