# Queue the v3 causal pair behind the certified-stop grid: start it only after the
# stop runner has exited, so the two never hold the GPU at the same time.
$py = 'D:\Software\Miniconda3\envs\vla\python.exe'
$root = 'C:\Users\Administrator\Documents\ChatGPT\青苗计划'
$stopPid = 13516
$wait = 0
while ($wait -lt 14400) {
    $alive = Get-Process -Id $stopPid -ErrorAction SilentlyContinue
    if (-not $alive) { break }
    Start-Sleep -Seconds 30
    $wait += 30
}
$v3 = Join-Path $root 'r3_collision_inject_20261115\run_v3_visible_causal.py'
$log = Join-Path $root 'results\v3_visible_causal_20261120\runner.log'
New-Item -ItemType Directory -Force -Path (Split-Path $log) | Out-Null
Start-Process -FilePath $py -ArgumentList '-u','-X','utf8',$v3 -WorkingDirectory $root `
    -RedirectStandardOutput $log `
    -RedirectStandardError (Join-Path $root 'results\v3_visible_causal_20261120\runner.err.log') `
    -WindowStyle Hidden
