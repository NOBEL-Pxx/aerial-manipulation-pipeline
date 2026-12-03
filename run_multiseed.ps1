$root = "C:\Users\Administrator\Documents\ChatGPT\青苗计划"
$py   = "D:\Software\Miniconda3\envs\vla\python.exe"
Set-Location -LiteralPath $root
$env:WM_STATIC = $null
$env:WM_JITTER = ".30"

foreach ($s in 1..6) {
    $dir = Join-Path $root "results\campus_wm_v5_multiseed\seed$s"
    New-Item -ItemType Directory -Force -Path $dir | Out-Null
    $log = Join-Path $dir "run.log"
    $err = Join-Path $dir "run.err.log"
    $env:WM_SEED = "$s"
    $proc = Start-Process -FilePath $py -ArgumentList @(
        '-u','-X','utf8','teleop_m1.py',
        '--inspection', "results/campus_wm_v5_multiseed/seed$s",
        '--playback-rate','8','--hold','900',
        '--follower-asset','assets/mounted_arl_so101_down_yaw_m90_candidate.usda',
        '--campus-usd','C:/Users/Administrator/Doubao/chats/2026-10-30/new-chat/campus/lzu_yuzhong_v3.usd'
    ) -WorkingDirectory $root -RedirectStandardOutput $log -RedirectStandardError $err -PassThru
    Write-Output ("seed{0} started PID={1}" -f $s, $proc.Id)

    $deadline = (Get-Date).AddSeconds(480)
    $done = $false
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Seconds 10
        if (Test-Path -LiteralPath $log) {
            $hit = Select-String -LiteralPath $log -Pattern 'Inspection result' -SimpleMatch -Quiet
            if ($hit) { $done = $true; break }
        }
        if (-not (Get-Process -Id $proc.Id -ErrorAction SilentlyContinue)) { break }
    }
    Write-Output ("seed{0} result_detected={1}" -f $s, $done)
    $p = Get-Process -Id $proc.Id -ErrorAction SilentlyContinue
    if ($p) { Stop-Process -Id $proc.Id -Force }
    Start-Sleep -Seconds 10
}
Write-Output "ALL_SEEDS_DONE"
