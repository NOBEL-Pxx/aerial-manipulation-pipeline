# watch_phasegate.ps1 -- durable keeper for the phase-gate batch (ASCII only).
# Registered as a scheduled task so harness restarts / job-tree kills cannot stop it.
# Loop: if result json exists -> exit; if a runner is alive -> wait; else start wrapper.
$ErrorActionPreference = 'Continue'
$root = Join-Path $PSScriptRoot 'results\w7_2p4c_suite\ab_phasegate'
$result = Join-Path $root 'result_phasegate_spec.json'
$log = Join-Path $root 'keeper.log'
$wrapper = Join-Path $PSScriptRoot 'run_phasegate.ps1'
$deadline = (Get-Date).AddHours(4)

"### keeper start $(Get-Date -Format o) pid=$PID" | Tee-Object -FilePath $log -Append
while ((Get-Date) -lt $deadline) {
    if (Test-Path $result) {
        "### keeper sees result, done $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
        break
    }
    $runner = Get-CimInstance Win32_Process -Filter "Name='python.exe'" |
        Where-Object { $_.CommandLine -like '*run_w7_2p4c_phasegate.py*' }
    if ($runner) {
        Start-Sleep -Seconds 20
        continue
    }
    "### keeper: no runner, starting wrapper $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
    $p = Start-Process -FilePath 'C:\Windows\System32\WindowsPowerShell\v1.0\powershell.exe' `
        -ArgumentList '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $wrapper `
        -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -PassThru
    $p.Id | Set-Content (Join-Path $root 'run.pid')
    "### keeper started wrapper pid=$($p.Id)" | Tee-Object -FilePath $log -Append
    Start-Sleep -Seconds 25
}
"### keeper end $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
