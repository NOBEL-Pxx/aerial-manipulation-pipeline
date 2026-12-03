# run_table1.ps1 -- Table 1 three-arm batch (detached; ASCII only)
$ErrorActionPreference = 'Continue'
$root = Join-Path $PSScriptRoot 'results\w5_table1_ff'
$log = Join-Path $root 'run.log'
Set-Location -LiteralPath $PSScriptRoot
$py = 'D:\Software\Miniconda3\envs\vla\python.exe'
"### table1 start $(Get-Date -Format o) pid=$PID" | Tee-Object -FilePath $log -Append
& $py -u -X utf8 run_w5_table1_ff.py --resume --retries 2 --timeout 900 *>> $log
"### table1 exit $LASTEXITCODE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
"### ALL DONE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
