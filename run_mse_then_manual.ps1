# run_mse_then_manual.ps1 -- 续跑 mse C 统计 + 随后手动层 Isaac 烟测（GPU 串行）
# 由 Start-Process 脱离启动，harness 重启不会带走；进度看日志。
$ErrorActionPreference = 'Continue'
Set-Location 'C:\Users\Administrator\Documents\ChatGPT\青苗计划'
$py = 'D:\Software\Miniconda3\envs\vla\python.exe'
$log = 'results\w7_2p4c_suite\abseeds\mse_run.log'
$manualLog = 'results\manual_flight_v1\manual_smoke.log'

"### mse start $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
& $py -u -X utf8 run_w7_2p4c_abseeds.py --kind mse --resume --retries 3 --timeout 900 --skip-failures *>> $log
"### mse exit $LASTEXITCODE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append

"### manual smoke start $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
& $py -u -X utf8 teleop_m1.py --headless --manual-flight --manual-demo --settle 15 --hold 0 *>> $manualLog
"### manual smoke exit $LASTEXITCODE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
"### ALL DONE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
