# run_phasegate.ps1 -- phase-gate chain: 1-seed identity smoke -> t4 (10) -> t1 (10)
# ASCII only: Windows PowerShell 5.1 reads scripts as ANSI, Chinese paths would garble.
# Uses $PSScriptRoot so the working directory does not depend on the caller cwd.
$ErrorActionPreference = 'Continue'
$root = Join-Path $PSScriptRoot 'results\w7_2p4c_suite\ab_phasegate'
$smoke = Join-Path $root 'smoke'
$log = Join-Path $root 'run.log'
$model = Join-Path $PSScriptRoot 'results\w7_2p4c_suite\models_r3f2.npz'
$asset = 'assets/mounted_arl_so101_down_yaw_m90_candidate.usda'
Set-Location -LiteralPath $PSScriptRoot
$py = 'D:\Software\Miniconda3\envs\vla\python.exe'
New-Item -ItemType Directory -Force -Path $smoke | Out-Null

"### phasegate start $(Get-Date -Format o) model=$model" | Tee-Object -FilePath $log -Append

if (!(Test-Path (Join-Path $smoke 't2_phasegate_5101\summary.json'))) {
    & $py -u -X utf8 teleop_m1.py --headless --w7-2p4c-task track --w7-2p4c-arm phasegate --w7-2p4c-gate spec --w7-2p4c-seed 5101 --w7-2p4c-output (Join-Path $smoke 't2_phasegate_5101') --w7-2p4c-model $model --follower-asset $asset --hold 0 *> (Join-Path $smoke 'phasegate_5101.log')
    "### smoke phasegate exit $LASTEXITCODE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
}
if (!(Test-Path (Join-Path $smoke 't2_corrector_5101\summary.json'))) {
    & $py -u -X utf8 teleop_m1.py --headless --w7-2p4c-task track --w7-2p4c-arm corrector --w7-2p4c-gate spec --w7-2p4c-seed 5101 --w7-2p4c-output (Join-Path $smoke 't2_corrector_5101') --w7-2p4c-model $model --follower-asset $asset --hold 0 *> (Join-Path $smoke 'corrector_5101.log')
    "### smoke corrector exit $LASTEXITCODE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
}
& $py -X utf8 (Join-Path $root 'compare_phasegate_smoke.py') *>> $log
"### smoke compare exit $LASTEXITCODE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append

& $py -u -X utf8 run_w7_2p4c_phasegate.py --arm phasegate --gate spec --tasks t4,t1 --resume *>> $log
"### phasegate runner exit $LASTEXITCODE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
"### ALL DONE $(Get-Date -Format o)" | Tee-Object -FilePath $log -Append
