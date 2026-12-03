$ErrorActionPreference = 'Continue'
$msix = 'D:\Software\Dou_Bao\Files\UnityHubSetup-x64.msix'
Write-Output ('exists=' + (Test-Path -LiteralPath $msix))
try {
    Add-AppxPackage -Path $msix -ErrorAction Stop
    Write-Output 'INSTALL_OK'
} catch {
    Write-Output ('INSTALL_FAIL: ' + $_.Exception.Message)
}
Get-AppxPackage -Name '*Unity*' | Select-Object Name, Version, InstallLocation | Format-Table -AutoSize | Out-String
