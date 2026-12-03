$ErrorActionPreference = "Stop"

$mb    = "C:\Program Files\Unity\Hub\Editor\6000.6.8f1\Editor\Data\MonoBleedingEdge"
$proj  = "C:\Users\Administrator\Documents\ChatGPT\青苗计划\results\r3_campus_switch\unity"
$managed = Join-Path $proj "Build\R3Frontend_Data\Managed"
$scripts = Join-Path $proj "Assets\Scripts"
$outDll  = Join-Path $managed "Assembly-CSharp_new.dll"
$rsp     = Join-Path $env:TEMP "r3_art_build.rsp"

# 引用：Managed 下所有 dll，排除将被替换的 Assembly-CSharp 本体
$refs = @()
foreach ($d in Get-ChildItem -LiteralPath $managed -Filter *.dll -File) {
    if ($d.Name -eq "Assembly-CSharp.dll") { continue }
    if ($d.Name -eq "Assembly-CSharp_new.dll") { continue }
    $refs += '/r:"' + $d.FullName + '"'
}

# 源文件：只要 Scripts 下的 .cs（.cs.bak_* 不会匹配 *.cs）
$srcs = @()
foreach ($f in Get-ChildItem -LiteralPath $scripts -Filter *.cs -File) {
    $srcs += '"' + $f.FullName + '"'
}

$lines = @()
$lines += "/target:library"
$lines += "/out:`"$outDll`""
$lines += "/nostdlib+"
$lines += "/langversion:9"
$lines += "/unsafe+"
$lines += "/optimize+"
$lines += "/deterministic+"
$lines += "/define:UNITY_2022_3_OR_NEWER;UNITY_6000_0_OR_NEWER;UNITY_STANDALONE_WIN;ENABLE_MONO"
$lines += '/r:"' + (Join-Path $mb "lib\mono\4.5\mscorlib.dll") + '"'
$lines += '/r:"' + (Join-Path $mb "lib\mono\4.5\System.dll") + '"'
$lines += '/r:"' + (Join-Path $mb "lib\mono\4.5\System.Core.dll") + '"'
$lines += $refs
$lines += $srcs

[IO.File]::WriteAllLines($rsp, $lines, (New-Object Text.UTF8Encoding $false))
Write-Output ("rsp written: refs=" + $refs.Count + " srcs=" + $srcs.Count)
Write-Output ("srcs: " + ($srcs -join ", "))

$csc = Join-Path $mb "lib\mono\4.5\csc.exe"
$args = @($csc, "@$rsp")
$out = & (Join-Path $mb "bin\mono.exe") $csc "@$rsp" 2>&1
Write-Output "--- csc output ---"
$out | ForEach-Object { Write-Output $_ }
Write-Output ("exit=$LASTEXITCODE")

if (Test-Path -LiteralPath $outDll) {
    $f = Get-Item -LiteralPath $outDll
    Write-Output ("OUT OK: " + $f.FullName + "  size=" + $f.Length)
} else {
    Write-Output "OUT MISSING"
}
