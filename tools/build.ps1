# 编译 f103_bike 并显示日志末尾
#
# 用法（在 工程\f103自行车 目录下，或从任何目录用完整路径调用）：
#   .\tools\build.ps1              # 增量编译
#   .\tools\build.ps1 -Rebuild     # 全量重建
#
# 为什么需要这个脚本：UV4.exe 的退出码不可信（构建成功后常返回
# -1073741819 = 0xC0000005），照退出码判断会误判失败。这里按日志末行的
# "N Error(s), M Warning(s)" 判定。另外 UV4 偶发构建完不退出，带超时保护。

param(
    [switch]$Rebuild
)

$ErrorActionPreference = "Stop"

# 脚本在 工程\f103自行车\tools\，主工程在上一级的 f103_bike\
$projectRoot = Split-Path -Parent $PSScriptRoot
$projFile    = Join-Path $projectRoot "f103_bike\MDK-ARM\f103_bike.uvprojx"
$logFile     = Join-Path $projectRoot "f103_bike\MDK-ARM\build.log"

if (-not (Test-Path $projFile)) {
    Write-Error "找不到 Keil 工程：$projFile"
    exit 2
}

$uv4 = "D:\keil543\UV4\UV4.exe"
if (-not (Test-Path $uv4)) {
    Write-Error "找不到 Keil UV4：$uv4"
    exit 2
}

# 先删旧日志，避免读到上一次的结果而误判成功
if (Test-Path $logFile) { Remove-Item $logFile -Force }

$uvArgs = @("-b", $projFile, "-t", "f103_bike", "-j0", "-o", $logFile)
if ($Rebuild) { $uvArgs += "-r" }

$p = Start-Process -FilePath $uv4 -ArgumentList $uvArgs -PassThru -NoNewWindow
if (-not $p.WaitForExit(300000)) {
    Write-Warning "UV4 超过 300s 未退出，强制结束（编译可能已完成，请看日志）"
    try { $p.Kill() } catch {}
    Start-Sleep -Milliseconds 500
}

if (-not (Test-Path $logFile)) {
    Write-Error "没有生成日志：$logFile"
    exit 4
}

Get-Content $logFile -Tail 20

$txt = Get-Content $logFile -Raw
if ($txt -match '(\d+)\s+Error\(s\)\s*,\s*(\d+)\s+Warning\(s\)') {
    $e = [int]$Matches[1]
    $w = [int]$Matches[2]
    Write-Host ""
    Write-Host "=== RESULT: $e Error(s), $w Warning(s) ==="
    if ($e -gt 0) { exit 1 }
    exit 0
} else {
    Write-Warning "日志里未找到 Error/Warning 统计行，编译可能未正常结束"
    exit 3
}
