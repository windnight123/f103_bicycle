# 烧录 f103_bike 到 STM32F103C8T6（ST-LINK_CLI，烧完自动复位运行）
#
# 用法：
#   .\flash.ps1                # 烧 MDK 输出的 hex，烧完自动运行
#   .\flash.ps1 -Erase         # 先全片擦除再烧
#   .\flash.ps1 -NoRun         # 只烧不跑
#   .\flash.ps1 -Hex <路径>    # 指定别的 hex
#
# 为什么不用 UV4 -f：headless 模式下 ST-Link 连接失败时 UV4 会弹一个
# 不可见的模态对话框，进程挂住不返回（本机实测过）。ST-LINK_CLI 不会。
# 另外 UV4 -f 只做 Erase/Program/Verify，不执行 Reset and Run，
# 烧完板上跑的还是旧镜像；ST-LINK_CLI 的 -Rst 会真正复位重启。

param(
    [switch]$Erase,
    [switch]$NoRun,
    [string]$Hex = ""
)

$ErrorActionPreference = "Stop"

$cli = "C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe"
if (-not (Test-Path $cli)) {
    Write-Error "找不到 ST-LINK_CLI.exe：$cli"
    exit 2
}

# 默认用本工程 MDK 输出的 hex（相对本脚本所在 tools 目录）
if ([string]::IsNullOrWhiteSpace($Hex)) {
    $Hex = Join-Path $PSScriptRoot "..\f103_bike\MDK-ARM\f103_bike\f103_bike.hex"
}
$Hex = [System.IO.Path]::GetFullPath($Hex)

if (-not (Test-Path $Hex)) {
    Write-Error "找不到 hex 文件：$Hex  —— 请先编译（.\tools\build.ps1）"
    exit 3
}

$fi = Get-Item $Hex
Write-Host "HEX : $($fi.FullName)"
Write-Host "大小: $($fi.Length) 字节"
Write-Host "时间: $($fi.LastWriteTime)"
Write-Host ""

# -V 校验  -P 编程  -Rst 复位运行
# -c 的语法（本机 ST-LINK_CLI 3.6.0.0 + ST-Link V2-1 FW V2J48M35 实测）：
#   -c SWD FREQ=4000 UR    ← 能正常连上
#   实测结论：
#     SWD + UR                  可用，默认已是 4000K
#     SWD + Freq=<kHz> + UR     可用
#     SWD + SWCLK=<kHz> + UR    能用但打印 "SWCLK is obsolete"
#     SWD + SWJCLK=<kHz> + UR   报 "Unknown debug protocol or option!"（不可用）
#   所以这里不用任何频率参数，走默认 4000K —— 最少歧义。
#   UR = connect under reset，目标板正在跑用户代码时也能稳定连上。
$cliArgs = @("-c", "SWD", "UR")
if ($Erase) { $cliArgs += "-ME" }
$cliArgs += @("-P", $Hex, "-V")
if (-not $NoRun) { $cliArgs += "-Rst" }

Write-Host "执行: ST-LINK_CLI $($cliArgs -join ' ')"
Write-Host ""

$output = & $cli @cliArgs 2>&1
$output | ForEach-Object { Write-Host $_ }

# ST-LINK_CLI 的退出码不完全可靠，以输出内容为准
$text = ($output | Out-String)
if ($text -match "Programming Complete|Verification\.\.\.OK") {
    Write-Host ""
    Write-Host "=== 烧录成功 ===" -ForegroundColor Green
    if (-not $NoRun) { Write-Host "已复位运行（-Rst）" }
    exit 0
} else {
    Write-Host ""
    Write-Warning "未看到成功的标志（Programming Complete / Verification...OK）"
    Write-Warning "请检查：ST-Link 是否插好、SWDIO/SWCLK/GND/3V3 四根线是否接对、目标板是否上电"
    exit 1
}
