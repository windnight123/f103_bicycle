# 死机现场抓取：用 ST-LINK 热插拔读取 CPU 寄存器与故障状态
#
# 用途：板子死机（串口停、屏幕冻结）后立即运行本脚本，
#       在不复位、不停机的前提下读出 CPU 卡在哪条指令，
#       比在固件里加诊断代码更快、更准。
#
# 原理：
#   -c SWD HOTPLUG 连接不会复位目标，也不会改变其运行状态
#   -Halt 之后才能稳定读寄存器
#   读 SCB 的 CFSR/HFSR 判断是否是硬件异常
#   读 PC 后用 Keil 生成的 .map 反查函数名
#
# 用法：
#   pwsh -File tools\capture_crash.ps1
#   pwsh -File tools\capture_crash.ps1 -KeepHalted     # 抓完不停机恢复

param(
    [switch]$KeepHalted
)

$ErrorActionPreference = "Stop"
$cli = "C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe"
if (-not (Test-Path $cli)) {
    Write-Host "找不到 ST-LINK_CLI.exe: $cli" -ForegroundColor Red
    exit 1
}

Write-Host "=== 热插拔连接（不复位目标）===" -ForegroundColor Cyan
& $cli -c SWD HOTPLUG 2>&1 | Select-String -Pattern "Connected|HotPlug|Error" | ForEach-Object { $_.Line }

Write-Host ""
Write-Host "=== 停机并读取核心寄存器 ===" -ForegroundColor Cyan
# -Halt 让核心停下，之后才能稳定读寄存器
& $cli -c SWD HOTPLUG -Halt 2>&1 | Out-Null

# Cortex-M3 核心寄存器地址（通过 SCB / 调试寄存器）
# 0xE000ED04 ICSR, 0xE000ED28 CFSR, 0xE000ED2C HFSR
# 0xE000ED34 MMFAR, 0xE000ED38 BFAR
# 0xE000ED08 VTOR
$regs = @(
    @{ name = "ICSR  (中断控制/状态)"; addr = "0xE000ED04" },
    @{ name = "CFSR  (可配置故障状态)"; addr = "0xE000ED28" },
    @{ name = "HFSR  (硬故障状态)";     addr = "0xE000ED2C" },
    @{ name = "MMFAR (内存管理故障地址)"; addr = "0xE000ED34" },
    @{ name = "BFAR  (总线故障地址)";   addr = "0xE000ED38" },
    @{ name = "VTOR  (向量表偏移)";     addr = "0xE000ED08" }
)

foreach ($r in $regs) {
    $out = & $cli -c SWD HOTPLUG -r32 $r.addr 1 2>&1
    # 输出形如 "0xE000ED28 : 00000000 "
    $m = $out | Select-String -Pattern "0x[0-9A-Fa-f]{8}\s*:\s*([0-9A-Fa-f]{8})"
    if ($m) {
        $hex = "0x" + $m.Matches[0].Groups[1].Value.ToUpper()
        "{0,-30} = {1}" -f $r.name, $hex
    } else {
        "{0,-30} = (读取失败)" -f $r.name
    }
}

Write-Host ""
Write-Host "=== 判读 ===" -ForegroundColor Cyan
Write-Host "CFSR = 0x00000000 且 HFSR = 0x00000000  -> 不是硬件异常，是逻辑卡死"
Write-Host "  （此时 MMFAR/BFAR 的值是残留，无效，不要看）"
Write-Host "CFSR 非 0  -> 硬件异常，按位判断类型（见 说明.md §5.8 判读表）"
Write-Host "  MMFAR 仅在 CFSR bit7  (MMARVALID) 置位时有意义"
Write-Host "  BFAR  仅在 CFSR bit15 (BFARVALID) 置位时有意义"
Write-Host ""
Write-Host "ICSR 关注 bit 11-8 (VECTACTIVE)：非 0 说明卡在某个中断里" -ForegroundColor Cyan
Write-Host "  常见值：0x00000000=线程模式  0x0000000B=异常11(SVCall)"
Write-Host "          0x0000000E=异常14(PendSV)  0x0000000F=异常15(SysTick)"
Write-Host ""
Write-Host "=== 提示 ===" -ForegroundColor Yellow
Write-Host "本脚本不读取 PC/SP（ST-LINK CLI 不支持直接读核心寄存器）。"
Write-Host "若需精确 PC，请用 Keil 的 Debug 模式连接后查看 Registers 窗口，"
Write-Host "或改用 tools\serial_logger.ps1 配合固件内的 FAULT 输出。"

if (-not $KeepHalted) {
    Write-Host ""
    Write-Host "=== 恢复运行 ===" -ForegroundColor Cyan
    & $cli -c SWD HOTPLUG -Run 2>&1 | Select-String -Pattern "Run|Error" | ForEach-Object { $_.Line }
}
