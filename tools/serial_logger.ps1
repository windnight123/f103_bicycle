<#
.SYNOPSIS
    自行车监看系统 —— 串口全量日志服务（前台常驻）。

.DESCRIPTION
    持续监听 STM32 通过 ST-Link 虚拟串口（默认 COM6, 115200 8N1）发来的
    每一行数据，加上墙钟时间戳后原样写入本地日志文件。

    【保存内容】固件发来的全部行，不做解析、不丢弃：
      - 启动信息（=== BIKE MONITOR ===、wheel_r、sensors、zero_pose、CSV 表头）
      - 每秒一行的数据 CSV
      - 任何诊断行 / 异常输出

    【文件命名】按天分文件：日志/bike_yyyy-MM-dd.log
      跨天自动切换；同一天多次启动追加写，并用"--- session start ---"分隔。

    【健壮性】
      - 串口被拔出 / 板子复位导致读异常时，自动每 2 秒重连
      - Ctrl+C / 关闭窗口时，finally 里 flush 并关闭串口，不丢尾部数据
      - 每 10 行或每 1 秒 flush 一次，兼顾磁盘 IO 与数据完整性

.PARAMETER Port
    串口名，默认 COM6。

.PARAMETER Baud
    波特率，默认 115200（与固件一致）。

.PARAMETER LogDir
    日志目录，默认脚本所在目录上一级的"日志"文件夹。

.PARAMETER Quiet
    加此开关则终端不回显数据行，只显示状态信息。

.PARAMETER DurationSeconds
    可选：运行多少秒后自动停止（走正常收尾流程）。
    用于限时抓数 / 自测；不指定则一直运行到 Ctrl+C。

.EXAMPLE
    pwsh -NoProfile -File .\tools\serial_logger.ps1
    pwsh -NoProfile -File .\tools\serial_logger.ps1 -Port COM6 -Quiet
    pwsh -NoProfile -File .\tools\serial_logger.ps1 -DurationSeconds 60

.NOTES
    必须用 PowerShell 7（pwsh），不要用系统自带的 Windows PowerShell 5.1。
    停止：按 Ctrl+C，或直接关闭窗口。
#>

param(
    [string]$Port            = "COM6",
    [int]   $Baud            = 115200,
    [string]$LogDir          = "",
    [switch]$Quiet,
    [int]   $DurationSeconds = 0
)

$ErrorActionPreference = "Stop"

# ---- 解析日志目录（默认 <工程>/日志） ----
if ([string]::IsNullOrWhiteSpace($LogDir)) {
    $projectRoot = Split-Path -Parent $PSScriptRoot
    $LogDir = Join-Path $projectRoot "日志"
}
$LogDir = [System.IO.Path]::GetFullPath($LogDir)
if (-not (Test-Path $LogDir)) {
    New-Item -ItemType Directory -Path $LogDir -Force | Out-Null
}

Write-Host "=== 自行车监看系统 串口日志服务 ===" -ForegroundColor Cyan
Write-Host "串口   : $Port @ $Baud 8N1"
Write-Host "日志目录: $LogDir"
Write-Host "停止方式: Ctrl+C"
Write-Host ""

# ---- 日志写入器（按天切文件） ----
$script:currentDay = ""
$script:writer     = $null
$script:logPath    = ""

function Open-LogForDay {
    param([datetime]$Now)

    $day = $Now.ToString("yyyy-MM-dd")
    if ($day -eq $script:currentDay -and $null -ne $script:writer) {
        return
    }

    # 切换前把旧文件收尾
    if ($null -ne $script:writer) {
        try { $script:writer.Flush(); $script:writer.Dispose() } catch {}
    }

    $script:logPath = Join-Path $LogDir "bike_$day.log"
    $newFile = -not (Test-Path $script:logPath)

    # UTF-8 无 BOM，追加写
    $enc = New-Object System.Text.UTF8Encoding($false)
    $fs = New-Object System.IO.FileStream(
        $script:logPath,
        [System.IO.FileMode]::Append,
        [System.IO.FileAccess]::Write,
        [System.IO.FileShare]::Read
    )
    $script:writer = New-Object System.IO.StreamWriter($fs, $enc)
    $script:writer.AutoFlush = $false
    $script:currentDay = $day

    if ($newFile) {
        $script:writer.WriteLine("# bike serial log  port=$Port baud=$Baud  encoding=utf-8")
        $script:writer.WriteLine("# columns: wallclock<TAB>raw_line")
    }
    $script:writer.WriteLine("# --- session start $($Now.ToString('yyyy-MM-dd HH:mm:ss')) ---")
    $script:writer.Flush()
    Write-Host "[$(Get-Date -Format 'HH:mm:ss')] 写入 $($script:logPath)" -ForegroundColor Green
}

function Write-LogLine {
    param([string]$RawLine, [datetime]$Now)

    # 跨天自动切文件
    Open-LogForDay -Now $Now

    $ts = $Now.ToString("yyyy-MM-dd HH:mm:ss.fff")
    # 原始行里的控制字符保留，但去掉行尾 \r，避免文件里出现半行
    $clean = $RawLine.TrimEnd("`r", "`n")
    $script:writer.WriteLine("$ts`t$clean")
}

# ---- 串口连接 ----
function Open-Serial {
    param([string]$PortName, [int]$BaudRate)

    $sp = New-Object System.IO.Ports.SerialPort $PortName, $BaudRate,
                                                ([System.IO.Ports.Parity]::None), 8,
                                                ([System.IO.Ports.StopBits]::One)
    $sp.ReadTimeout  = 500     # 读超时 500ms，便于周期性检查与 flush
    $sp.WriteTimeout = 500
    $sp.DtrEnable    = $true
    $sp.Open()
    # 丢弃打开瞬间可能存在的半行残留
    Start-Sleep -Milliseconds 100
    try { $sp.DiscardInBuffer() } catch {}
    return $sp
}

# 注册 Ctrl+C：设置退出标志，让主循环正常走完 finally。
# 不这么做的话，pwsh 默认会挂起脚本进入调试提示（[DBG]:），
# 窗口卡住且 finally 不执行 —— 实测踩过。
$script:stopRequested = $false
try {
    [System.Console]::CancelKeyPress += [System.ConsoleCancelEventHandler]{
        param($sender, $e)
        $e.Cancel = $true            # 阻止默认终止，交给我们自己收尾
        $script:stopRequested = $true
    }
} catch {
    # 某些宿主（无控制台）不支持注册，忽略即可
}

# ---- 主循环 ----
$sp              = $null
$linesSinceFlush = 0
$lastFlush       = Get-Date
$startTime       = Get-Date

try {
    Open-LogForDay -Now (Get-Date)

    while (-not $script:stopRequested) {
        # 限时模式：到点后设置停止标志，正常走完 finally
        if ($DurationSeconds -gt 0 -and
            ((Get-Date) - $startTime).TotalSeconds -ge $DurationSeconds) {
            $script:stopRequested = $true
            break
        }
        # 确保串口可用；断开则自动重连
        if ($null -eq $sp -or -not $sp.IsOpen) {
            if ($null -ne $sp) { try { $sp.Dispose() } catch {} ; $sp = $null }
            try {
                $sp = Open-Serial -PortName $Port -BaudRate $Baud
                Write-Host "[$(Get-Date -Format 'HH:mm:ss')] 已连接 $Port" -ForegroundColor Green
            }
            catch {
                Write-Host "[$(Get-Date -Format 'HH:mm:ss')] 连接 $Port 失败，2 秒后重试: $($_.Exception.Message)" -ForegroundColor Yellow
                Start-Sleep -Seconds 2
                continue
            }
        }

        # 读一行
        try {
            $line = $sp.ReadLine()
            $now  = Get-Date
            Write-LogLine -RawLine $line -Now $now
            if (-not $Quiet) { Write-Host $line }
            # 每行立即 flush。数据率只有 1 Hz，磁盘开销可忽略，
            # 但能保证任何时刻被强杀也最多只丢最后一行。
            try { $script:writer.Flush() } catch {}
            $linesSinceFlush++
        }
        catch [System.TimeoutException] {
            # 正常：500ms 没数据。什么都不做，继续循环。
        }
        catch {
            # 串口断开 / I/O 错误
            Write-Host "[$(Get-Date -Format 'HH:mm:ss')] 串口异常，2 秒后重连: $($_.Exception.Message)" -ForegroundColor Yellow
            try { $sp.Close() } catch {}
            try { $sp.Dispose() } catch {}
            $sp = $null
            Start-Sleep -Seconds 2
            continue
        }

        # 定时 flush：每 10 行或每 1 秒
        $nowCheck = Get-Date
        if ($linesSinceFlush -ge 10 -or ($nowCheck - $lastFlush).TotalSeconds -ge 1.0) {
            try { $script:writer.Flush() } catch {}
            $linesSinceFlush = 0
            $lastFlush = $nowCheck
        }
    }
}
finally {
    # 干净收尾：flush + 关闭串口 + 关闭文件
    Write-Host ""
    Write-Host "[$(Get-Date -Format 'HH:mm:ss')] 正在停止，保存剩余数据..." -ForegroundColor Cyan
    if ($null -ne $script:writer) {
        try { $script:writer.Flush() } catch {}
        try { $script:writer.Dispose() } catch {}
    }
    if ($null -ne $sp) {
        try { $sp.Close() } catch {}
        try { $sp.Dispose() } catch {}
    }
    Write-Host "[$(Get-Date -Format 'HH:mm:ss')] 已停止。日志: $($script:logPath)" -ForegroundColor Cyan
}
