# tools — f103自行车 工程脚本

配合 `f103_bike` 主工程使用的辅助脚本。全部用 **PowerShell 7（pwsh）** 运行，
不要用系统自带的 Windows PowerShell 5.1。

| 脚本 | 用途 | 依赖 |
|---|---|---|
| `build.ps1` | Keil 命令行编译，按日志内容判定成败 | `D:\keil543\UV4\UV4.exe` |
| `flash.ps1` | ST-LINK_CLI 烧录 hex，烧完自动复位运行 | ST-LINK_CLI.exe + ST-Link 硬件 |
| `serial_logger.ps1` | **前台常驻**：持续把串口全部数据加时间戳落盘 | ST-Link 虚拟串口（COM6） |
| `verify_algorithms.py` | 在 PC 上验证测速/里程/倾角/回差算法 | Python 3（无第三方库） |
| `verify_mahony.py` | Mahony 参数扫描 / 姿态仿真 | Python 3 |

---

## serial_logger.ps1 — 串口全量日志服务

把 STM32 通过 COM6 发来的**每一行**原样保存，并加上毫秒级墙钟时间戳。

### 启动

```powershell
cd 工程\f103自行车
pwsh -NoProfile -File .\tools\serial_logger.ps1
```

终端会实时回显每行数据。停止：**按 Ctrl+C**（会正常 flush 收尾），或直接关窗口。

常用变体：

```powershell
# 不回显数据，只显示连接状态
pwsh -NoProfile -File .\tools\serial_logger.ps1 -Quiet

# 限时抓 10 分钟后自动停止（走正常收尾流程）
pwsh -NoProfile -File .\tools\serial_logger.ps1 -DurationSeconds 600

# 指定串口 / 波特率 / 日志目录
pwsh -NoProfile -File .\tools\serial_logger.ps1 -Port COM6 -Baud 115200 -LogDir D:\bike_logs
```

### 日志格式

按天分文件：`日志\bike_yyyy-MM-dd.log`，UTF-8 无 BOM，跨天自动切换，
同一天多次启动追加写并用 `# --- session start ---` 分隔。

每行格式为 `墙钟时间戳<TAB>原始行`：

```
# bike serial log  port=COM6 baud=115200  encoding=utf-8
# columns: wallclock<TAB>raw_line
# --- session start 2026-11-07 20:04:57 ---
2026-11-07 20:04:58.653    385062,0.00,0.0,0.2,0.0,-0.2,23.88,0,0,0,0,468
```

**保存全部行**，包括启动信息、CSV 表头、数据行、以及任何诊断/异常输出，
不做解析、不丢弃。用 Tab 分隔，导入 Python/Excel 时按 `\t` 分列即可。

### 健壮性

| 情况 | 行为 |
|---|---|
| 串口被拔 / 板子复位 | 自动每 2 秒重连，重连后的启动信息也会完整记录 |
| Ctrl+C | 走 `finally`，flush 后干净退出 |
| 直接关窗口 / 强杀 | 每行立即 flush，最多丢最后一行 |
| 跨天 | 自动切到新文件 |

### 注意事项

- 必须用 **pwsh（PowerShell 7）**，不要用 5.1。
- 启动前确认 COM6 没被其他程序（串口助手、Keil 调试器、另一个 logger）占用。
  若被占用，脚本会每 2 秒重试并打印提示。
- 若之前强杀过 logger 留下僵尸进程占着 COM6，可用下面命令清理：

```powershell
Get-CimInstance Win32_Process -Filter "Name='pwsh.exe'" |
  Where-Object { $_.CommandLine -match 'serial_logger\.ps1' -and $_.ProcessId -ne $PID } |
  ForEach-Object { Stop-Process -Id $_.ProcessId -Force }
```

---

## build.ps1

```powershell
.\tools\build.ps1              # 增量编译
.\tools\build.ps1 -Rebuild     # 全量重建
```

成功时输出：

```
=== RESULT: 0 Error(s), 0 Warning(s) ===
```

**为什么需要这个脚本**：`UV4.exe` 的退出码不可信——headless 构建成功后
常返回 `-1073741819`（`0xC0000005`），照退出码判断会误判为失败。
另外 UV4 偶发构建完不退出，脚本带 300 s 超时保护会强制结束进程。

脚本按日志末行的 `N Error(s), M Warning(s)` 判定，有错误时返回码 1。

---

## flash.ps1

```powershell
.\tools\flash.ps1              # 烧 MDK 输出的 hex，烧完自动复位运行
.\tools\flash.ps1 -Erase       # 先全片擦除再烧（换固件版本时用）
.\tools\flash.ps1 -NoRun       # 只烧不跑
.\tools\flash.ps1 -Hex 路径     # 烧别的 hex 文件
```

成功时输出 `Programming Complete` 与 `Verification...OK`。

**为什么不用 `UV4.exe -f`**：headless 模式下 ST-Link 连接失败时 UV4 会弹一个
**不可见的模态对话框**等用户点确定，进程挂住不返回。而且 `UV4 -f` 只做
Erase/Program/Verify，**不执行 Reset and Run**——烧完板上跑的还是旧镜像，
必须手动按 RST，反复调试时极易误判"改了没生效"。

`ST-LINK_CLI` 的 `-c` 语法（本机 3.6.0.0 + ST-Link V2-1 FW V2J48M35 实测）：

```
-c SWD UR                ← 本脚本用的写法，默认频率已是 4000 kHz，最少歧义
-c SWD Freq=4000 UR      ← 也可用
-c SWD SWCLK=4000 UR     ← 能用，但会打印 "SWCLK is obsolete. Use SWJCLK instead"
-c SWD SWJCLK=4000 UR    ← 不可用，报 "Unknown debug protocol or option!"
```

`UR` = connect under reset，目标板正在跑用户代码时也能稳定连上。

> 注意帮助文本（`-h`）里写的是 `SWCLK=`，但实测提示它已废弃；
> 而提示推荐的 `SWJCLK=` 反而不被接受。最稳妥的写法是**不指定频率**，
> 让它用默认的 4000 kHz。

烧录前确认 ST-Link 已插好：

```powershell
& 'C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe' -List
```

返回 `No ST-LINK detected!` 说明没插或驱动没装。

---

## verify_algorithms.py

```powershell
python .\tools\verify_algorithms.py
```

在 PC 上独立复算 C 代码里的算法，交叉验证数值正确性。**不需要硬件**。

覆盖内容：

1. 车轮周长换算（R=330 mm → 2.0735 m）
2. 速度公式在不同转速下的结果
3. 常见车速对应的单圈周期（用于核对停车阈值是否合理）
4. 抖动过滤的必要性（1 ms 间隔对应 7464 km/h 的假速度）
5. 倾角公式（水平→0、roll 30°→30、pitch 20°→20）
6. 倾斜角合并逻辑（取绝对值较大者）
7. 报警回差判定序列与死区行为

全部通过时退出码 0，有任何失败退出码 1。

**为什么要这个**：车轮半径换算、速度公式、报警回差这几处一旦算错，
板上跑起来只会看到一个"看起来合理"的错误数字，很难靠肉眼判断对错。
在 PC 上交叉验证能把这类问题挡在烧录之前。

---

## 常见问题

| 现象 | 原因与处置 |
|---|---|
| 编译报 `ARM-Compiler 'Default Compiler Version 5' which is not available` | `.uvprojx` 缺 `<pCCUsed>6240000::V6.24::ARMCLANG</pCCUsed>` 和 `<uAC6>1</uAC6>`，CubeMX 重新生成后要补回 |
| `flash.ps1` 提示找不到 hex | 先跑 `build.ps1` |
| `flash.ps1` 报未看到成功标志 | 查 ST-Link 四根线（SWDIO/SWCLK/GND/3V3）与目标板供电 |
| 串口无输出 | 确认 USB-TTL 的 RX 接 PA9、TX 接 PA10，波特率 115200 8N1 |
| 里程/速度明显偏大或偏小 | 车轮半径不对，改 `bike_config.h` 的 `BIKE_WHEEL_RADIUS_MM_DEFAULT` 或用调试器改 `g_bike_wheel_radius_mm` |
