# 实测数据 — 串口日志归档

2026-11-07 上板实测时通过 COM6（115200 8N1）采集的原始 CSV 日志。
每份对应一个验证场景，用于复核当时的结论。

CSV 列格式：

```
t_ms,kmh,m,deg,roll,pitch,temp_c,alarm,rev,glitch,per_us,ds_ok
```

各字段含义见 [../说明.md](../说明.md) §4.4。

---

## 有效数据（用于支撑结论）

| 文件 | 场景 | 结论 |
|---|---|---|
| `dwt_static.log` | 静止基线（改用 DWT 时基后） | 速度 0、里程 0、`rev=0`、`glitch=0`、无假脉冲 |
| `dwt_spin.log` | 匀速转动车轮（约 1 圈/秒） | 速度 13.0~14.3 km/h，周期 ≈500000 µs，`glitch` 恒 0，里程随圈数线性增长 |
| `mpu_tilt.log` | 直接倾斜 MPU6050 模块 | 角度 2.0°→17.9°→67.8°，超 30° 时 `alarm` 由 0 变 1 |
| `mpu_level.log` | 模块恢复水平 | `alarm` 回到 0，角度收敛到 0.3~1.3° |
| `temp2.log` | 温度读取 | `ds_ok` 每秒增长 1~2，温度按 0.0625°C 台阶变化 |
| `final_rest.log` | 最终版本静止基线 | 各项正常 |
| `final_check.log` | 最终版本（Checksum 0x00309894） | 全部正常 |

## 已删除的数据

以下几份采集于 **A3144 霍尔模块接线错误期间**，不能作为验证依据，已删除：

`base.log`、`shake.log`、`spin.log`、`spin2.log`、`spin3.log`、
`spin4.log`、`spin5.log`、`spin6.log`、`spin7.log`、`static2.log`、
`temp.log`、`tilt.log`、`ds_check.log`

接线错误期间的现象（供后来者识别同类故障）：静止时 `glitch` 就持续暴涨
到每秒两万多次（浮空引脚采集环境噪声），`rev` 被噪声顶到 30 圈/秒
（物理上不可能）。这类"数值大得离谱"的特征，通常指向**接线或上拉问题**，
而不是软件算法问题。

---

## 怎么重新采集

开发期用的采集脚本在 `.artifacts\2026-11-07_f103-bike\capture_serial.ps1`
（中间产物，可随时重建）。也可以直接用 PowerShell：

```powershell
$p = New-Object System.IO.Ports.SerialPort COM6,115200,None,8,one
$p.ReadTimeout = 1000
$p.Open(); $p.DiscardInBuffer()
$sw = [Diagnostics.Stopwatch]::StartNew()
while ($sw.ElapsedMilliseconds -lt 10000) {
    try { $p.ReadLine() } catch {}
}
$p.Close()
```

> 采集前先复位板子（`tools\flash.ps1` 带 `-Rst`，或手动按 RST），
> 因为复位后会打印车轮半径、阈值和传感器自检行，便于确认当前配置。


---

## 第五轮：长时间漂移定位与修复（2026-11-07）

用户报告：完全静止平放一小时，roll（CSV 的 `roll` 列）从 <1° 涨到 54°。

| 文件 | 场景 | 用途 |
|---|---|---|
| `drift_now.log` | 复位前抓 60 秒 | 测出漂移 **-268°/小时**，恒定速率单方向 |
| `diag_state.log` | 埋入诊断量后抓 60 秒 | 首次看到 `bias` 固定 3.778 dps、`int` 恒 0 |
| `diag_long.log` | 带诊断抓 5 分钟 | 确认 `bias` 全程不变、`raw` 在 3.71~3.82 波动、`amag`≈1.036 g |
| `bias_fix.log` | 修复后（门槛 2s）抓 5 分钟 | 稳态漂移降为 **0.0°/小时**，但启动有 1.1° 跳变 |
| `bias_fix2.log` | 最终版（门槛 5s）抓 5 分钟 | 启动瞬态消失，5 分钟 roll 恒定 **0.00°** |
| `clean_final.log` | 删除诊断代码后抓 45 秒 | 确认清理未破坏功能，日志恢复 12 列 |

`diag_*` 与 `bias_fix*` 里以 `D,` 开头的行是临时诊断输出，格式：

```
D,t_ms,biasX,biasY,biasZ,rawX,rawY,rawZ,intX,intY,intZ,trust,amag
```

诊断代码在定位完成后已从固件删除，最终版日志只有 12 列 CSV。

**根因**：陀螺零偏上电标定后固定不变，但 MPU6050 ZRO 随芯片自热温漂；
残余零偏 0.015 dps 一小时就累积 54°。
**修复**：连续静止 5 秒后用一阶低通在线重估零偏。
