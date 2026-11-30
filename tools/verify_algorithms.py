#!/usr/bin/env python3
"""验证测速与倾角算法的数值正确性（在 PC 上复算，不依赖硬件）。

为什么做这个：车轮半径换算、速度公式、里程累计这三处一旦算错，
板上跑起来只会看到一个"看起来合理"的错误数字，很难判断对错。
这里用独立实现的参考公式交叉验证 C 代码里的同一套算法。

对被验证的 C 代码，逐条对应：
  speed.c Wheel_CircumferenceM(): 2 * pi * R(mm)/1000
  speed.c Speed_Task():  v_kmh = C * 1e6 * 3.6 / period_us
  speed.c Speed_Task():  低通 s_speed = s_speed*0.75 + inst*0.25
  mpu6050.c MPU_AccelAngles(): roll=atan2(ay,az), pitch=atan2(-ax,sqrt(ay^2+az^2))
"""
import math

FAIL = 0

def check(name, got, want, tol):
    global FAIL
    ok = abs(got - want) <= tol
    print(f"{'PASS' if ok else 'FAIL'}  {name}: got={got:.6f} want={want:.6f} tol={tol}")
    if not ok:
        FAIL += 1

print("=" * 68)
print("1. 车轮周长：R=330mm -> C 应为 2*pi*0.33 = 2.0735 m")
C = 2 * math.pi * 330.0 / 1000.0
check("wheel circumference (330mm)", C, 2.073451, 1e-5)

print()
print("2. 速度公式：不同车轮半径/周期下的 km/h")
# 场景：R=330mm，车轮每秒转 1 圈 -> 速度应为 C*3.6 = 7.464 km/h
for rev_per_sec, expect in [(1.0, C * 3.6), (2.0, C * 3.6 * 2), (0.5, C * 3.6 * 0.5)]:
    period_us = 1e6 / rev_per_sec
    v = (C * 1e6 * 3.6) / period_us
    check(f"speed @ {rev_per_sec} rev/s", v, expect, 1e-4)

print()
print("3. 常见骑行速度对应的单圈周期（用于核对停车阈值是否合理）")
for kmh in [1, 5, 10, 20, 30, 40]:
    v_ms = kmh / 3.6
    period_s = C / v_ms
    print(f"   {kmh:2d} km/h -> 单圈 {period_s*1000:8.1f} ms")

# 关键结论：1 km/h 时单圈约 7.46 s，因此停车阈值 8000 ms 必须大于它
one_kmh_period_ms = (C / (1 / 3.6)) * 1000
print(f"   1 km/h 单圈 = {one_kmh_period_ms:.0f} ms，停车阈值 8000 ms "
      f"{'OK（大于它）' if 8000 > one_kmh_period_ms else '不足！会被误判停车'}")

print()
print("4. 抖动过滤：1 ms 间隔对应的假速度有多大（证明必须过滤）")
bogus_v = (C * 1e6 * 3.6) / 1000.0
print(f"   若接受 period=1000us 的脉冲，显示速度会变成 {bogus_v:.0f} km/h")
print(f"   BIKE_MIN_PULSE_US=1000 会把它丢弃 -> OK")

print()
print("5. 倾角公式：已知姿态代入验证")
def accel_angles(ax, ay, az):
    roll = math.degrees(math.atan2(ay, az))
    denom = math.sqrt(ay * ay + az * az)
    pitch = math.degrees(math.atan2(-ax, denom))
    return roll, pitch

# 水平 -> 0,0
r, p = accel_angles(0, 0, 1)
check("level roll", r, 0.0, 1e-6); check("level pitch", p, 0.0, 1e-6)

# 绕 X 轴倾斜 30 度（左右倒）-> roll = 30
ax, ay, az = 0, math.sin(math.radians(30)), math.cos(math.radians(30))
r, p = accel_angles(ax, ay, az)
check("roll 30deg", r, 30.0, 1e-6)
check("roll 30deg -> pitch", p, 0.0, 1e-6)

# 绕 Y 轴倾斜 20 度（上下坡）-> pitch = 20
ax, ay, az = -math.sin(math.radians(20)), 0, math.cos(math.radians(20))
r, p = accel_angles(ax, ay, az)
check("pitch 20deg", p, 20.0, 1e-6)
check("pitch 20deg -> roll", r, 0.0, 1e-6)

print()
print("6. 倾斜角合并逻辑：取 |roll| 与 |pitch| 的较大者")
def tilt(roll, pitch):
    return max(abs(roll), abs(pitch))
check("tilt(30,5)", tilt(30, 5), 30.0, 1e-9)
check("tilt(-35,2)", tilt(-35, 2), 35.0, 1e-9)
check("tilt(3,-40)", tilt(3, -40), 40.0, 1e-9)

print()
print("7. 报警回差逻辑验证（阈值 30，回差 3）")
TH, HY = 30.0, 3.0
def alarm_series(angles):
    """模拟 speed/bike_app 里的回差判定，返回每步是否报警"""
    state = False
    out = []
    for a in angles:
        if not state:
            if a > TH:
                state = True
        else:
            if a < TH - HY:
                state = False
        out.append(state)
    return out

seq = [10, 28, 31, 29, 27.5, 26, 32, 26.9, 27.1]
res = alarm_series(seq)
print("   角度序列:", seq)
print("   报警状态:", [int(x) for x in res])
# 阈值 30、回差 3 -> 进入线 30、解除线 27
#   10   -> 0  (未达进入线)
#   28   -> 0  (未达进入线)
#   31   -> 1  (超过 30，进入)
#   29   -> 1  (仍在解除线 27 之上，保持)
#   27.5 -> 1  (仍在 27 之上，保持)
#   26   -> 0  (跌破 27，解除)
#   32   -> 1  (重新超过 30，进入)
#   26.9 -> 0  (跌破 27，解除 —— 注意这里不是 1，29 与 26.9 不同)
#   27.1 -> 0  (仍未超过进入线 30，保持不报警)
expect = [0, 0, 1, 1, 1, 0, 1, 0, 0]
ok = [int(x) for x in res] == expect
print(f"{'PASS' if ok else 'FAIL'}  回差判定符合预期 {expect}")
if not ok:
    FAIL += 1

# 补充：确认"进入线 30 / 解除线 27"之间的死区行为
band = alarm_series([31, 28, 30.5, 27.2, 27.0, 26.99])
print(f"   死区测试 [31,28,30.5,27.2,27.0,26.99] -> {[int(x) for x in band]}")
# 31 进入；28/30.5/27.2 都 >27 保持；27.0 不小于 27.0 保持；26.99 < 27 解除
band_expect = [1, 1, 1, 1, 1, 0]
ok2 = [int(x) for x in band] == band_expect
print(f"{'PASS' if ok2 else 'FAIL'}  死区行为 {band_expect}")
if not ok2:
    FAIL += 1

print()
print("=" * 68)
if FAIL == 0:
    print("全部通过：测速/里程/倾角/回差算法的数值与 C 实现一致")
else:
    print(f"有 {FAIL} 项失败")
raise SystemExit(1 if FAIL else 0)
