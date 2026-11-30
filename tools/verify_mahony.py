#!/usr/bin/env python3
"""扫描 Kp / Ki，找出"响应快"且"稳态稳"的组合。

评价指标：
  1. 阶跃响应：0° -> 30°，达到 95% 的时间（越小越快）
  2. 超调：超过目标值的百分比（有超调说明 Kp 过大）
  3. 静止抖动：静止时角度的标准差（越大越不稳定）
  4. 噪声敏感性：加速度计有噪声时输出的抖动
"""
import math
import random
D = math.degrees
R = math.radians


def q_norm(q):
    n = math.sqrt(sum(x*x for x in q)); return [x/n for x in q] if n > 1e-9 else [1.0, 0, 0, 0]
def q_mul(a, b):
    w1,x1,y1,z1 = a; w2,x2,y2,z2 = b
    return [w1*w2-x1*x2-y1*y2-z1*z2, w1*x2+x1*w2+y1*z2-z1*y2,
            w1*y2-x1*z2+y1*w2+z1*x2, w1*z2+x1*y2-y1*x2+z1*w2]
def q_conj(q): return [q[0], -q[1], -q[2], -q[3]]

def q_to_tilt(q):
    w, x, y, z = q
    r22 = 1.0 - 2.0*(x*x + y*y)
    return D(math.acos(max(-1.0, min(1.0, r22))))


def grav_unit(roll_t, pitch_t):
    def rx(v, a):
        a = R(a); cx, cy, cz = v
        return (cx, cy*math.cos(a)-cz*math.sin(a), cy*math.sin(a)+cz*math.cos(a))
    def ry(v, a):
        a = R(a); cx, cy, cz = v
        return (cx*math.cos(a)+cz*math.sin(a), cy, -cx*math.sin(a)+cz*math.cos(a))
    v = rx((0.0, 0.0, 1.0), -roll_t)
    v = ry(v, -pitch_t)
    n = math.sqrt(sum(c*c for c in v))
    return tuple(c/n for c in v)


def run(kp, ki, roll_target=30.0, dt=0.01, n=800, noise=0.0, seed=1):
    rng = random.Random(seed)
    q = [1.0, 0.0, 0.0, 0.0]
    integ = [0.0, 0.0, 0.0]
    ax, ay, az = grav_unit(roll_target, 0)

    series = []
    peak = 0.0
    t95 = None

    for i in range(n):
        # 加噪声（模拟加速度计噪声）
        nx = ax + rng.gauss(0, noise) if noise else ax
        ny = ay + rng.gauss(0, noise) if noise else ay
        nz = az + rng.gauss(0, noise) if noise else az
        nn = math.sqrt(nx*nx+ny*ny+nz*nz)
        nx, ny, nz = nx/nn, ny/nn, nz/nn

        w, x, y, z = q
        vx = 2*(x*z - w*y); vy = 2*(w*x + y*z); vz = w*w - x*x - y*y + z*z
        ex = ny*vz - nz*vy; ey = nz*vx - nx*vz; ez = nx*vy - ny*vx

        gx = kp*ex + integ[0]
        gy = kp*ey + integ[1]
        gz = kp*ez + integ[2]
        integ[0] += ki*ex*dt; integ[1] += ki*ey*dt; integ[2] += ki*ez*dt

        half = 0.5*dt
        dw = (-x*gx-y*gy-z*gz)*half; dx = (w*gx+y*gz-z*gy)*half
        dy = (w*gy-x*gz+z*gx)*half;  dz = (w*gz+x*gy-y*gx)*half
        q = q_norm([w+dw, x+dx, y+dy, z+dz])

        t = q_to_tilt(q)
        series.append(t)
        peak = max(peak, t)
        if t95 is None and t >= 0.95*roll_target:
            t95 = (i+1)*dt

    # 稳态抖动：最后 100 个样本的标准差
    tail = series[-100:]
    mean = sum(tail)/len(tail)
    std = math.sqrt(sum((v-mean)**2 for v in tail)/len(tail))

    overshoot = max(0.0, (peak - roll_target)/roll_target*100)
    return t95, overshoot, std, mean


print("=" * 82)
print("扫描 Kp：阶跃响应速度 vs 超调（无噪声）")
print("=" * 82)
print(f" {'Kp':>5s} {'95%用时':>9s} {'超调':>8s} {'稳态均值':>9s} {'稳态std':>9s}")
print(" " + "-" * 50)
for kp in [1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 15.0]:
    t95, ov, std, mean = run(kp, 0.02, noise=0.0)
    ts = f"{t95:.2f}s" if t95 else ">8s"
    print(f" {kp:5.1f} {ts:>9s} {ov:7.2f}% {mean:8.2f}° {std:8.4f}°")

print()
print("=" * 82)
print("扫描 Kp：有加速度计噪声（sigma=0.02 g，约 2% 噪声）时的抖动")
print("=" * 82)
print(f" {'Kp':>5s} {'稳态均值':>9s} {'稳态std':>9s} {'抖动评价':>12s}")
print(" " + "-" * 42)
for kp in [1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 15.0]:
    t95, ov, std, mean = run(kp, 0.02, noise=0.02)
    judge = "很好" if std < 0.15 else ("可接受" if std < 0.4 else "偏大")
    print(f" {kp:5.1f} {mean:8.2f}° {std:8.4f}° {judge:>12s}")

print()
print("=" * 82)
print("扫描 Ki（Kp 固定为推荐值）")
print("=" * 82)
for kp_pick in [3.0, 4.0, 6.0]:
    print(f"\n --- Kp={kp_pick} ---")
    print(f" {'Ki':>7s} {'95%用时':>9s} {'超调':>8s} {'噪声下std':>10s}")
    for ki in [0.0, 0.01, 0.02, 0.05, 0.1]:
        t95, ov, _, _ = run(kp_pick, ki, noise=0.0)
        _, _, std_n, _ = run(kp_pick, ki, noise=0.02)
        ts = f"{t95:.2f}s" if t95 else ">8s"
        print(f" {ki:7.2f} {ts:>9s} {ov:7.2f}% {std_n:9.4f}°")

print()
print("=" * 82)
print("结论")
print("=" * 82)
print("Kp 越大响应越快，但噪声放大也越厉害。选一个兼顾的值。")
