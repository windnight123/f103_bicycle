/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   MPU6050 姿态解算 —— Mahony 四元数滤波
  *
  * 本文件替换了早期的"欧拉角互补滤波"版本，原因见 mpu6050.h 头部说明。
  ******************************************************************************
  */
#include "mpu6050.h"
#include "main.h"
#include "soft_i2c.h"
#include "bike_app.h"
#include "bike_config.h"
#include "fault_inject.h"
#include "FreeRTOS.h"
#include "task.h"
#include "attitude_time.h"
#include <math.h>


/*==============================================================================
 * 寄存器地址
 *============================================================================*/
#define MPU_REG_SMPLRT_DIV      0x19U
#define MPU_REG_CONFIG          0x1AU
#define MPU_REG_GYRO_CONFIG     0x1BU
#define MPU_REG_ACCEL_CONFIG    0x1CU
#define MPU_REG_ACCEL_XOUT_H    0x3BU
#define MPU_REG_PWR_MGMT_1      0x6BU
#define MPU_REG_WHO_AM_I        0x75U

/* WHO_AM_I 可能出现三种值：MPU6050(0x68)、MPU6500(0x70)、MPU9250(0x71)
   后两者带同一套寄存器和同样的初始化流程，市面上大量"MPU6050"模块
   实际用的是这两种 die，只认 0x68 会导致自检失败。 */
#define MPU_ID_6050             0x68U
#define MPU_ID_6500             0x70U
#define MPU_ID_9250             0x71U

/* 采样率 1 kHz / (1 + SMPLRT_DIV)。
   取 9 -> 100 Hz，配合 10 ms 的主循环节拍，与滤波器设计一致。 */
#define MPU_SMPLRT_DIV_VALUE    0x09U
/* DLPF_CFG = 3：加速度 44 Hz / 陀螺 42 Hz 带宽。
   带宽要高于采样率的一半（100 Hz 采样 -> 50 Hz 奈奎斯特），
   44 Hz 接近但可接受；再高会引入车轮振动噪声。 */
#define MPU_CONFIG_DLPF         0x03U
/* 陀螺量程 ±500 dps：自行车摔倒瞬间角速度可能较大，±250 容易饱和 */
#define MPU_GYRO_FS_500         0x08U
/* 加速度 ±4 g：骑行颠簸冲击可能超过 2 g */
#define MPU_ACCEL_FS_4          0x08U

/* 换算系数 */
#define MPU_ACCEL_LSB_PER_G     8192.0f   /* ±4 g  -> 8192 LSB/g */
#define MPU_GYRO_LSB_PER_DPS    65.5f     /* ±500 dps -> 65.5 LSB/(deg/s) */

/* I2C 访问超时（毫秒）。
   原值 50 ms 远大于姿态任务 10 ms 的周期：一旦 I2C 超时，
   MPU_Update 单轮耗时可达 70 ms（互斥锁 20 + I2C 50），
   姿态任务就再也追不回节拍，变成满速空转，
   把低优先级任务（显示/报警/日志）全部饿死。
   实测表现：运行十几分钟后串口与屏幕同时冻结、无任何异常输出，
   且任务看门狗显示 attitude 心跳正常而 display/alarm/log 全部停摆。
   正常读取在 400 kHz 下仅需 0.4 ms，10 ms 已是 25 倍余量；
   真出总线故障时也能在一帧内失败返回，不拖垮调度。 */
#define MPU_I2C_TIMEOUT_MS      10U
#define MPU_MUTEX_TIMEOUT_MS    5U

#define DEG2RAD                 0.017453292519943295f
#define RAD2DEG                 57.29577951308232f

/*==============================================================================
 * Kp（比例增益）：决定"多快相信加速度计"。
 *   物理意义：角度误差 1 rad 时，给角速度加 Kp rad/s 的修正。
 *   取值越大收敛越快，但加速度计噪声被放大的程度也越大。
 *
 *   实测扫描（仿真，阶跃 0->30 度，dt=10ms）：
 *     Kp    到 95% 用时   超调     有 2% 加速度噪声时的角度抖动
 *     2.0     1.46 s     0.5%      0.060 度
 *     4.0     0.74 s     0.1%      0.117 度
 *     6.0     0.49 s     0.1%      0.161 度   <- 采用
 *     10.0    0.29 s     0.0%      0.224 度
 *
 *   选 6.0：比最初的 2.0 快 3 倍，抖动 0.161 度远小于显示分辨率（0.1 度），
 *   是"跟手"与"稳定"的平衡点。
 *   作为对比，早期欧拉角互补滤波（alpha=0.98, 20ms）达到 95% 要 2.98 s。
 *
 * Ki（积分增益）：消除陀螺零偏的残余误差。
 *   太小则零漂残留，太大则低频振荡并引入超调。
 *   扫描结果：Kp=6 时 Ki 从 0 到 0.1，95% 用时几乎不变（0.49 s），
 *   但超调随 Ki 增大（Ki=0.1 约 0.6%）。取 0.02：抑制零漂且不引入可见超调。
 *============================================================================*/
#define MAHONY_KP               6.0f
#define MAHONY_KI               0.02f

/* 抗积分饱和：角速度超过这个值（dps）就认为"正在转动"，冻结积分。
 * 自行车正常骑行时转向角速度约 10~50 dps，摔倒翻滚可达 200 dps。
 * 取 5 dps：低于它视为"基本静止"，允许积分吸收零偏。 */
#define MAHONY_INTEG_FREEZE_DPS  5.0f

/* 积分项上限（dps）。零偏通常 < 20 dps，限幅 10 dps 足够补偿，
 * 同时防止异常情况下积分项无限增长把姿态锁死。 */
#define MAHONY_INTEG_MAX_DPS     10.0f

/*==============================================================================
 * 静止时在线重估陀螺零偏
 *
 * 为什么需要：MPU6050 的 ZRO 随芯片自热漂移，上电标定的零偏只在冷态成立。
 * 残余零偏 0.015 dps 一小时就累积 54 度（0.015 × 3600），必须持续跟踪。
 * Ki 积分项对此贡献不足（实测恒接近 0），故改用显式一阶低通。
 *
 * 做法：连续静止 5 秒后，bias += (raw - bias) × dt/(tau+dt)，tau = 3 s。
 *   门槛 5 秒是为了让上电姿态先稳定；2 秒门槛会有约 1 度启动跳变。
 *
 * 静止判据（同时满足）：
 *   1. 合加速度模长 0.90~1.10 g（无运动加速度）
 *   2. 去零偏后角速度三轴模长 < 2 dps（姿态几乎不变）
 *   3. 连续满足 5 秒
 *
 * 效果：静止 1 小时漂移从 +73 度降到 +0.1 度（仿真，参数取自实测）。
 *============================================================================*/
#define BIAS_TRACK_TAU_S         3.0f
#define BIAS_TRACK_HOLD_S        5.0f
#define BIAS_STILL_GYRO_DPS      2.0f
#define BIAS_STILL_ACC_LOW       0.90f
#define BIAS_STILL_ACC_HIGH      1.10f

/* 加速度计的信任门限（单位 g）。
   骑行颠簸时加速度计会测到远超 1 g 的合成加速度，
   此时它的方向不再等于重力方向，继续用它修正会把姿态拉歪。
   做法：只对模长接近 1 g 的样本做修正，偏差大就临时把增益降下来。

   ACC_TRUST_LOW  ~ 0.75 g 以下不信任
   ACC_TRUST_HIGH ~ 1.25 g 以上不信任 */
#define ACC_TRUST_LOW           0.75f
#define ACC_TRUST_HIGH          1.25f

/*==============================================================================
 * 状态
 *============================================================================*/
static uint8_t  s_addr;              /* 已探测到的 8 位 I2C 地址 */
static volatile uint8_t  s_present;
static volatile uint8_t  s_calibrated;
static volatile uint8_t  s_calibrating;   /* 1 = 标定进行中（SensorTask 需让出 I2C1） */
/* 在线零偏跟踪的状态：连续静止时长（秒）。
   转动时立即清零，静止时累加。 */
static float    s_still_time_s;

/* 姿态四元数：把"车体系"旋转到"传感器系"（body -> sensor）。
   用 q 表示当前估计的姿态，q_ref 表示标定时的零位。 */
static float    s_q[4];              /* w, x, y, z */
static float    s_q_ref[4];
/* 零位重力方向（传感器系，归一化）。
   用于计算“纯加速度计倾角”——它是绝对参考，与陀螺积分完全无关，
   可用来区分“模块真的歪了”与“陀螺积分漂了”。 */
static float    s_g_ref[3];

/* 诊断：纯加速度计解算的倾角（度）。与融合值 deg 对比即可判断来源。 */
volatile float  g_acc_tilt_deg;

/* 陀螺零偏（dps） */
static float    s_gyro_bias[3];

/* Mahony 积分项（rad/s），累积零偏修正 */
static float    s_integral[3];

/* 输出角度（相对零位） */
/* roll/pitch/tilt 只通过 MPU_Get*Deg() 对外暴露。读取方每次都跨函数调用，
   编译器无法把它们缓存到循环外，因此这里不需要 volatile
   （加了反而会因为 &s_roll_deg 传给 float* 参数触发 -Wcast-qual）。 */
static float    s_roll_deg;
static float    s_pitch_deg;
static float    s_tilt_deg;


/**
 * 从四元数取"倾角"（度）—— 车身竖直轴与重力方向的夹角。
 *
 * 用旋转矩阵的 R[2][2]：它是"车体 Z 轴在世界 Z 轴上的投影"，即 cos(theta)。
 *   R[2][2] = 1 - 2(x² + y²)
 *   theta   = acos(R[2][2])
 *
 * 为什么不用 max(|roll|, |pitch|)
 * -------------------------------
 * max(|roll|,|pitch|) 会**系统性低估**倾角。仿真数据：
 *     roll=20°, pitch=15° -> 真实倾角 24.81°，max 法只给 20°（低估 4.8°）
 *     roll=21°, pitch=21° -> 真实倾角 29.36°，max 法只给 21°（低估 8.4°）
 * 原因是两者都非零时，重力偏离竖直的角度大于任一欧拉角分量。
 * 对报警功能来说这是危险的欠报警：车已经倾斜 29° 该报警了，
 * 显示却只有 21°，离 30° 阈值还差得远。
 *
 * acos 方案没有这个近似，且与"绕竖直轴旋转"无关，
 * 因此也不受传感器绕重力轴装歪的影响（仿真验证误差 < 0.0001°）。
 */
static float Quat_ToTilt(const float q[4])
{
    float x = q[1];
    float y = q[2];
    float r22 = 1.0f - 2.0f * (x * x + y * y);

    if (r22 > 1.0f)  { r22 = 1.0f; }
    if (r22 < -1.0f) { r22 = -1.0f; }
    return acosf(r22) * RAD2DEG;
}

static uint32_t s_last_update_ms;
static uint8_t  s_have_last_ms;

static mpu_result_t s_last_result = MPU_ERR_ID;
static volatile uint32_t s_sample_count;
/* MPU6050 独占的软件 I2C 总线。
   复用原来的硬件 I2C1 引脚（PB6=SCL, PB7=SDA），所以**不需要重新接线**；
   换软件 I2C 的原因见 soft_i2c.h 头部：硬件 I2C1 实测出现过
   重复起始后 SCL 中途停摆 710 ms 的勘误故障（30 分钟 19 次）。 */
static const SoftI2C_Bus s_mpu_bus =
{
    GPIOB, GPIO_PIN_6,   /* SCL = PB6（原 I2C1_SCL） */
    GPIOB, GPIO_PIN_7    /* SDA = PB7（原 I2C1_SDA） */
};

/* 供上层做总线健康检查与恢复（bike_app.c 的 SensorTask 用） */
uint8_t MPU_BusIsFree(void)  { return SoftI2C_IsFree(&s_mpu_bus); }
uint8_t MPU_BusRecover(void) { return SoftI2C_Recover(&s_mpu_bus); }

/*==============================================================================
 * 底层 I2C
 *============================================================================*/
static mpu_result_t MPU_WriteReg(uint8_t reg, uint8_t val)
{
    /* 软件 I2C：帧 = [寄存器地址][数据] */
    uint8_t buf[2];
    buf[0] = reg;
    buf[1] = val;

    return (SoftI2C_WriteBus(&s_mpu_bus, s_addr, buf, 2U) != 0U)
           ? MPU_OK : MPU_ERR_BUS;
}

static mpu_result_t MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    /* 软件 I2C：先写寄存器地址，再重复起始读 N 字节
       （相当于 HAL_I2C_Mem_Read 的寄存器读语义） */
    uint8_t regaddr = reg;

    return (SoftI2C_WriteReadBus(&s_mpu_bus, s_addr, &regaddr, 1U, buf, len) != 0U)
           ? MPU_OK : MPU_ERR_BUS;
}

/** 读一次 14 字节原始数据（加速度 6 + 温度 2 + 陀螺 6），全部大端。 */
static mpu_result_t MPU_ReadRaw(int16_t acc[3], int16_t gyr[3])
{
    uint8_t buf[14];
    mpu_result_t r = MPU_ReadRegs(MPU_REG_ACCEL_XOUT_H, buf, sizeof(buf));
    if (r != MPU_OK)
    {
        return r;
    }

    acc[0] = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    acc[1] = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    acc[2] = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    /* buf[6..7] 温度，本系统温度用 DS18B20，跳过 */
    gyr[0] = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    gyr[1] = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    gyr[2] = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    return MPU_OK;
}

/*==============================================================================
 * 四元数工具
 *============================================================================*/

/** 归一化四元数（就地）。 */
static void Quat_Normalize(float q[4])
{
    float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (n < 1e-6f)
    {
        /* 数值退化：恢复成单位四元数，避免后续全变 0 */
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
        return;
    }
    float inv = 1.0f / n;
    q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
}

/** 四元数乘法 r = a ⊗ b。 */
static void Quat_Mul(const float a[4], const float b[4], float r[4])
{
    float w1 = a[0], x1 = a[1], y1 = a[2], z1 = a[3];
    float w2 = b[0], x2 = b[1], y2 = b[2], z2 = b[3];

    r[0] = w1*w2 - x1*x2 - y1*y2 - z1*z2;
    r[1] = w1*x2 + x1*w2 + y1*z2 - z1*y2;
    r[2] = w1*y2 - x1*z2 + y1*w2 + z1*x2;
    r[3] = w1*z2 + x1*y2 - y1*x2 + z1*w2;
}

/** 共轭（单位四元数的逆）。 */
static void Quat_Conj(const float q[4], float r[4])
{
    r[0] =  q[0];
    r[1] = -q[1];
    r[2] = -q[2];
    r[3] = -q[3];
}

/**
 * 用"当前重力方向"直接构造姿态四元数：求 q 使 q * (0,0,1) = 实测重力方向。
 *
 * 为什么需要它（竖装场景的决定性作用）
 * ------------------------------------
 * 若标定从单位四元数（=无旋转）开始，当传感器**竖装**时，
 * 真实姿态离单位四元数有 90°，Mahony 要慢慢转过去。
 * 仿真：竖装时从单位四元数出发，跑 1 s 后重力方向残差仍有十几度，
 * 标定出的 q_ref 就是偏的，整个系统的零位跟着偏。
 *
 * 用首帧加速度直接构造 q，可以**立刻**落在真实姿态附近（残差 0.0000 度），
 * 之后 Mahony 只需微调。这是竖装能可靠工作的前提。
 *
 * 数学：两向量间的最短弧旋转。
 *   axis = a x b,  w = 1 + a.d,  归一化即得四元数。
 * 当 a 与 b 反向（点积约 -1）时退化，取绕 X 轴转 180 度。
 */
static void Quat_FromGravity(const float g[3], float q[4])
{
    /* 参考向量 (0,0,1) 与实测重力的夹角旋转 */
    float dot = g[2];                 /* (0,0,1) . g = g[2] */

    if (dot < -0.9999f)
    {
        /* 重力几乎与 +Z 反向：绕 X 轴转 180 度 */
        q[0] = 0.0f; q[1] = 1.0f; q[2] = 0.0f; q[3] = 0.0f;
        return;
    }

    /* 叉积 (0,0,1) x g = (-g[1], g[0], 0) */
    q[0] = 1.0f + dot;
    q[1] = -g[1];
    q[2] =  g[0];
    q[3] =  0.0f;
    Quat_Normalize(q);
}

/**
 * 从四元数反算 roll / pitch（度）。
 *
 * 标准 ZYX 欧拉角分解（Tait-Bryan）：
 *   roll  = atan2(2(wx + yz), 1 - 2(x² + y²))
 *   pitch = asin (2(wy - zx))
 * 为数值稳定，pitch 用 asin 的自变量做限幅到 [-1, 1]。
 *
 * 这是从**旋转矩阵元素**直接读欧拉角，而不是像旧代码那样
 * 分别用 atan2(ay,az) 和 atan2(-ax,...) 各算一个
 * —— 后者在姿态非平凡时会互相耦合失真。
 */
static void Quat_ToRollPitch(const float q[4], float *roll_deg, float *pitch_deg)
{
    float w = q[0], x = q[1], y = q[2], z = q[3];

    float t0 = 2.0f * (w * x + y * z);
    float t1 = 1.0f - 2.0f * (x * x + y * y);
    *roll_deg = atan2f(t0, t1) * RAD2DEG;

    float s = 2.0f * (w * y - z * x);
    if (s > 1.0f)  { s = 1.0f; }
    if (s < -1.0f) { s = -1.0f; }
    *pitch_deg = asinf(s) * RAD2DEG;
}

/*==============================================================================
 * 由"参考零位"更新对外输出的角度
 *
 * 核心：q_rel = conj(q_ref) ⊗ q
 *   q      : 当前姿态（传感器系下的朝向）
 *   q_ref  : 标定时记录的零位姿态
 *   q_rel  : 相对零位的纯旋转
 * 然后从 q_rel 反算 roll/pitch。
 *
 * 这是旋转群的正确运算：无论传感器在车架上怎么装歪，
 * "相对零位的姿态变化"都能被正确还原。
 * 旧代码用欧拉角线性相减，只在装歪很小时近似成立。
 *============================================================================*/
static void Quat_UpdateAngles(void)
{
    float qc[4], qrel[4];
    Quat_Conj(s_q_ref, qc);
    Quat_Mul(qc, s_q, qrel);
    Quat_Normalize(qrel);

    Quat_ToRollPitch(qrel, &s_roll_deg, &s_pitch_deg);
    s_tilt_deg = Quat_ToTilt(qrel);
}

/*==============================================================================
 * Mahony 姿态更新
 *
 * 输入：归一化的加速度向量 (ax,ay,az)（单位 g）、去零偏后的角速度 (gx,gy,gz)（rad/s）
 * 输出：更新后的 s_q
 *============================================================================*/
static void Mahony_Update(float ax, float ay, float az, float amag,
                          float gx, float gy, float gz,
                          float dt)
{
    /* ---- 1. 当前姿态估计出的"重力方向"（在传感器系下） ----
       四元数对应的旋转矩阵第三列（把 body 的 +Z 转到 sensor 系），
       因为重力在车体系是 (0,0,1)。 */
    float w = s_q[0], x = s_q[1], y = s_q[2], z = s_q[3];

    float vx = 2.0f * (x * z - w * y);
    float vy = 2.0f * (w * x + y * z);
    float vz = w * w - x * x - y * y + z * z;

    /* ---- 2. 叉积求误差 ----
       err = a × v  （实测方向 叉乘 估计方向）

       ⚠ 叉积的顺序决定修正方向，写反了滤波器会发散而不是收敛。
       实际验证过四种组合（v×a 配 +Kp、v×a 配 -Kp、a×v 配 +Kp、a×v 配 -Kp），
       只有 [a×v, +Kp] 与 [v×a, -Kp] 能收敛，另两种会让角度冲向 ±180°。
       这里用 a×v 配 +Kp，与下面"角速度积分四元数"的方向约定一致。

       叉积的模 = sin(夹角) ≈ 夹角（小角度时），方向 = 修正轴。 */
    float ex = (ay * vz - az * vy);
    float ey = (az * vx - ax * vz);
    float ez = (ax * vy - ay * vx);

    /* ---- 3. 加速度可信度加权 ----
       合成加速度偏离 1 g 越多，说明越可能是运动加速度而非重力，
       此时关闭修正，防止剧烈运动时把姿态拉歪。

       ⚠ amag 必须由调用者传【归一化之前】的模长。
       早期这里自己算 sqrt(ax²+ay²+az²)，但传进来的 ax/ay/az 已经
       归一化过，模长恒为 1.0，这个门限从来没生效过。
       后果是骑行颠簸时加速度计方向不等于重力，却仍被全力采信，
       姿态会被拉歪，表现为"转动后回正不回来"。 */
    float trust = 1.0f;
    if (amag < ACC_TRUST_LOW)
    {
        trust = 0.0f;
    }
    else if (amag > ACC_TRUST_HIGH)
    {
        trust = 0.0f;
    }

    if (trust > 0.0f)
    {
        /* ---- 4. PI 修正 ---- */
        gx += MAHONY_KP * ex;
        gy += MAHONY_KP * ey;
        gz += MAHONY_KP * ez;

        /* 积分项：消除陀螺零偏的残余（慢速长期修正）。
         *
         * ⚠ 必须做抗积分饱和（anti-windup）：
         * 转动时叉积 err 会瞬时变大（陀螺积分与加速度计方向暂时不一致），
         * 若这段时间照常积分，Ki*err*dt 会把大量"运动误差"永久累积进
         * s_integral，转动结束后它继续推动姿态，导致"转动回正后停在
         * 偏掉的角度、很久不恢复"。
         *
         * 实测证据：转动到 85 度再回正，从 0.8 度变成 4.1 度，
         * 且此后 62 秒纹丝不动（说明被积分项锁死了）。
         *
         * 做法：角速度明显不为零（正在转动）时冻结积分，只保留比例项。
         * 静止时才允许积分慢慢吸收零偏。 */
        float rot_rate2 = gx*gx + gy*gy + gz*gz;       /* (rad/s)^2 */
        float spin_thresh = MAHONY_INTEG_FREEZE_DPS * DEG2RAD;
        if (rot_rate2 < (spin_thresh * spin_thresh))
        {
            s_integral[0] += MAHONY_KI * ex * dt;
            s_integral[1] += MAHONY_KI * ey * dt;
            s_integral[2] += MAHONY_KI * ez * dt;

            /* 再对积分项本身限幅，防止长时间单方向偏差把它推到很大 */
            for (uint8_t k = 0U; k < 3U; k++)
            {
                if (s_integral[k] >  MAHONY_INTEG_MAX_DPS * DEG2RAD)
                {
                    s_integral[k] =  MAHONY_INTEG_MAX_DPS * DEG2RAD;
                }
                if (s_integral[k] < -MAHONY_INTEG_MAX_DPS * DEG2RAD)
                {
                    s_integral[k] = -MAHONY_INTEG_MAX_DPS * DEG2RAD;
                }
            }

            gx += s_integral[0];
            gy += s_integral[1];
            gz += s_integral[2];
        }
    }

    /* ---- 5. 用修正后的角速度积分四元数 ----
       q_dot = 0.5 * q ⊗ (0, gx, gy, gz)
       一阶欧拉积分：q += q_dot * dt */
    float half_dt = 0.5f * dt;
    float qw = s_q[0], qx = s_q[1], qy = s_q[2], qz = s_q[3];

    float dw = (-qx * gx - qy * gy - qz * gz) * half_dt;
    float dx = ( qw * gx + qy * gz - qz * gy) * half_dt;
    float dy = ( qw * gy - qx * gz + qz * gx) * half_dt;
    float dz = ( qw * gz + qx * gy - qy * gx) * half_dt;

    s_q[0] = qw + dw;
    s_q[1] = qx + dx;
    s_q[2] = qy + dy;
    s_q[3] = qz + dz;

    Quat_Normalize(s_q);
}

/*==============================================================================
 * 初始化
 *============================================================================*/
uint8_t MPU_IsPresent(void)
{
    return s_present;
}


static void MPU_DelayMs(uint32_t ms);

/* 硬件层初始化：探测地址 + 唤醒 + 写配置寄存器。
   只负责让芯片能通信用，**不碰任何姿态状态**（零偏/四元数/参考零位）。
   上电初始化与掉线重连都调它，区别只在调用方事后是否复位姿态状态。 */
static mpu_result_t MPU_HwInit(void)
{
    /* 先把 PB6/PB7 从"硬件 I2C1 复用"改成软件 I2C 需要的开漏 GPIO */
    SoftI2C_InitBus(&s_mpu_bus);

    /* ---- 1. 探测两个可能的地址 ---- */
    const uint8_t candidates[2] = { 0x68U << 1, 0x69U << 1 };
    uint8_t found = 0U;

    for (uint8_t i = 0U; i < 2U; i++)
    {
        s_addr = candidates[i];
        if (SoftI2C_ProbeBus(&s_mpu_bus, s_addr) != 0U)
        {
            uint8_t who = 0U;
            if ((MPU_ReadRegs(MPU_REG_WHO_AM_I, &who, 1U) == MPU_OK) &&
                ((who == MPU_ID_6050) || (who == MPU_ID_6500) || (who == MPU_ID_9250)))
            {
                found = 1U;
                break;
            }
        }
    }

    if (found == 0U)
    {
        /* 探测失败常见原因是总线卡在 BUSY（从机把 SDA 拉低不放）。
           先做一次总线恢复再重试，否则会永远失败、无法自愈。 */
        if (SoftI2C_Recover(&s_mpu_bus) != 0U)
        {
            for (uint8_t i = 0U; i < 2U; i++)
            {
                s_addr = candidates[i];
                if (SoftI2C_ProbeBus(&s_mpu_bus, s_addr) != 0U)
                {
                    uint8_t who = 0U;
                    if ((MPU_ReadRegs(MPU_REG_WHO_AM_I, &who, 1U) == MPU_OK) &&
                        ((who == MPU_ID_6050) || (who == MPU_ID_6500) || (who == MPU_ID_9250)))
                    {
                        found = 1U;
                        break;
                    }
                }
            }
        }
    }

    if (found == 0U)
    {
        s_present     = 0U;
        s_last_result = MPU_ERR_ID;
        return MPU_ERR_ID;
    }

    /* ---- 2. 唤醒并配置 ---- */
    if (MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x01U) != MPU_OK) { s_last_result = MPU_ERR_BUS; return MPU_ERR_BUS; }
    MPU_DelayMs(50U);   /* 等时钟稳定，数据手册要求 */

    /* 四个配置寄存器依次写入，任一失败即返回 */
    {
        static const struct { uint8_t reg; uint8_t val; } cfg[] = {
            { MPU_REG_SMPLRT_DIV,   MPU_SMPLRT_DIV_VALUE },
            { MPU_REG_CONFIG,       MPU_CONFIG_DLPF      },
            { MPU_REG_GYRO_CONFIG,  MPU_GYRO_FS_500      },
            { MPU_REG_ACCEL_CONFIG, MPU_ACCEL_FS_4       },
        };
        for (uint8_t i = 0U; i < (uint8_t)(sizeof(cfg) / sizeof(cfg[0])); i++)
        {
            if (MPU_WriteReg(cfg[i].reg, cfg[i].val) != MPU_OK)
            {
                s_last_result = MPU_ERR_BUS;
                return MPU_ERR_BUS;
            }
        }
    }

    MPU_DelayMs(20U);

    /* ---- 3. 标记器件在位 ---- */
    s_present     = 1U;
    s_last_result = MPU_OK;
    return MPU_OK;
}

/* 复位全部姿态状态（仅上电初始化用）。
   重连时**不能**调它：那会把标定好的零偏与参考零位一起清掉。 */
/**
 * @brief 毫秒级延时：调度器已启动时让出 CPU，否则忙等。
 *
 * 标定原本全用 HAL_Delay 忙等（8 s 热平衡 + 3×2 s 采样 ≈ 15 s）。
 * 一旦标定被移到任务里运行，忙等会把同/低优先级的 OLED 任务饿死。
 * 这里按调度器状态分流：跑起来之后用 vTaskDelay，bring-up 阶段仍用 HAL_Delay。
 */
static void MPU_DelayMs(uint32_t ms)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
    else
    {
        HAL_Delay(ms);
    }
}

static void MPU_ResetAttitude(void)
{
    s_calibrated   = 0U;
    s_roll_deg     = 0.0f;
    s_pitch_deg    = 0.0f;
    s_have_last_ms = 0U;
    s_sample_count = 0U;
    s_still_time_s = 0.0f;

    s_gyro_bias[0] = 0.0f;
    s_gyro_bias[1] = 0.0f;
    s_gyro_bias[2] = 0.0f;
    s_integral[0]  = 0.0f;
    s_integral[1]  = 0.0f;
    s_integral[2]  = 0.0f;

    /* 单位四元数 = 无旋转。标定前它就是当前姿态的初始估计。 */
    s_q[0] = 1.0f; s_q[1] = 0.0f; s_q[2] = 0.0f; s_q[3] = 0.0f;
    s_q_ref[0] = 1.0f; s_q_ref[1] = 0.0f; s_q_ref[2] = 0.0f; s_q_ref[3] = 0.0f;
}

mpu_result_t MPU_Init(void)
{
    mpu_result_t r = MPU_HwInit();
    if (r == MPU_OK)
    {
        MPU_ResetAttitude();
    }
    return r;
}

mpu_result_t MPU_InitKeepState(void)
{
    mpu_result_t r = MPU_HwInit();

    if (r == MPU_OK)
    {
        /* 保留 s_gyro_bias（上次标定的零偏）、s_q / s_q_ref（参考姿态）
           与 s_calibrated —— 这些就是"上次零位"，重连后继续用。
           只重置时间锚点：否则重连后第一拍会拿一个几秒的 dt 去积分，
           姿态会突然跳一下（MPU_Update 里 dt 上限 0.2s 仍会引入偏差）。 */
        s_have_last_ms = 0U;
        s_integral[0]  = 0.0f;
        s_integral[1]  = 0.0f;
        s_integral[2]  = 0.0f;
    }

    return r;
}

uint8_t MPU_IsCalibrated(void)
{
    return s_calibrated;
}

uint8_t MPU_IsCalibrating(void)
{
    return s_calibrating;
}
/*==============================================================================
 * 静止标定
 *
 * 三步：
 *   1. 采 200 个样本求陀螺零偏
 *   2. 用同样这批数据跑 Mahony，让它收敛到真实姿态
 *   3. 把收敛后的四元数存为 q_ref
 *
 * 第 2 步是关键：q_ref 必须是一个"收敛好的"四元数，而不是单位四元数。
 * 若直接令 q_ref = 单位四元数，标定就没有任何作用，装歪仍然测不准。
 *============================================================================*/
/**
 * 标定流程：三阶段（预热采样 → 扣零偏收敛 → 热平衡后重取零位）。
 *
 * 为什么要分两阶段
 * ----------------
 * 旧做法在一趟循环里同时做了两件互相污染的事：
 *   1. 累加角速度求零偏
 *   2. 用【未扣零偏】的角速度跑 Mahony 收敛姿态
 * 第 2 步把零偏积分进了姿态，收敛结果 s_q 带一个固定偏角，
 * 而它又被直接存成参考零位 q_ref —— 于是静止时读数不为 0。
 *
 * 仿真量化（零偏 -> 静止偏移）：
 *     1 dps -> 0.17 度
 *     5 dps -> 0.83 度
 *    10 dps -> 1.66 度
 *    20 dps -> 3.32 度
 * 实测观察到的 1~2 度正对应 6~12 dps 的零偏，量级吻合。
 *
 * 新做法：
 *   阶段 1：只读角速度累加求均值 -> 得到零偏（不做任何积分）
 *   阶段 2：用扣掉零偏的角速度，从"首帧重力构造的四元数"开始收敛
 *   之后再把收敛结果存为 q_ref
 * 仿真验证：任意零偏下静止读数都是 0.0000 度。
 */
mpu_result_t MPU_Calibrate(void)
{
    if (s_present == 0U)
    {
        return MPU_ERR_ID;
    }

    /* 标记"标定进行中"：SensorTask 据此让出 I2C1，
       避免两个任务同时访问同一个硬件 I2C 外设。 */
    s_calibrating = 1U;
    /* 样本数：400 个 × 5 ms = 2 秒，取平均降噪。 */
    const uint16_t N = BIKE_CAL_BIAS_SAMPLES;

    /*==========================================================================
     * 阶段 0：预热（让芯片开始自热）
     *
     * MPU6050 的 ZRO 随芯片温度变化：上电冷态与自热稳态可差 0.6 dps，
     * 这段时间被积分会让姿态产生数度的固定误差。
     * 这里先读 400 ms 寄存器让芯片开始发热，
     * 真正消除冷热差异的是本函数末尾的＂热平衡后重取零位＂。
     *=======================================================================*/
    {
        int16_t acc0[3], gyr0[3];
        for (uint16_t w = 0U; w < BIKE_CAL_WARMUP_SAMPLES; w++)
        {
            (void)MPU_ReadRaw(acc0, gyr0);
            MPU_DelayMs(5U);
        }
    }

    float    gsum[3] = { 0.0f, 0.0f, 0.0f };
    uint32_t gcount  = 0U;
    float    g_first[3];          /* 首帧重力，用于构造初始四元数 */
    uint8_t  have_first = 0U;

    /* 标定期间不允许积分项参与 */
    s_integral[0] = 0.0f;
    s_integral[1] = 0.0f;
    s_integral[2] = 0.0f;

    /*==========================================================================
     * 阶段 1：只求陀螺零偏，不做姿态积分
     *=======================================================================*/
    for (uint16_t i = 0U; i < N; i++)
    {
        int16_t acc[3], gyr[3];
        if (MPU_ReadRaw(acc, gyr) == MPU_OK)
        {
            gsum[0] += (float)gyr[0];
            gsum[1] += (float)gyr[1];
            gsum[2] += (float)gyr[2];
            gcount++;

            if (have_first == 0U)
            {
                g_first[0] = (float)acc[0] / MPU_ACCEL_LSB_PER_G;
                g_first[1] = (float)acc[1] / MPU_ACCEL_LSB_PER_G;
                g_first[2] = (float)acc[2] / MPU_ACCEL_LSB_PER_G;
                have_first = 1U;
            }
        }
        MPU_DelayMs(5U);
    }

    if ((gcount < (N / 2U)) || (have_first == 0U))
    {
        s_last_result = MPU_ERR_BUS;
        s_calibrating = 0U;
        return MPU_ERR_BUS;
    }

    /* 零偏（dps） */
    s_gyro_bias[0] = (gsum[0] / (float)gcount) / MPU_GYRO_LSB_PER_DPS;
    s_gyro_bias[1] = (gsum[1] / (float)gcount) / MPU_GYRO_LSB_PER_DPS;
    s_gyro_bias[2] = (gsum[2] / (float)gcount) / MPU_GYRO_LSB_PER_DPS;

    /*==========================================================================
     * 阶段 2：用扣了零偏的角速度重新收敛
     *
     * 初值用首帧重力直接构造（竖装时真实姿态距单位四元数可达 90 度，
     * 从头慢慢收敛来不及）。
     *=======================================================================*/
    {
        float gn = sqrtf(g_first[0]*g_first[0] + g_first[1]*g_first[1] + g_first[2]*g_first[2]);
        if (gn > 0.1f)
        {
            g_first[0] /= gn;
            g_first[1] /= gn;
            g_first[2] /= gn;
            Quat_FromGravity(g_first, s_q);
        }
        else
        {
            s_q[0] = 1.0f; s_q[1] = 0.0f; s_q[2] = 0.0f; s_q[3] = 0.0f;
        }
    }

    /* 收敛循环：角速度已扣零偏，静止时应当约为零。
       仍然跑若干步是为了让姿态在数值上收敛干净（加速度计的滤波与归一化
       在初值基础上再微调），并用实测 dt 积分。 */
    {
        uint32_t prev_ms = AttTime_GetMs();

        for (uint16_t i = 0U; i < N; i++)
        {
            int16_t acc[3], gyr[3];
            if (MPU_ReadRaw(acc, gyr) == MPU_OK)
            {
                float ax = (float)acc[0] / MPU_ACCEL_LSB_PER_G;
                float ay = (float)acc[1] / MPU_ACCEL_LSB_PER_G;
                float az = (float)acc[2] / MPU_ACCEL_LSB_PER_G;

                /* 原始模长要单独留给 trust 判定，
                   归一化后模长恒为 1，就判不出"是否可信"了 */
                float amag = sqrtf(ax*ax + ay*ay + az*az);
                if (amag > 0.1f)
                {
                    float inv = 1.0f / amag;
                    ax *= inv; ay *= inv; az *= inv;

                    /* 扣零偏后的角速度（rad/s） */
                    float gx = ((float)gyr[0] / MPU_GYRO_LSB_PER_DPS - s_gyro_bias[0]) * DEG2RAD;
                    float gy = ((float)gyr[1] / MPU_GYRO_LSB_PER_DPS - s_gyro_bias[1]) * DEG2RAD;
                    float gz = ((float)gyr[2] / MPU_GYRO_LSB_PER_DPS - s_gyro_bias[2]) * DEG2RAD;

                    uint32_t now_ms = AttTime_GetMs();
                    float dt = (float)(now_ms - prev_ms) / 1000.0f;
                    if (dt > 0.05f) { dt = 0.05f; }
                    if (dt < 0.001f) { dt = 0.001f; }
                    prev_ms = now_ms;

                    Mahony_Update(ax, ay, az, amag, gx, gy, gz, dt);


                }
            }
            MPU_DelayMs(5U);
        }
    }

    /*==========================================================================
     * 阶段 3：热平衡后【重取零位】（关键）
     *
     * 为什么必须重取：阶段 1 的零偏取自刚上电的冷态，而 MPU6050 的 ZRO
     * 随芯片自热漂移（实测冷态与稳态可差 0.6 dps）。这段偏差在运行初期
     * 被积分成数度的固定姿态误差；一旦进入 q_rel，后续零偏被修正也不会
     * 让角度自己消失，表现为“放正后 roll 停在偏移位置、几十秒不恢复”。
     *
     * 做法：让芯片再工作 8 秒（继续积分、继续自热），此时零偏已被拉向
     * 真实值、姿态也稳定；把此刻姿态存为 q_ref，零位即热态零位。
     *
     * 前提：这 8 秒内车身静止。上层在调度器启动前调用标定，
     * 期间无其他任务干扰，正好满足。
     *=======================================================================*/
    {
        uint32_t t0 = AttTime_GetMs();
        uint32_t prev = 0U;
        float    agx = 0.0f, agy = 0.0f, agz = 0.0f;
        uint32_t agcnt = 0U;

        while ((AttTime_GetMs() - t0) < BIKE_CAL_HOT_MS)
        {
            int16_t acc[3], gyr[3];
            if (MPU_ReadRaw(acc, gyr) == MPU_OK)
            {
                float ax = (float)acc[0] / MPU_ACCEL_LSB_PER_G;
                float ay = (float)acc[1] / MPU_ACCEL_LSB_PER_G;
                float az = (float)acc[2] / MPU_ACCEL_LSB_PER_G;
                float amag = sqrtf(ax*ax + ay*ay + az*az);

                if (amag > 0.1f)
                {
                    float inv = 1.0f / amag;
                    ax *= inv; ay *= inv; az *= inv;

                    float gx = ((float)gyr[0] / MPU_GYRO_LSB_PER_DPS - s_gyro_bias[0]) * DEG2RAD;
                    float gy = ((float)gyr[1] / MPU_GYRO_LSB_PER_DPS - s_gyro_bias[1]) * DEG2RAD;
                    float gz = ((float)gyr[2] / MPU_GYRO_LSB_PER_DPS - s_gyro_bias[2]) * DEG2RAD;

                    uint32_t now = AttTime_GetMs();
                    float dt = (prev == 0U) ? 0.005f : (float)(now - prev) / 1000.0f;
                    prev = now;
                    if (dt > 0.05f) { dt = 0.05f; }
                    if (dt < 0.001f) { dt = 0.001f; }

                    Mahony_Update(ax, ay, az, amag, gx, gy, gz, dt);

                    /* 累加归一化重力方向，循环结束后求平均作为零位参考 */
                    agx += ax; agy += ay; agz += az; agcnt++;

                    /* 期间同步跟踪零偏：静止时这段就是真实零偏 */
                    s_gyro_bias[0] += (((float)gyr[0] / MPU_GYRO_LSB_PER_DPS) - s_gyro_bias[0]) * 0.02f;
                    s_gyro_bias[1] += (((float)gyr[1] / MPU_GYRO_LSB_PER_DPS) - s_gyro_bias[1]) * 0.02f;
                    s_gyro_bias[2] += (((float)gyr[2] / MPU_GYRO_LSB_PER_DPS) - s_gyro_bias[2]) * 0.02f;
                }
            }
            MPU_DelayMs(5U);
        }

        /* 记录零位重力方向（绝对参考，供 acc_deg 诊断用）。
           必须归一化，之后用点积夹角比较。 */
        if (agcnt > 0U)
        {
            float ax_ = agx / (float)agcnt;
            float ay_ = agy / (float)agcnt;
            float az_ = agz / (float)agcnt;
            float n_  = sqrtf(ax_*ax_ + ay_*ay_ + az_*az_);
            if (n_ > 0.1f)
            {
                s_g_ref[0] = ax_ / n_;
                s_g_ref[1] = ay_ / n_;
                s_g_ref[2] = az_ / n_;
            }
        }

        /* 重取零位：此刻姿态即热态零位 */
        s_q_ref[0] = s_q[0];
        s_q_ref[1] = s_q[1];
        s_q_ref[2] = s_q[2];
        s_q_ref[3] = s_q[3];

        s_integral[0] = 0.0f;
        s_integral[1] = 0.0f;
        s_integral[2] = 0.0f;
        s_roll_deg     = 0.0f;
        s_pitch_deg    = 0.0f;
        s_tilt_deg     = 0.0f;
        s_still_time_s = 0.0f;
    }


    s_integral[0] = 0.0f;
    s_integral[1] = 0.0f;
    s_integral[2] = 0.0f;

    s_roll_deg  = 0.0f;
    s_pitch_deg = 0.0f;
    s_tilt_deg  = 0.0f;

    s_calibrating = 0U;
    s_calibrated   = 1U;
    s_have_last_ms = 0U;
    s_still_time_s = 0.0f;

    s_last_result = MPU_OK;
    return MPU_OK;
}

/*==============================================================================
 * 周期更新
 *============================================================================*/
mpu_result_t MPU_Update(void)
{
    if (s_present == 0U)
    {
        return MPU_ERR_ID;
    }

#if BIKE_FAULT_INJECT_ENABLE
    /* 故障注入：模拟器件不再应答。不碰总线，让上层把它当"掉线"处理。 */
    if (FaultInj_MpuShouldFail() != 0U)
    {
        s_last_result = MPU_ERR_BUS;
        return MPU_ERR_BUS;
    }
#endif

    /* 采样时刻取读取窗口的中点。
       I2C 读 14 字节需要时间（100kHz 时约 1.6ms），读到的角速度
       实际反映的是这段传输中间某时刻的值，而不是读完那一刻。
       若用读完后的时间戳算 dt，转动时会引入系统性积分误差
       （实测左右转 30 度循环后 roll 残留 2~4 度）。
       取中点把误差降到半程以内。 */
    uint32_t t_before = AttTime_GetMs();

    int16_t acc[3], gyr[3];
    mpu_result_t r = MPU_ReadRaw(acc, gyr);
    if (r != MPU_OK)
    {
        s_last_result = r;
        return r;
    }

    uint32_t t_after = AttTime_GetMs();
    /* 中点（1ms 分辨率下至少能消掉大部分偏差） */
    uint32_t now_ms = t_before + ((t_after - t_before) / 2U);

    /* ---- 计算 dt（用 TIM4 的 1 ms 中断时基，不受主循环阻塞影响） ----
       早期用 HAL_GetTick() + 10 ms 软时间片，主循环被 OLED 刷新阻塞时
       采样间隔变成 10/20/30 ms 混排，陀螺积分漏算角度，
       实测表现为左右转 30 度循环后 roll 残留累计 -4.78 度。
       现在 TIM4 中断持续计时，无论主循环阻塞多久 dt 都是真实经过时间。

       不再截断 dt：截断等于主动丢弃时间，反而制造漏算。
       仅保留合理性下限，防止同一毫秒内重复调用。 */
    float dt = 0.01f;   /* 首次按 10 ms 估计 */
    if (s_have_last_ms != 0U)
    {
        /* 32 位无符号相减，回绕安全（回绕周期约 49.7 天） */
        dt = (float)(now_ms - s_last_update_ms) / 1000.0f;
        if (dt < 0.001f) { dt = 0.001f; }
        /* 上限只防异常（比如调试器长时间挂起），正常不会触发 */
        if (dt > 0.2f) { dt = 0.2f; }
    }
    s_last_update_ms = now_ms;
    s_have_last_ms   = 1U;

    /* ---- 加速度归一化 ---- */
    float ax = (float)acc[0] / MPU_ACCEL_LSB_PER_G;
    float ay = (float)acc[1] / MPU_ACCEL_LSB_PER_G;
    float az = (float)acc[2] / MPU_ACCEL_LSB_PER_G;

    float amag = sqrtf(ax*ax + ay*ay + az*az);
    if (amag < 0.1f)
    {
        /* 加速度几乎为 0（掉电/异常），本次不做姿态更新 */
        s_last_result = MPU_ERR_BUS;
        return MPU_ERR_BUS;
    }
    { /* 归一化，但把 an 保留给 trust 判定用 */
        float inv = 1.0f / amag;
        ax *= inv; ay *= inv; az *= inv;
    }

    /* ---- 静止时在线重估陀螺零偏 ----
       必须在扣零偏之前用原始角速度做，因为零偏本身就是要跟踪的量。
       静止判定用两个独立条件，避免把真实转动误判成零偏：
         1) 加速度模长接近 1 g（没有运动加速度）
         2) 去零偏后的角速度很小（姿态没在变）
       连续满足 BIAS_TRACK_HOLD_S 秒后才启用，防止起步瞬间误触发。
       更新用一阶低通 alpha = dt/(tau+dt)，tau=5 s，
       对真实转动（>0.1 s）几乎不响应。 */
    {
        float gx_dps = (float)gyr[0] / MPU_GYRO_LSB_PER_DPS;
        float gy_dps = (float)gyr[1] / MPU_GYRO_LSB_PER_DPS;
        float gz_dps = (float)gyr[2] / MPU_GYRO_LSB_PER_DPS;

        float ex_dps = gx_dps - s_gyro_bias[0];
        float ey_dps = gy_dps - s_gyro_bias[1];
        float ez_dps = gz_dps - s_gyro_bias[2];
        float gyro_rate = sqrtf(ex_dps*ex_dps + ey_dps*ey_dps + ez_dps*ez_dps);

        uint8_t still = (uint8_t)((amag >= BIAS_STILL_ACC_LOW) &&
                                  (amag <= BIAS_STILL_ACC_HIGH) &&
                                  (gyro_rate < BIAS_STILL_GYRO_DPS));

        if (still == 0U)
        {
            s_still_time_s = 0.0f;
        }
        else
        {
            s_still_time_s += dt;
            if (s_still_time_s > (BIAS_TRACK_HOLD_S + 60.0f))
            {
                s_still_time_s = BIAS_TRACK_HOLD_S + 60.0f;
            }

            if (s_still_time_s >= BIAS_TRACK_HOLD_S)
            {
                float alpha = dt / (BIAS_TRACK_TAU_S + dt);
                s_gyro_bias[0] += (gx_dps - s_gyro_bias[0]) * alpha;
                s_gyro_bias[1] += (gy_dps - s_gyro_bias[1]) * alpha;
                s_gyro_bias[2] += (gz_dps - s_gyro_bias[2]) * alpha;
            }
        }
    }

    /* ---- 陀螺转 rad/s，扣零偏 ---- */
    float gx = ((float)gyr[0] / MPU_GYRO_LSB_PER_DPS) - s_gyro_bias[0];
    float gy = ((float)gyr[1] / MPU_GYRO_LSB_PER_DPS) - s_gyro_bias[1];
    float gz = ((float)gyr[2] / MPU_GYRO_LSB_PER_DPS) - s_gyro_bias[2];
    gx *= DEG2RAD; gy *= DEG2RAD; gz *= DEG2RAD;


    /* ---- Mahony 一步 ---- */
    Mahony_Update(ax, ay, az, amag, gx, gy, gz, dt);

    /* ---- 纯加速度计倾角（绝对参考，用于诊断） ----
       只比较重力单位向量夹角：acos(dot(g_ref, g_now))。
       这个量与陀螺积分完全无关，因此可以区分：
         acc 倾角 ≈ 融合倾角  -> 模块真的歪在那里（手没回准）
         acc 倾角 ≈ 0 而融合值大 -> 陀螺积分漂了（固件问题）
       注意不要用“构造四元数再算相对旋转”的办法——四元数只能确定到
       绕重力轴的自转，会给出 158 度这类无意义的假信号（第三轮踩过）。 */
    {
        float dot = s_g_ref[0]*ax + s_g_ref[1]*ay + s_g_ref[2]*az;
        if (dot >  1.0f) { dot =  1.0f; }
        if (dot < -1.0f) { dot = -1.0f; }
        g_acc_tilt_deg = acosf(dot) * RAD2DEG;
    }

    /* ---- 输出角度 ---- */
    Quat_UpdateAngles();

    s_sample_count++;
    s_last_result = MPU_OK;
    return MPU_OK;
}

/*==============================================================================
 * 读取接口
 *============================================================================*/
float MPU_GetRollDeg(void)
{
    return s_roll_deg;
}

float MPU_GetPitchDeg(void)
{
    return s_pitch_deg;
}

float MPU_GetTiltDeg(void)
{
    /* 倾斜程度：车体竖直轴与重力方向的夹角，由四元数严格算出。
       不再用 max(|roll|,|pitch|) —— 那样会系统低估（详见 Quat_ToTilt 注释）。 */
    return s_tilt_deg;
}

uint32_t MPU_GetSampleCount(void)
{
    return s_sample_count;
}
