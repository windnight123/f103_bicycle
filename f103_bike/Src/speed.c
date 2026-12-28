/**
  ******************************************************************************
  * @file    speed.c
  * @brief   A3144 霍尔测速测里程实现
  ******************************************************************************
  */
#include "speed.h"
#include "bike_config.h"
#include "main.h"
#include "attitude_time.h"
#include <math.h>
#include <string.h>

/*==============================================================================
 * 运行期可改参数
 *============================================================================*/
float    g_bike_wheel_radius_mm  = BIKE_WHEEL_RADIUS_MM_DEFAULT;
float    g_bike_tilt_alarm_deg   = BIKE_TILT_ALARM_DEG_DEFAULT;
float    g_bike_speed_alarm_kmh  = BIKE_SPEED_ALARM_KMH_DEFAULT;

/*==============================================================================
 * 中断共享状态
 *
 * 全部是 volatile：中断里写、主循环读。32 位的读写在 Cortex-M3 上是
 * 单条指令（LDR/STR），不需要关中断做原子保护；但复合操作
 * （比如"读出脉冲数然后清掉"）需要主循环自己保证顺序。
 *============================================================================*/
static volatile uint32_t s_raw_pulses;      /* 收到的原始边沿数 */
static volatile uint32_t s_revolutions;     /* 有效圈数（抖动已剔除） */
static volatile uint32_t s_glitch_dropped;  /* 被判抖动丢弃的脉冲数 */
static volatile uint32_t s_last_edge_cyc;   /* 上一个有效边沿的【周期计数】时刻 */
static volatile uint32_t s_period_us;       /* 最近一圈的周期 */
static volatile uint8_t  s_have_edge;       /* 是否已收到过第一个边沿 */

/*==============================================================================
 * 主循环侧状态
 *============================================================================*/
/* 主循环侧状态。
   s_distance_m / s_speed_kmh 由 UiTask（Speed_Task）写，
   OledTask（显示）与 UiTask（日志）都会读，因此必须是 volatile：
   否则编译器可以把循环里的读取提到循环外，看不到更新。
   （32 位 float 在 Cortex-M3 上是单条 LDR/STR，访问本身是原子的。） */
static volatile float s_distance_m;   /* 累计里程 */
static volatile float s_speed_kmh;    /* 对外输出的速度：有脉冲时低通，无脉冲超时判停车后归零 */
static uint32_t s_seen_revolutions;   /* 上次主循环看到的圈数，用于发现"有新脉冲" */
static uint32_t s_last_motion_ms;     /* 最近一个有效边沿被主循环处理的时刻（超时计时起点） */

/*==============================================================================
 * 内部：把"一圈周长"算出来（米）
 *============================================================================*/
static float Wheel_CircumferenceM(void)
{
    /* C = 2 * π * R，R 从 mm 换成 m */
    return 2.0f * 3.14159265358979f * (g_bike_wheel_radius_mm / 1000.0f);
}

/*==============================================================================
 * 初始化
 *============================================================================*/
void Speed_Init(void)
{
    /* ---- 微秒时基：使能 DWT 内核周期计数器 ----
       三步缺一不可：
         1. DEMCR.TRCENA = 1  允许访问 DWT（否则写 DWT 寄存器无效）
         2. DWT.CYCCNT = 0    清零计数
         3. DWT.CTRL.CYCCNTENA = 1  启动计数
       不使能第 1 步就去写 CYCCNT 是这个功能最常见的失败原因：
       写操作被静默忽略，CYCCNT 永远为 0，时间差恒为 0。

       关于本工程的时基分工（两套，各司其职，不要混用）：
         DWT->CYCCNT  : 微秒级，供【单总线】和【霍尔脉冲时间差】用，
                        需要 1 us 分辨率，DWT 满足
         TIM4 1 ms 中断: 毫秒级，供【姿态积分 dt】用（见 attitude_time.c）
       姿态不用 DWT 是因为它要跨任务调用，1 ms 足够且更省。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    /* ---- 清空统计 ---- */
    s_raw_pulses     = 0U;
    s_revolutions    = 0U;
    s_glitch_dropped = 0U;
    s_last_edge_cyc  = 0U;
    s_period_us      = 0U;
    s_have_edge      = 0U;

    s_distance_m        = 0.0f;
    s_speed_kmh         = 0.0f;
    s_seen_revolutions  = 0U;
    s_last_motion_ms    = AttTime_GetMs();

    /* EXTI1 与 NVIC 已由 CubeMX 的 MX_GPIO_Init() 配置好了
       （PA1 下降沿 + 上拉 + EXTI1_IRQn 使能），这里不用重复配置。 */
}

/*==============================================================================
 * 微秒时基
 *
 * 为什么不用 TIM3
 * --------------
 * STM32F103C8T6 属于「中容量」产品线，它可用的定时器是 TIM1/TIM2/TIM3/TIM4，
 * 其中**只有 TIM2 是 32 位**，TIM3/TIM4 都是 16 位。
 * 16 位定时器在 1 MHz 计数下只有 65.5 ms 的量程，转一圈要几百毫秒到几秒，
 * 计数器必然多次回绕。用 32 位无符号相减算时间差时，跨回绕点就会得到
 * 巨额数值（实测出现过 2^32 − 5323 这种值），速度直接算飞。
 *
 * 早先用 TIM3 在 1 MHz 下 16 位回绕踩过坑；现在虽然蜂鸣器已改用 GPIO
 * （不再占用 TIM2），测速仍保留已验证的 DWT 方案，不动已调通的时序。
 *
 * 采用的方案：Cortex-M3 内核自带的 DWT->CYCCNT
 * ------------------------------------------------
 * DWT（Data Watchpoint and Trace）是 Cortex-M3 的标准调试组件，
 * 其中 CYCCNT 是一个 32 位的**内核周期计数器**：
 *   - 每来一个 CPU 时钟（72 MHz）加 1；
 *   - 32 位满量程 = 2^32 个周期 = 2^32 / 72e6 ≈ 59.65 s 才回绕一次；
 *   - 不占用任何定时器资源，也不需要中断；
 *   - 读取只是一条 32 位 load，比外设总线读寄存器还快。
 *
 * ★ 回绕必须在【周期域】处理，不能在【微秒域】处理 ★
 * ------------------------------------------------------
 * 曾经的错误做法：Speed_Micros() 先返回 CYCCNT / 72，中断里再做
 * uint32 相减。这样等于把计数器的模数变成了 2^32/72 µs（59.65 s），
 * 却仍然按 2^32 做无符号减法，两者不一致，于是每 59.65 s 跨过回绕点
 * 的那一个脉冲会算出巨额周期，速度被强制归零。
 *
 * 实测证据（2026-11-14）：第 3 次回绕在 178.957 s，脉冲发生在
 * 179.513 s，uint32 相减得到 4236225726 µs（约 1.18 小时），
 * 速度显示 0.00 km/h；真实间隔 910754 µs，本应为 8.20 km/h。
 * 影响是约每分钟丢 1 个测速数据点（里程与圈数不受影响）。
 *
 * 正确做法：保留原始周期计数 s_last_edge_cyc，两次计数直接做
 * uint32 无符号相减，此时模数（2^32 个周期）与减法宽度一致，
 * 只要真实间隔小于 59.65 s 就精确。停车判定是 8 s，远小于 59.65 s，
 * 因此结论成立。相减之后再除以 72 换算成微秒。
 *
 * 代价：DWT 需要先使能 TRCENA 和 CYCCNT，见 Speed_Init()。
 *============================================================================*/
#define DWT_CYC_PER_US   72U    /* SYSCLK = 72 MHz，1 us = 72 个周期 */

/** 读取以微秒为单位的时间戳（32 位，59.65 s 回绕）。
 *  仅供延时类用途（DS18B20 位时序，延时最长几百 µs）使用；
 *  霍尔测速【不要】用它做跨圈时间差，见上方说明。 */
uint32_t Speed_Micros(void)
{
    /* CYCCNT 是自由运行的内核周期计数，除以 72 得到微秒。
       这里用乘法倒数做除法会很慢，直接整数除法即可——调用点（中断里）
       每次脉冲只需一次，开销可忽略。 */
    return DWT->CYCCNT / DWT_CYC_PER_US;
}

/** 读取原始内核周期计数（32 位，59.65 s 回绕）。
 *  霍尔测速用它做跨圈时间差：模数与 uint32 减法宽度一致，跨回绕也正确。 */
uint32_t Speed_Cycles(void)
{
    return DWT->CYCCNT;
}

/*==============================================================================
 * 中断回调：每个霍尔下降沿进一次
 *
 * 注意：这个函数运行在中断上下文，必须足够短。这里只做时间差计算
 * 和计数累加，浮点运算（速度、里程）全部留给主循环，避免中断里
 * 长时间占用 CPU 影响其它中断。
 *============================================================================*/
void Speed_OnHallEdge(void)
{
    /* 取【原始周期计数】而不是微秒：模数与 uint32 减法宽度一致，
       跨 59.65 s 回绕点也能算出正确的时间差。详见上方说明。 */
    uint32_t now_cyc = Speed_Cycles();

    s_raw_pulses++;

    if (s_have_edge == 0U)
    {
        /* 第一个边沿：只记时间，不算周期。
           从静止起步时没有"上一圈"可比较，直接算会得到一个巨大的速度。 */
        s_last_edge_cyc = now_cyc;
        s_have_edge    = 1U;
        s_revolutions++;
        return;
    }

    /* 周期域 uint32 无符号相减：跨回绕点也是正确的时间差。
       成立前提：真实间隔 < 59.65 s（= 2^32 个周期 / 72 MHz）。
       停车判定是 8 s，远小于该上限，因此这里的结论可靠。 */
    uint32_t delta_cyc = now_cyc - s_last_edge_cyc;

    /* 先换算成微秒再与抖动阈值比较（阈值单位是 µs） */
    uint32_t delta = delta_cyc / DWT_CYC_PER_US;

    if (delta < BIKE_MIN_PULSE_US)
    {
        /* 太密了，物理上不可能，判为振动抖动：不更新周期、不计里程 */
        s_glitch_dropped++;
        return;
    }

    s_last_edge_cyc = now_cyc;
    s_period_us    = delta;
    s_revolutions++;
}

/* 停车时原子清掉周期与已见边沿标志（关中断保护，避免落在 EXTI 新边沿上）。
   只由主循环调用；恢复保存的 PRIMASK，兼容从临界区里调用。 */
static void Speed_ClearMotionState(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_period_us = 0U;
    s_have_edge = 0U;
    __set_PRIMASK(primask);
}

/*==============================================================================
 * 主循环轮询
 *============================================================================*/
void Speed_Task(uint32_t now_ms)
{
    uint32_t revs = s_revolutions;

    /* 必须先判断"有没有新脉冲"，再更新 s_seen_revolutions。
       顺序反了的话，下面这句比较永远为假，速度就再也不会刷新。 */
    uint8_t have_new_edge = (revs != s_seen_revolutions) ? 1U : 0U;

    /* ---- 把中断里新增的圈数折算成里程 ---- */
    if (have_new_edge != 0U)
    {
        uint32_t new_revs = revs - s_seen_revolutions;   /* 回绕安全 */
        s_seen_revolutions = revs;

        s_distance_m += (float)new_revs * Wheel_CircumferenceM();
        s_last_motion_ms = now_ms;
    }

    /* ---- 速度 ----
       先把周期读进局部变量再判断和计算。这个变量在中断里被改写，
       如果判断与计算各读一次，中间可能被中断插入，导致用了不一致的值。
       下界用 BIKE_MIN_PULSE_US 兜底；更新触发只看 have_new_edge。 */
    uint32_t period = s_period_us;

    if ((period >= BIKE_MIN_PULSE_US) && (period < BIKE_PERIOD_TIMEOUT_US))
    {
        if (have_new_edge != 0U)
        {
            float circ = Wheel_CircumferenceM();
            float inst_kmh = (circ * 1000000.0f * 3.6f) / (float)period;

            if (inst_kmh > BIKE_MAX_SPEED_KMH)
            {
                inst_kmh = BIKE_MAX_SPEED_KMH;
            }

            float alpha;
            if (period >= 1000000U)
            {
                alpha = 1.0f;      /* 慢速：直接用新测量 */
            }
            else
            {
                alpha = (period >= 500000U) ? BIKE_SPEED_FILTER_ALPHA_MID
                                             : BIKE_SPEED_FILTER_ALPHA_FAST;
                /* 明显加速/减速时加快跟踪，避免正常变速被强滤波拖慢。
                   用相对变化判断，避免把驻波小抖动误当变速。 */
                float diff = inst_kmh - s_speed_kmh;
                if (diff < 0.0f) { diff = -diff; }
                float ref = (inst_kmh > s_speed_kmh) ? inst_kmh : s_speed_kmh;
                if ((diff > BIKE_SPEED_FILTER_CHANGE_MIN) &&
                    (diff > ref * BIKE_SPEED_FILTER_CHANGE_FRAC))
                {
                    alpha = BIKE_SPEED_FILTER_ALPHA_CHANGE;
                }
            }

            float next = s_speed_kmh * (1.0f - alpha) + inst_kmh * alpha;
            /* 浮点极小值收口：足够低就视为 0，避免显示 0.01 长期残留 */
            if (next < 0.01f) { next = 0.0f; }
            s_speed_kmh = next;
        }
        else
        {
            /* 没有新脉冲：刚过完上一圈还在等下一圈时保持显示；
               若等待时间超过按上一圈周期自适应的容忍窗口，判为停车并清零，
               不再用固定 8 s 把高速急停后的旧速度硬撑数秒。
               窗口 = 上一圈周期 × STOP_MULT_PCT%（下限 MIN_MS、上限 STOP_TIMEOUT_MS）：
               35 km/h 急停约 0.43 s 归零并解除超速报警；
               低速时窗口随周期等比放宽，正常等下一圈不会误清零。 */
            uint32_t elapsed_ms = now_ms - s_last_motion_ms;
            uint32_t period_ms = period / 1000U;
            uint32_t timeout_ms = (period_ms * BIKE_SPEED_STOP_MULT_PCT) / 100U;
            if (timeout_ms < BIKE_SPEED_STOP_MIN_MS)
            {
                timeout_ms = BIKE_SPEED_STOP_MIN_MS;
            }
            if (timeout_ms > BIKE_STOP_TIMEOUT_MS)
            {
                timeout_ms = BIKE_STOP_TIMEOUT_MS;
            }
            if (elapsed_ms > timeout_ms)
            {
                s_speed_kmh = 0.0f;
                Speed_ClearMotionState();
            }
        }
    }
    else
    {
        /* 周期本身无效（从未测到，或已超时）：速度归零 */
        s_speed_kmh = 0.0f;
    }

    /* ---- 固定 8 s 兜底停车判定（低速或异常时自适应窗口已触及上限） ---- */
    if ((now_ms - s_last_motion_ms) > BIKE_STOP_TIMEOUT_MS)
    {
        s_speed_kmh = 0.0f;
        Speed_ClearMotionState();
    }
}

/*==============================================================================
 * 读取接口
 *============================================================================*/
float Speed_GetKmh(void)
{
    return s_speed_kmh;
}

float Speed_GetDistanceM(void)
{
    return s_distance_m;
}

uint32_t Speed_GetRevolutions(void)
{
    return s_revolutions;
}

uint32_t Speed_GetLastPeriodUs(void)
{
    return s_period_us;
}

uint32_t Speed_GetRawPulses(void)
{
    return s_raw_pulses;
}

uint32_t Speed_GetGlitchDropped(void)
{
    return s_glitch_dropped;
}

void Speed_Reset(void)
{
    /* 关中断做复合清零，避免和 EXTI 撞车。
       必须保存/恢复 PRIMASK 而不是无条件 __enable_irq()：
       若本函数被从 FreeRTOS 临界区（或中断）里调用，
       无条件开中断会把内核的临界区提前打开，破坏临界区嵌套计数。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_raw_pulses     = 0U;
    s_revolutions    = 0U;
    s_glitch_dropped = 0U;
    s_last_edge_cyc  = 0U;
    s_period_us      = 0U;
    s_have_edge      = 0U;
    __set_PRIMASK(primask);

    s_distance_m       = 0.0f;
    s_speed_kmh        = 0.0f;
    s_seen_revolutions = 0U;
    s_last_motion_ms   = AttTime_GetMs();
}
