/**
  ******************************************************************************
  * @file    hall_sim.c
  * @brief   霍尔脉冲注入（测试用）：按骑行剧本产生真实 EXTI 事件
  ******************************************************************************
  */
#include "hall_sim.h"
#include "bike_config.h"

#if (BIKE_HALL_SIM_ENABLE != 0)

#include "main.h"
#include "speed.h"
#include "attitude_time.h"    /* AttTime_GetMs()：TIM4 毫秒时基 */

/*==============================================================================
 * 剧本定义
 *
 * 每段：(圈数, 该段目标车速 km/h)。车速按线性插值从上一段末速过渡到
 * 本段目标速度，得到"匀速 / 加速 / 减速"三种形态。
 *
 * 为什么用"车速"而不是直接给周期：
 *   车速是人的直觉量，也是日志里能直接对照的量。周期由
 *   T = C / v 反算，C 取当前实际车轮半径，这样改了半径剧本依然自洽。
 *============================================================================*/
typedef struct
{
    uint16_t laps;      /* 本段圈数 */
    float    kmh_end;   /* 本段结束时车速 */
    uint16_t idle_ms;   /* 本段结束后先静默多少毫秒（模拟停车）；uint16 上限 65535 ms */
} HallSimStage;

/* 默认剧本：完整覆盖一次正常骑行 + 一次停车 + 重新起步 */
static const HallSimStage s_script[] =
{
    {  6,   2.0f,    0 },   /* 起步：2 km/h（首脉冲只计圈不测速） */
    {  6,  12.0f,    0 },   /* 慢慢加速到 12 */
    { 20,  15.0f,    0 },   /* 匀速巡航 15 */
    { 15,  25.0f,    0 },   /* 快骑 25 */
    {  8,   3.0f,    0 },   /* 刹车减速到 3 */
    {  0,   0.0f, 9000 },   /* 停车静默 9 s（越过 8 s 停车阈值） */
    {  5,   5.0f,    0 },   /* 重新起步 5 km/h */
};
#define HALL_SIM_STAGE_COUNT   (sizeof(s_script) / sizeof(s_script[0]))

/*==============================================================================
 * 状态
 *============================================================================*/
static uint32_t s_stage;          /* 当前段号 */
static uint32_t s_lap_in_stage;   /* 段内已发出的圈数 */
static float    s_kmh_from;       /* 本段起始车速 */
static uint32_t s_idle_until_ms;  /* 停车静默何时结束（0 = 无静默） */
static uint32_t s_next_cycle;     /* 下一次脉冲的绝对 DWT 周期时刻 */
static uint8_t  s_started;        /* 是否已排定第一次脉冲 */
static uint8_t  s_done;           /* 剧本是否已跑完 */

/*==============================================================================
 * 工具：按车速算一圈周期（**DWT 周期数**，与 Speed_Cycles() 同单位）
 *
 * ★ 单位必须与 s_next_cycle 一致 ★
 * s_next_cycle 是 DWT 周期计数，所以这里返回值必须是"周期"而不是"微秒"。
 * 曾经写成返回微秒、直接加到周期上，等于把时长缩短了 72 倍，
 * 表现为脉冲连发、glitch 暴涨（2026-11-14 实测 glitch=38、rev 秒增）。
 *
 *   C  = 2πR（米）
 *   v  = kmh/3.6（m/s）
 *   T_s = C / v
 *   T_cycles = T_s * 72e6
 *============================================================================*/
#define HALL_SIM_CYC_PER_US   72U    /* SYSCLK = 72 MHz */

static uint32_t LapPeriodCycles(float kmh)
{
    float circ = 2.0f * 3.14159265358979f * (g_bike_wheel_radius_mm / 1000.0f);
    if (kmh < 1.0f)
    {
        kmh = 1.0f;          /* 除零保护；剧本不会用到这么低 */
    }
    /* 先算微秒再乘 72 换算成周期：
       T_us = C * 3.6e6 / kmh  →  T_cyc = T_us * 72 */
    float t_us = circ * 3600000.0f / kmh;
    return (uint32_t)(t_us * (float)HALL_SIM_CYC_PER_US);
}

/*==============================================================================
 * 工具：触发一次真实的 EXTI1 中断
 *
 * SWIER（EXTI 软件中断事件寄存器）的 bit1 对应 EXTI line 1（PA1）。
 * 置位后 NVIC 会像收到真实下降沿一样进入 EXTI1_IRQHandler，
 * 再经 HAL_GPIO_EXTI_IRQHandler → HAL_GPIO_EXTI_Callback → Speed_OnHallEdge。
 *
 * 注意 F1 的 EXTI_TypeDef 把整个 SWIER 做成一个 32 位寄存器（没有
 * SWIER1/SWIER2 这种分寄存器，那是 F4/L4 的布局），所以这里直接写
 * EXTI->SWIER，用 EXTI_SWIER_SWIER1（=0x00000002）指定 line 1。
 *
 * 置位后挂起位由中断服务程序清除，不需要我们手动清。
 *============================================================================*/
static void FireHallEdge(void)
{
    EXTI->SWIER = EXTI_SWIER_SWIER1;
}

/*==============================================================================
 * 推进调度
 *============================================================================*/
void HallSim_Tick(void)
{
    if (s_done != 0U)
    {
        return;
    }

    /* ---- 第一次进入：排定第一次脉冲 ---- */
    if (s_started == 0U)
    {
        s_kmh_from       = 1.0f;          /* 从接近静止起步 */
        /* 2 秒后再发第一个脉冲（单位是 DWT 周期：2 s × 72 MHz） */
        s_next_cycle     = Speed_Cycles() + (2U * HALL_SIM_CYC_PER_US * 1000000U);
        s_started        = 1U;
        s_stage          = 0U;
        s_lap_in_stage   = 0U;
        s_idle_until_ms  = 0U;
        return;
    }

    /* ---- 停车静默期：什么都不发，只等时间到 ---- */
    if (s_idle_until_ms != 0U)
    {
        if ((int32_t)(AttTime_GetMs() - s_idle_until_ms) < 0)
        {
            return;                        /* 还在静默，等 */
        }
        s_idle_until_ms = 0U;
    }

    uint32_t now = Speed_Cycles();

    /* ---- 用有符号比较判断"是否到期"，天然兼容 59.65 s 回绕 ----
       若用 now >= s_next_cycle 的无符号比较，回绕点附近的时刻会被
       误判成"还没到"，导致长时间卡死。这里改成差值的有符号判断：
       只要 (now - next) 在 ±2^31 个周期（约 ±29.8 s）内就是准确的。 */
    if ((int32_t)(now - s_next_cycle) < 0)
    {
        return;                            /* 未到期 */
    }

    /* ---- 到期：触发一次脉冲 ---- */
    FireHallEdge();

    const HallSimStage *st = &s_script[s_stage];

    /* 本圈车速：段内线性过渡 */
    float frac;
    if (st->laps <= 1U)
    {
        frac = 1.0f;
    }
    else
    {
        frac = (float)(s_lap_in_stage + 1U) / (float)st->laps;
    }
    float kmh_now = s_kmh_from + (st->kmh_end - s_kmh_from) * frac;

    /* ---- 排下一次 ----
       关键：以"上次预定时刻 + 本圈周期"作为下一次时刻，而不是
       "当前时刻 + 周期"。这样 10 ms 的调度粒度不会累积成漂移，
       欠账由下一次一并补上（这一点对手挥磁铁根本无对应物，
       是注入法相对手挥的核心优势）。 */
    uint32_t period = LapPeriodCycles(kmh_now);
    s_next_cycle += period;

    /* 防止落后太多时连发：若已经欠账超过一圈，把基准拉回当前时刻，
       避免一次补发多个脉冲造成"抖动"误判。 */
    if ((int32_t)(s_next_cycle - now) < 0)
    {
        s_next_cycle = now + period;
    }

    s_lap_in_stage++;

    /* ---- 本段结束：推进到下一段 ---- */
    if (s_lap_in_stage >= st->laps)
    {
        if (st->idle_ms != 0U)
        {
            s_idle_until_ms = AttTime_GetMs() + st->idle_ms;
        }
        s_kmh_from     = kmh_now;
        s_stage++;
        s_lap_in_stage = 0U;

        if (s_stage >= HALL_SIM_STAGE_COUNT)
        {
            s_done = 1U;
        }
    }
}

uint8_t HallSim_IsDone(void)
{
    return s_done;
}

#else  /* BIKE_HALL_SIM_ENABLE == 0 */

void HallSim_Tick(void)
{
    /* 空实现：关闭时代码不产生任何行为 */
}

uint8_t HallSim_IsDone(void)
{
    return 1U;
}

#endif /* BIKE_HALL_SIM_ENABLE */
