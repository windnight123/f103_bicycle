/**
  ******************************************************************************
  * @file    fault_inject.c
  * @brief   故障注入实现（测试用，BIKE_FAULT_INJECT_ENABLE=1 时编译）
  ******************************************************************************
  */
#include "bike_config.h"

#if BIKE_FAULT_INJECT_ENABLE

#include "fault_inject.h"
#include "main.h"
#include "attitude_time.h"
#include "fault_diag.h"

/* PB7 = I2C1_SDA（硬件 I2C1） */
#define FI_SDA_PORT     GPIOB
#define FI_SDA_PIN      GPIO_PIN_7

/*==============================================================================
 * 状态
 *============================================================================*/
/* 时间基准。
 *
 * 不能用 AttTime_GetMs() 的绝对值做判断：TIM4 在 main 的 bring-up 阶段
 * 就启动了，而 MPU/OLED/DS18B20 的初始化与校准要好几秒，等任务真正跑起来
 * 时 g_att_ms_ticks 已经不为 0。2026-11-12 实测：首行日志出现时已是
 * t_ms≈14.9s，导致设定 5/15/25/40s 的注入实际在 0/1.6/10/15s 就触发了。
 * 所以这里取"第一次 Tick 调用"作为 0 点，让时间表相对任务启动计。
 */
static uint32_t s_t0;
static uint8_t  s_t0_set;

static uint8_t  s_i2c1_started;
static uint8_t  s_i2c1_released;
static uint32_t s_i2c1_until;

static uint8_t  s_soft_started;
static uint8_t  s_soft_active;
static uint32_t s_soft_until;

static uint8_t  s_mpu_started;
static uint8_t  s_mpu_active;
static uint32_t s_mpu_until;

static uint8_t  s_starve_done;

/*==============================================================================
 * I2C1 总线卡死的物理实现
 *
 * 从机死锁的典型表现就是 SDA 被从机拉住不放。这里把 PB7 从 I2C1 的
 * 复用开漏里"抢"过来，配成普通开漏输出并驱动低电平 —— 与真实死锁在
 * 电气上等价。
 *
 * 注意：**不调用 HAL_I2C_DeInit**。要让被验证的代码看到"总线忙"，
 * I2C1 外设必须保持使能，这样硬件检测到这个 START 条件后会把 BUSY 置 1，
 * SensorTask 才会走 `[MPU] bus locked, recovered` 那条分支
 * （若 DeInit 了，SR2.BUSY 读回 0，会被误判成"器件掉线"）。
 *
 * 释放时只把引脚还给 I2C1（AF_OD + 置高）。若 I2C1_BusRecover 已经跑过，
 * 它自己也做过同样的恢复动作，这里重复设置无副作用。
 *============================================================================*/
static void I2C1_HoldSdaLow(void)
{
    GPIO_InitTypeDef g = {0};

    g.Pin   = FI_SDA_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;      /* 开漏：可以安全拉低而不损坏从机 */
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(FI_SDA_PORT, &g);

    FI_SDA_PORT->BRR = FI_SDA_PIN;      /* 拉低 SDA */
}

static void I2C1_ReleaseSda(void)
{
    GPIO_InitTypeDef g = {0};

    g.Pin   = FI_SDA_PIN;
    g.Mode  = GPIO_MODE_AF_OD;          /* 还给 I2C1 */
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(FI_SDA_PORT, &g);

    FI_SDA_PORT->BSRR = FI_SDA_PIN;     /* 释放为高 */
}

/*==============================================================================
 * 对外接口
 *============================================================================*/
void FaultInj_Tick(void)
{
    uint32_t raw = AttTime_GetMs();

    if (s_t0_set == 0U)
    {
        s_t0     = raw;
        s_t0_set = 1U;
    }

    /* 相对任务启动的经过时间 */
    uint32_t now = raw - s_t0;

    /* ---- 1/4 I2C1 总线卡死 ---- */
    if ((s_i2c1_started == 0U) && (now >= BIKE_FI_T_I2C1_MS))
    {
        s_i2c1_started = 1U;
        s_i2c1_until   = now + BIKE_FI_I2C1_HOLD_MS;
        I2C1_HoldSdaLow();
        Fault_Puts("\r\n[FI] 1/4 I2C1 bus lock injected (PB7 SDA held low)\r\n");
    }
    if ((s_i2c1_started != 0U) && (s_i2c1_released == 0U) && (now >= s_i2c1_until))
    {
        s_i2c1_released = 1U;
        I2C1_ReleaseSda();
        Fault_Puts("[FI] 1/4 released\r\n");
    }

    /* ---- 2/4 软件 I2C 写失败 ---- */
    if ((s_soft_started == 0U) && (now >= BIKE_FI_T_SOFT_MS))
    {
        s_soft_started = 1U;
        s_soft_active  = 1U;
        s_soft_until   = now + BIKE_FI_SOFT_HOLD_MS;
        Fault_Puts("\r\n[FI] 2/4 soft-I2C write failure injected\r\n");
    }
    if ((s_soft_active != 0U) && (now >= s_soft_until))
    {
        s_soft_active = 0U;
        Fault_Puts("[FI] 2/4 released\r\n");
    }

    /* ---- 3/4 MPU 掉线 ---- */
    if ((s_mpu_started == 0U) && (now >= BIKE_FI_T_MPU_MS))
    {
        s_mpu_started = 1U;
        s_mpu_active  = 1U;
        s_mpu_until   = now + BIKE_FI_MPU_HOLD_MS;
        Fault_Puts("\r\n[FI] 3/4 MPU read failure injected\r\n");
    }
    if ((s_mpu_active != 0U) && (now >= s_mpu_until))
    {
        s_mpu_active = 0U;
        Fault_Puts("[FI] 3/4 released\r\n");
    }
}

uint8_t FaultInj_MpuShouldFail(void)
{
    return (s_mpu_active != 0U) ? 1U : 0U;
}

uint8_t FaultInj_SoftI2cShouldFail(void)
{
    return (s_soft_active != 0U) ? 1U : 0U;
}

void FaultInj_TaskStarve(void)
{
    if (s_starve_done != 0U)
    {
        return;
    }
    if (s_t0_set == 0U)
    {
        return;     /* Tick 还没跑过，下一轮再来 */
    }
    if ((AttTime_GetMs() - s_t0) < BIKE_FI_T_STARVE_MS)
    {
        return;
    }

    /* 先置位，防止忙等结束后再次进入 */
    s_starve_done = 1U;

    Fault_Puts("\r\n[FI] 4/4 task starvation start (busy wait)\r\n");

    uint32_t until = AttTime_GetMs() + BIKE_FI_STARVE_MS;
    while (AttTime_GetMs() < until)
    {
        __NOP();
    }

    Fault_Puts("[FI] 4/4 released\r\n");
}

#endif /* BIKE_FAULT_INJECT_ENABLE */
