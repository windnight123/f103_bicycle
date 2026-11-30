/**
  ******************************************************************************
  * @file    soft_i2c.c
  * @brief   软件模拟 I2C 实现（开漏 + 内部上拉，支持多条总线）
  *
  * 用开漏输出的原因
  * ----------------
  * I2C 总线是"线与"结构，多个器件可以同时把线拉低而不损坏。
  * 开漏输出高电平时引脚是高阻，由上拉电阻拉高；
  * 这样主机释放 SDA 后才能真正读到从机拉低的电平，
  * 用推挽的话主机会和从机"打架"。
  *
  * 时序
  * ----
  * 72 MHz 下 100 kHz 对应 10 us 周期 / 5 us 半周期。
  * 这里用一个空转循环产生延时，每次约 5 us。
  * 软件 I2C 对延时不敏感（I2C 只有最大速率限制，没有最小速率）。
  ******************************************************************************
  */
#include "soft_i2c.h"
#include "main.h"
#include "bike_config.h"
#include "fault_inject.h"

/* OLED 总线引脚来自 .ioc 宏（OLED_SCL_SW = PB8, OLED_SDA_SW = PB9）。
   不要在代码里硬编码引脚号，改硬件时只改 .ioc。 */
static const SoftI2C_Bus s_oled_bus =
{
    OLED_SCL_SW_GPIO_Port, OLED_SCL_SW_Pin,
    OLED_SDA_SW_GPIO_Port, OLED_SDA_SW_Pin
};

/* 半周期延时。
   实测（2026-11-12）：原来循环 120 次时单次 dly 高达 31.8us，软件 I2C 只有
   15.7kHz；按 31.8us/120 ≈ 0.265us/次 换算，目标 ~100kHz 需约 19 次，
   取 16 次作为稳妥值（略快无妨，I2C 只有最大速率限制）。
   若以后改优化等级导致速率变化，只需调这个数字。 */
#define SOFT_I2C_DLY_LOOPS      16U

static void dly(void)
{
    for (volatile uint32_t i = 0U; i < SOFT_I2C_DLY_LOOPS; i++)
    {
        __NOP();
    }
}

/* 用 BSRR/BRR 直接置位复位，比 HAL_GPIO_WritePin 快得多。
   BSRR 写高 16 位 = 复位，低 16 位 = 置位。 */
static inline void SCL_H(const SoftI2C_Bus *b) { b->scl_port->BSRR = b->scl_pin; }
static inline void SCL_L(const SoftI2C_Bus *b) { b->scl_port->BRR  = b->scl_pin; }
static inline void SDA_H(const SoftI2C_Bus *b) { b->sda_port->BSRR = b->sda_pin; }
static inline void SDA_L(const SoftI2C_Bus *b) { b->sda_port->BRR  = b->sda_pin; }

/** 读 SDA 的实际电平（开漏输出高电平时读到的是外部电平） */
static inline uint8_t SDA_READ(const SoftI2C_Bus *b)
{
    return (HAL_GPIO_ReadPin(b->sda_port, b->sda_pin) == GPIO_PIN_SET) ? 1U : 0U;
}

/** 读 SCL 的实际电平：临时切成输入读真实电平，读完恢复开漏输出并置高。 */
static uint8_t SCL_READ(const SoftI2C_Bus *b)
{
    GPIO_InitTypeDef g = {0};
    uint8_t v;

    g.Pin   = b->scl_pin;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(b->scl_port, &g);
    dly();
    v = (HAL_GPIO_ReadPin(b->scl_port, b->scl_pin) == GPIO_PIN_SET) ? 1U : 0U;

    g.Mode = GPIO_MODE_OUTPUT_OD;
    HAL_GPIO_Init(b->scl_port, &g);
    SCL_H(b);

    return v;
}

void SoftI2C_InitBus(const SoftI2C_Bus *b)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* 必须在这里重配为【开漏】。
       CubeMX 对 STM32F1 的 GPIO_Output 不支持开漏：即使 .ioc 里写的是
       GPIO_MODE_OUTPUT_OD，生成的 MX_GPIO_Init() 里仍是推挽。
       推挽不能用于 I2C —— SDA 无法被从机拉低，读回的电平只是自己的输出值，
       表现为所有 ACK 都"成功"但屏幕不显示。DS18B20 有同样问题。 */
    GPIO_InitTypeDef g = {0};
    g.Pin   = b->scl_pin;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(b->scl_port, &g);

    g.Pin   = b->sda_pin;
    HAL_GPIO_Init(b->sda_port, &g);

    SDA_H(b);
    SCL_H(b);
    dly();
}

uint8_t SoftI2C_IsFree(const SoftI2C_Bus *b)
{
    /* 两条线都必须为高才算空闲。
       只读 SDA 不够：从机把 SCL 拉住时 SDA 往往仍是高的，
       会把"总线卡死"误判成"空闲"。 */
    SDA_H(b);
    dly();

    uint8_t sda_high = SDA_READ(b);
    uint8_t scl_high = SCL_READ(b);

    return ((sda_high != 0U) && (scl_high != 0U)) ? 1U : 0U;
}

uint8_t SoftI2C_Recover(const SoftI2C_Bus *b)
{
    /* 本来空闲就不折腾，避免无谓地扰动一条健康的总线 */
    if (SoftI2C_IsFree(b) != 0U)
    {
        return 1U;
    }

    /* SDA 释放（高），让从机能把剩余位移出去 */
    SDA_H(b);
    dly();

    /* 打 9 个 SCL 脉冲：一帧最多 8 数据位 + 1 ACK 位 */
    for (uint8_t i = 0U; i < 9U; i++)
    {
        SCL_L(b); dly();
        SCL_H(b); dly();
    }

    /* 补一个 STOP：SCL 高时 SDA 由低变高 */
    SCL_L(b); dly();
    SDA_L(b); dly();
    SCL_H(b); dly();
    SDA_H(b); dly();

    return SoftI2C_IsFree(b);
}

/*==============================================================================
 * 基本时序单元
 *============================================================================*/

/** 起始条件：SCL 高电平期间 SDA 由高变低 */
static void i2c_start(const SoftI2C_Bus *b)
{
    SDA_H(b); dly();
    SCL_H(b); dly();
    SDA_L(b); dly();     /* 这个下降沿就是 START */
    SCL_L(b); dly();
}

/** 重复起始：SCL 低时释放 SDA，再拉高 SCL，然后 SDA 下降。 */
static void i2c_restart(const SoftI2C_Bus *b)
{
    SDA_H(b); dly();
    SCL_H(b); dly();
    SDA_L(b); dly();
    SCL_L(b); dly();
}

/** 停止条件：SCL 高电平期间 SDA 由低变高 */
static void i2c_stop(const SoftI2C_Bus *b)
{
    SCL_L(b); dly();
    SDA_L(b); dly();
    SCL_H(b); dly();
    SDA_H(b); dly();     /* 这个上升沿就是 STOP */
}

/** 发送一个字节，返回从机 ACK（1=应答）。释放 SDA 后在第 9 拍读电平。 */
static uint8_t i2c_write_byte(const SoftI2C_Bus *b, uint8_t v)
{
    for (uint8_t i = 0U; i < 8U; i++)
    {
        if ((v & 0x80U) != 0U) { SDA_H(b); } else { SDA_L(b); }
        v = (uint8_t)(v << 1);
        dly();
        SCL_H(b); dly();
        SCL_L(b); dly();
    }

    SDA_H(b); dly();
    SCL_H(b); dly();
    uint8_t ack = (SDA_READ(b) == 0U) ? 1U : 0U;
    SCL_L(b); dly();

    return ack;
}

/** 读一个字节；master_ack=1 表示本字节后主机回 ACK，0 表示回 NACK（最后一个字节）。 */
static uint8_t i2c_read_byte(const SoftI2C_Bus *b, uint8_t master_ack)
{
    uint8_t v = 0U;

    SDA_H(b);            /* 释放 SDA，交给从机驱动 */
    dly();

    for (uint8_t i = 0U; i < 8U; i++)
    {
        SCL_H(b); dly();
        v = (uint8_t)((v << 1) | SDA_READ(b));
        SCL_L(b); dly();
    }

    /* 第 9 拍：主机应答 */
    if (master_ack != 0U) { SDA_L(b); } else { SDA_H(b); }
    dly();
    SCL_H(b); dly();
    SCL_L(b); dly();
    SDA_H(b);            /* 释放 */

    return v;
}

/*==============================================================================
 * 对外接口
 *============================================================================*/
uint8_t SoftI2C_WriteBus(const SoftI2C_Bus *b, uint8_t addr8,
                         const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U))
    {
        return 0U;
    }

    uint8_t ok = 1U;

    i2c_start(b);

    if (i2c_write_byte(b, addr8) == 0U)
    {
        ok = 0U;
    }
    else
    {
        for (uint16_t i = 0U; i < len; i++)
        {
            if (i2c_write_byte(b, buf[i]) == 0U)
            {
                ok = 0U;
                break;
            }
        }
    }

    i2c_stop(b);
    return ok;
}

uint8_t SoftI2C_WriteReadBus(const SoftI2C_Bus *b, uint8_t addr8,
                             const uint8_t *wbuf, uint16_t wlen,
                             uint8_t *rbuf, uint16_t rlen)
{
    if ((wbuf == NULL) || (wlen == 0U) || (rbuf == NULL) || (rlen == 0U))
    {
        return 0U;
    }

    uint8_t ok = 1U;

    /* ---- 阶段 1：写（通常是寄存器地址） ---- */
    i2c_start(b);

    if (i2c_write_byte(b, addr8) == 0U)
    {
        ok = 0U;
    }
    else
    {
        for (uint16_t i = 0U; i < wlen; i++)
        {
            if (i2c_write_byte(b, wbuf[i]) == 0U)
            {
                ok = 0U;
                break;
            }
        }
    }

    /* ---- 阶段 2：重复起始 + 读 ---- */
    if (ok != 0U)
    {
        i2c_restart(b);

        if (i2c_write_byte(b, (uint8_t)(addr8 | 0x01U)) == 0U)
        {
            ok = 0U;
        }
        else
        {
            for (uint16_t i = 0U; i < rlen; i++)
            {
                /* 最后一字节回 NACK，其余回 ACK */
                uint8_t last = (uint8_t)((i + 1U) >= rlen);
                rbuf[i] = i2c_read_byte(b, (uint8_t)(last == 0U));
            }
        }
    }

    i2c_stop(b);
    return ok;
}

uint8_t SoftI2C_ProbeBus(const SoftI2C_Bus *b, uint8_t addr8)
{
    uint8_t ok;

    i2c_start(b);
    ok = i2c_write_byte(b, addr8);
    i2c_stop(b);

    return ok;
}

/*==============================================================================
 * OLED 专用封装（保持原有调用方式）
 *============================================================================*/
void SoftI2C_Init(void)
{
    SoftI2C_InitBus(&s_oled_bus);
}

uint8_t SoftI2C_Write(uint8_t addr8, const uint8_t *buf, uint16_t len)
{
#if BIKE_FAULT_INJECT_ENABLE
    /* 故障注入：模拟从机不响应。直接返回失败，不扰动总线。 */
    if (FaultInj_SoftI2cShouldFail() != 0U)
    {
        return 0U;
    }
#endif
    return SoftI2C_WriteBus(&s_oled_bus, addr8, buf, len);
}

uint8_t SoftI2C_BusFree(void)
{
    return SoftI2C_IsFree(&s_oled_bus);
}

uint8_t SoftI2C_BusRecover(void)
{
    return SoftI2C_Recover(&s_oled_bus);
}
