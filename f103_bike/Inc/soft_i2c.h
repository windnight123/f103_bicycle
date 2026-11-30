/**
  ******************************************************************************
  * @file    soft_i2c.h
  * @brief   软件模拟 I2C（支持多条独立总线）
  *
  * 为什么需要两条软件 I2C
  * ----------------------
  * 本工程最初 MPU6050 用硬件 I2C1、SSD1306 用软件 I2C（PB8/PB9）。
  * 2026-11-12 用逻辑分析仪抓到硬件 I2C1 的故障现场：
  *
  *   重复起始之后、地址字节第 5 位时，**SCL 停止翻转 710 ms**，
  *   期间 SDA 保持低电平；外设 BUSY 标志卡住，HAL 只能靠超时返回。
  *   单次失败约 35 ms，连续 20 次失败才触发总线恢复。
  *   30 分钟长测出现 19 次，全部靠 I2C1_BusRecover() 救回。
  *
  * 这是 STM32F1 硬件 I2C 的已知勘误（BUSY 卡死一类），
  * 与从机和接线都无关（19 次里有 17 次发生在板子静止时）。
  *
  * 因此把 MPU6050 也改成软件 I2C —— 与 OLED 相同的位翻转实现，
  * 完全绕开硬件外设勘误。两条总线各自独立，互不影响。
  *
  * 引脚（复用原来的硬件 I2C1 引脚，不需要重新接线）
  * -------------------------------------------------
  *   MPU : PB6 = SCL, PB7 = SDA   （原 I2C1_SCL/SDA）
  *   OLED: PB8 = SCL, PB9 = SDA
  *
  * 速率约 100 kHz。软件 I2C 对延时不敏感（只有最大速率限制）。
  ******************************************************************************
  */
#ifndef __SOFT_I2C_H
#define __SOFT_I2C_H

#include <stdint.h>
#include "main.h"

/** 一条软件 I2C 总线的引脚描述。 */
typedef struct
{
    GPIO_TypeDef *scl_port;
    uint16_t      scl_pin;
    GPIO_TypeDef *sda_port;
    uint16_t      sda_pin;
} SoftI2C_Bus;

/*==============================================================================
 * 通用总线接口（参数化，可实例化多条总线）
 *============================================================================*/

/** 把该总线的 SCL/SDA 配成开漏输出并释放总线。 */
void SoftI2C_InitBus(const SoftI2C_Bus *b);

/**
 * @brief 向从机写一串字节。
 * @param addr8 已左移的 8 位写地址（例如 OLED 0x3C<<1 = 0x78）
 * @return 1 = 全部 ACK；0 = 有字节未应答
 */
uint8_t SoftI2C_WriteBus(const SoftI2C_Bus *b, uint8_t addr8,
                         const uint8_t *buf, uint16_t len);

/**
 * @brief 先写后读（寄存器读），中间用重复起始。
 *
 * 典型用法：写 1 字节寄存器地址，然后重复起始 + 读 N 字节
 * （MPU6050 的 14 字节数据就是这样读的）。
 *
 * @return 1 = 成功（写与读全部 ACK）；0 = 失败
 */
uint8_t SoftI2C_WriteReadBus(const SoftI2C_Bus *b, uint8_t addr8,
                             const uint8_t *wbuf, uint16_t wlen,
                             uint8_t *rbuf, uint16_t rlen);

/** 探测：发地址看是否 ACK（不读写数据）。@return 1 = 器件在线 */
uint8_t SoftI2C_ProbeBus(const SoftI2C_Bus *b, uint8_t addr8);

/** 总线是否空闲：SCL 与 SDA 必须都为高。 @return 1 = 空闲 */
uint8_t SoftI2C_IsFree(const SoftI2C_Bus *b);

/** 卡死时打 9 个时钟 + STOP 复位从机。 @return 1 = 恢复后空闲 */
uint8_t SoftI2C_Recover(const SoftI2C_Bus *b);

/*==============================================================================
 * OLED 专用接口（保持原有调用方式，内部使用 OLED 总线实例）
 *============================================================================*/

void    SoftI2C_Init(void);
uint8_t SoftI2C_Write(uint8_t addr8, const uint8_t *buf, uint16_t len);
uint8_t SoftI2C_BusFree(void);
uint8_t SoftI2C_BusRecover(void);

#endif /* __SOFT_I2C_H */
