/**
  ******************************************************************************
  * @file    i2c_recover.c
  * @brief   I2C 总线死锁恢复实现
  ******************************************************************************
  */
#include "i2c_recover.h"
#include "main.h"

/* PB6 = I2C1_SCL, PB7 = I2C1_SDA（见 .ioc） */
#define I2C_SCL_PORT        GPIOB
#define I2C_SCL_PIN         GPIO_PIN_6
#define I2C_SDA_PORT        GPIOB
#define I2C_SDA_PIN         GPIO_PIN_7

/* 半周期延时。恢复不需要高速，100kHz 对应 5us 半周期。
   这里用简单的循环延时（72MHz 下约 5us 相当于 360 次空转），
   之所以不用 DelayUs：恢复可能在外设异常时被调用，
   尽量少依赖其他模块。 */
static void Recover_Delay(void)
{
    for (volatile uint32_t i = 0U; i < 360U; i++)
    {
        /* 空转约 5us */
    }
}

uint8_t I2C1_IsBusFree(void)
{
    return ((hi2c1.Instance->SR2 & I2C_SR2_BUSY) == 0U) ? 1U : 0U;
}

/**
 * @brief 把 SCL/SDA 切成普通 GPIO 开漏输出，用于手动打脉冲。
 *
 * 用开漏而不是推挽：I2C 总线有上拉电阻，开漏可以安全地
 * 与从机"线或"，不会因为双方同时输出不同电平而损坏引脚。
 */
static void Pins_ToGpio(void)
{
    GPIO_InitTypeDef g = {0};

    /* 先释放 I2C 外设，否则引脚仍被复用功能占用 */
    (void)HAL_I2C_DeInit(&hi2c1);

    g.Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;      /* 开漏 */
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    /* 初始都释放（开漏输出高 = 高阻，由上拉拉高） */
    HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_SET);
    Recover_Delay();
}

/**
 * @brief 手动产生 9 个 SCL 时钟脉冲，再补一个 STOP 条件。
 *
 * 9 个脉冲的依据：I2C 一帧最多 8 个数据位 + 1 个 ACK 位。
 * 从机把这一帧走完后就会释放 SDA。
 */
static void Clock_Out_Nine(void)
{
    /* SDA 保持释放（高），让从机能把剩余的位移出去 */
    HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_SET);
    Recover_Delay();

    for (uint8_t i = 0U; i < 9U; i++)
    {
        HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_RESET);
        Recover_Delay();
        HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_SET);
        Recover_Delay();
    }

    /* STOP 条件：SCL 为高时，SDA 由低变高 */
    HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_RESET);
    Recover_Delay();
    HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_RESET);
    Recover_Delay();
    HAL_GPIO_WritePin(I2C_SCL_PORT, I2C_SCL_PIN, GPIO_PIN_SET);
    Recover_Delay();
    HAL_GPIO_WritePin(I2C_SDA_PORT, I2C_SDA_PIN, GPIO_PIN_SET);
    Recover_Delay();
}

/**
 * @brief 把引脚交还 I2C 外设并重新初始化。
 *
 * 注意：这里重建的是与 CubeMX 生成的 MX_I2C1_Init() 完全一致的参数，
 * 改 .ioc 里的 I2C 配置时要同步这里（400kHz / 7bit / 无双地址）。
 */
static void Pins_BackToI2c(void)
{
    /* 切回复用开漏 */
    GPIO_InitTypeDef g = {0};
    g.Pin   = I2C_SCL_PIN | I2C_SDA_PIN;
    g.Mode  = GPIO_MODE_AF_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    /* 重新初始化 I2C 外设（参数与 MX_I2C1_Init 一致） */
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 400000U;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0U;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;

    (void)HAL_I2C_Init(&hi2c1);
}

uint8_t I2C1_BusRecover(void)
{
    /* 总线本来就空闲，不必折腾 */
    if (I2C1_IsBusFree() != 0U)
    {
        return 1U;
    }

    Pins_ToGpio();
    Clock_Out_Nine();
    Pins_BackToI2c();

    /* 再给外设一点时间稳定 */
    for (volatile uint32_t i = 0U; i < 720U; i++) { }

    return I2C1_IsBusFree();
}
