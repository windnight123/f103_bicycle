/**
  ******************************************************************************
  * @file    ds18b20.c
  * @brief   DS18B20 单总线驱动
  ******************************************************************************
  */
#include "ds18b20.h"
#include "bike_config.h"
#include "main.h"
#include "attitude_time.h"
#include <math.h>

/* 微秒时基来自 speed.c 的 DWT->CYCCNT（不是 TIM3，注释已更正） */
extern uint32_t Speed_Micros(void);

/*==============================================================================
 * 引脚
 *============================================================================*/
#define DQ_PORT        GPIOA
#define DQ_PIN         GPIO_PIN_0

/* 引脚方向切换 ------------------------------------------------------------
 * 开漏输出高 = 高阻释放，线由外部上拉拉高，也就是"总线空闲"。
 * 读的时候也保持开漏输出高（释放），此时读 IDR 得到的就是线上的实际电平。
 * 这样只需要在两个状态间切换，比"输出<->输入"来回改 CFG 更简单可靠。 */
static void DQ_Low(void)
{
    /* 开漏输出写 0：把线拉到 GND */
    HAL_GPIO_WritePin(DQ_PORT, DQ_PIN, GPIO_PIN_RESET);
}

static void DQ_Release(void)
{
    /* 开漏输出写 1：不驱动，靠外部上拉回到高 */
    HAL_GPIO_WritePin(DQ_PORT, DQ_PIN, GPIO_PIN_SET);
}

static uint8_t DQ_Read(void)
{
    return (HAL_GPIO_ReadPin(DQ_PORT, DQ_PIN) == GPIO_PIN_SET) ? 1U : 0U;
}

/*==============================================================================
 * 精确微秒延时（基于 DWT->CYCCNT 的 CPU 周期计数）
 *============================================================================*/
static void DelayUs(uint16_t us)
{
    uint32_t start = Speed_Micros();
    /* 用无符号差比较，计数器回绕也正确 */
    while ((Speed_Micros() - start) < (uint32_t)us)
    {
        /* 空等 */
    }
}

/*==============================================================================
 * 状态
 *============================================================================*/
/* 跨任务读取：TempTask 写、UiTask（日志）读，需 volatile */
static volatile uint8_t   s_present;
static volatile float     s_last_c;
static uint32_t  s_conv_start_ms;
static uint8_t   s_conv_pending;
static volatile uint32_t  s_ok_count;
static volatile uint32_t  s_err_count;

/*==============================================================================
 * 初始化：PA0 重配为开漏输出
 *============================================================================*/
ds_result_t DS18B20_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    g.Pin   = DQ_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;   /* 开漏：低=拉住，高=释放 */
    g.Pull  = GPIO_PULLUP;           /* 芯片内部再补一个弱上拉，没有外部上拉也能勉强工作 */
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DQ_PORT, &g);

    DQ_Release();
    HAL_Delay(2U);

    s_last_c        = 0.0f;
    s_conv_pending  = 0U;
    s_ok_count      = 0U;
    s_err_count     = 0U;

    /* 复位一次看有没有器件应答 */
    s_present = (DS18B20_Reset() == 1U) ? 1U : 0U;

    return (s_present != 0U) ? DS_OK : DS_ERR_NO_DEVICE;
}

/*==============================================================================
 * 复位脉冲 + 存在应答检测
 *
 * 时序（标准速度）：
 *   主机拉低 >= 480 us  ->  释放  ->  等 15~60 us  ->  采样
 *   从机若在，会在 15~60 us 内把线拉低 60~240 us。
 * 这里采样窗口取 200 us，在窗口内检测到低电平即认为有器件。
 *============================================================================*/
uint8_t DS18B20_Reset(void)
{
    uint8_t presence = 0U;

    DQ_Release();
    DelayUs(5U);

    /* 拉低 480 us */
    DQ_Low();
    DelayUs(480U);

    /* 释放，等从机应答 */
    DQ_Release();
    DelayUs(70U);

    /* 此时从机应该还拉着低电平 */
    if (DQ_Read() == 0U)
    {
        presence = 1U;
    }

    /* 等应答脉冲结束（最长 240 us），避免影响后续时隙 */
    DelayUs(240U);

    DQ_Release();
    return presence;
}

/*==============================================================================
 * 写一个位 / 一个字节
 *
 * 写 1：拉低 1~15 us 后立刻释放，总时隙 >= 60 us
 * 写 0：拉低 >= 60 us 再释放
 *============================================================================*/
static void DS18B20_WriteBit(uint8_t bit)
{
    if (bit != 0U)
    {
        DQ_Low();
        DelayUs(2U);        /* 1~15 us 的低电平 */
        DQ_Release();
        DelayUs(60U);       /* 补足时隙 */
    }
    else
    {
        DQ_Low();
        DelayUs(60U);       /* >= 60 us 的低电平 */
        DQ_Release();
        DelayUs(2U);        /* 恢复时间 */
    }
}

static void DS18B20_WriteByte(uint8_t byte)
{
    for (uint8_t i = 0U; i < 8U; i++)
    {
        DS18B20_WriteBit(byte & 0x01U);
        byte >>= 1;         /* 低位先发 */
    }
}

/*==============================================================================
 * 读一个位 / 一个字节
 *
 * 主机拉低 >= 1 us 后释放，从机在 15 us 内把线拉低表示 0，保持高表示 1。
 * 主机必须在拉低开始后约 15 us 内采样。
 *============================================================================*/
static uint8_t DS18B20_ReadBit(void)
{
    uint8_t bit;

    DQ_Low();
    DelayUs(2U);
    DQ_Release();

    DelayUs(10U);           /* 采样点：拉低沿之后约 12 us，正好在 15 us 窗口内 */
    bit = DQ_Read();

    DelayUs(50U);           /* 补足 60 us 时隙 */
    return bit;
}

static uint8_t DS18B20_ReadByte(void)
{
    uint8_t byte = 0U;
    for (uint8_t i = 0U; i < 8U; i++)
    {
        byte >>= 1;                        /* 低位先到，先收的值后面往右移 */
        if (DS18B20_ReadBit() != 0U)
        {
            byte |= 0x80U;
        }
    }
    return byte;
}

/*==============================================================================
 * CRC8（Dallas/Maxim 多项式 x^8 + x^5 + x^4 + 1）
 *============================================================================*/
static uint8_t DS18B20_Crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0U;
    for (uint8_t i = 0U; i < len; i++)
    {
        uint8_t b = data[i];
        for (uint8_t b_i = 0U; b_i < 8U; b_i++)
        {
            uint8_t mix = (uint8_t)((crc ^ b) & 0x01U);
            crc >>= 1;
            if (mix != 0U)
            {
                crc ^= 0x8CU;
            }
            b >>= 1;
        }
    }
    return crc;
}

/*==============================================================================
 * 命令
 *============================================================================*/
#define DS_CMD_SKIP_ROM     0xCCU   /* 总线上只有一个器件时跳过 ROM 匹配 */
#define DS_CMD_CONVERT_T    0x44U   /* 启动一次温度转换 */
#define DS_CMD_READ_SCRATCH 0xBEU   /* 读 9 字节暂存器 */

ds_result_t DS18B20_StartConversion(void)
{
    if (DS18B20_Reset() == 0U)
    {
        s_err_count++;
        s_present = 0U;
        return DS_ERR_NO_DEVICE;
    }

    s_present = 1U;

    DS18B20_WriteByte(DS_CMD_SKIP_ROM);
    DS18B20_WriteByte(DS_CMD_CONVERT_T);

    s_conv_start_ms = AttTime_GetMs();
    s_conv_pending  = 1U;

    return DS_OK;
}

uint8_t DS18B20_ConversionDone(uint32_t now_ms)
{
    if (s_conv_pending == 0U)
    {
        return 0U;
    }
    return ((now_ms - s_conv_start_ms) >= BIKE_DS18B20_CONV_MS) ? 1U : 0U;
}

uint8_t DS18B20_IsPending(void)
{
    return s_conv_pending;
}

ds_result_t DS18B20_ReadCelsius(float *out_c)
{
    uint8_t sp[9];

    if (out_c == NULL)
    {
        return DS_ERR_RANGE;
    }

    if (DS18B20_Reset() == 0U)
    {
        s_err_count++;
        s_present = 0U;
        return DS_ERR_NO_DEVICE;
    }

    DS18B20_WriteByte(DS_CMD_SKIP_ROM);
    DS18B20_WriteByte(DS_CMD_READ_SCRATCH);

    for (uint8_t i = 0U; i < 9U; i++)
    {
        sp[i] = DS18B20_ReadByte();
    }

    s_conv_pending = 0U;

    if (DS18B20_Crc8(sp, 8U) != sp[8])
    {
        s_err_count++;
        return DS_ERR_CRC;
    }

    /* 温度是 16 位有符号、分辨率 0.0625 °C，低字节在前 */
    int16_t raw = (int16_t)(((uint16_t)sp[1] << 8) | sp[0]);
    float   c   = (float)raw * 0.0625f;

    if ((c < -55.0f) || (c > 125.0f))
    {
        s_err_count++;
        return DS_ERR_RANGE;
    }

    s_last_c  = c;
    s_present = 1U;
    s_ok_count++;
    *out_c = c;

    return DS_OK;
}

/*==============================================================================
 * 读取接口
 *============================================================================*/
uint8_t DS18B20_IsPresent(void)
{
    return s_present;
}

float DS18B20_GetLastCelsius(void)
{
    return s_last_c;
}

uint32_t DS18B20_GetOkCount(void)
{
    return s_ok_count;
}

uint32_t DS18B20_GetErrCount(void)
{
    return s_err_count;
}
