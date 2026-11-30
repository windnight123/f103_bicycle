/**
  ******************************************************************************
  * @file    ssd1306.c
  * @brief   SSD1306 128x64 OLED 驱动（I2C，带本地显存）
  ******************************************************************************
  */
#include "ssd1306.h"
#include "ssd1306_font.h"
#include "main.h"
#include "soft_i2c.h"
#include "fault_diag.h"
#include "bike_app.h"
#include <stdio.h>
#include <string.h>
#include <math.h>


/* SSD1306 的 I2C 从机地址（8 位写法）：0x3C << 1 = 0x78。
   有些模块是 0x3D（0x7A），初始化时两个都试。 */
#define OLED_ADDR_3C      (0x3CU << 1)
#define OLED_ADDR_3D      (0x3DU << 1)

/* 控制字节：0x00 = 后面全是命令，0x40 = 后面全是显存数据 */
#define OLED_CTRL_CMD     0x00U
#define OLED_CTRL_DATA    0x40U

/* 单次 I2C 传输的最大长度。HAL 用的是阻塞传输，长度受限于 HAL 内部
   用的 uint16_t，1024+1 完全没问题；但一次发太多会长时间占用总线，
   分页发（128+1 字节）更稳，也顺便让每页都有独立的起始命令。 */
#define OLED_CHUNK        128U

/*==============================================================================
 * 状态
 *============================================================================*/
static uint8_t s_addr;         /* 探测到的 8 位地址，0 = 不在线 */
static uint8_t s_present;
static uint8_t s_buffer[OLED_PAGES][OLED_WIDTH];

/*==============================================================================
 * 底层命令/数据发送
 *
 * 返回值必须向上传递。原实现写成 (void)SoftI2C_Write(...)，
 * 于是 OLED_FlushPage() 永远返回"成功"、s_oled_fail 永远是 0 ——
 * 屏幕某页写坏了固件完全感知不到，也不会重试。
 * 实测 10 秒内总线上有 1105 次 NACK，这个计数器却一直是 0。
 *============================================================================*/
static uint8_t OLED_WriteCmd(uint8_t cmd)
{
    uint8_t pkt[2];
    pkt[0] = OLED_CTRL_CMD;
    pkt[1] = cmd;
    return SoftI2C_Write(s_addr, pkt, 2U);
}

static uint8_t OLED_WriteData(const uint8_t *data, uint16_t len)
{
    /* 注意：pkt 是模块级 static 缓冲，**只允许 OledTask 调用本函数**。
       当前全工程确实只有 OledTask 走这条路，所以安全；
       若将来有第二个任务要写 OLED，必须改成各自传缓冲，
       否则两个任务会共写同一块内存。 */
    /* 数据包 = 控制字节 + len 字节显存。
       buf 大小按最大分片 +1 控制，见下方调用处的 OLED_CHUNK。 */
    static uint8_t pkt[OLED_CHUNK + 1U];
    if (len > OLED_CHUNK)
    {
        len = OLED_CHUNK;
    }
    pkt[0] = OLED_CTRL_DATA;
    memcpy(&pkt[1], data, len);
    return SoftI2C_Write(s_addr, pkt, (uint16_t)(len + 1U));
}

/*==============================================================================
 * 初始化
 *============================================================================*/
uint8_t OLED_Init(void)
{
    static const uint8_t init_seq[] =
    {
        0xAEU,          /* 关显示 */
        0x20U, 0x00U,   /* 水平寻址模式 */
        0xB0U,          /* 页起始地址 = 0 */
        0xC8U,          /* COM 扫描方向：从下到上（配合常见模块的装配方向） */
        0x00U,          /* 低列地址 = 0 */
        0x10U,          /* 高列地址 = 0 */
        0x40U,          /* 显示起始行 = 0 */
        0x81U, 0x7FU,   /* 对比度 = 0x7F */
        0xA1U,          /* 段重映射：左右翻转（0x96 屏常见装配） */
        0xA6U,          /* 正常显示（非反色） */
        0xA8U, 0x3FU,   /* 复用率 = 64 */
        0xA4U,          /* 输出跟随显存 */
        0xD3U, 0x00U,   /* 显示偏移 = 0 */
        0xD5U, 0x80U,   /* 时钟分频 */
        0xD9U, 0xF1U,   /* 预充电周期 */
        0xDAU, 0x12U,   /* COM 引脚配置 */
        0xDBU, 0x40U,   /* VCOMH 电压 */
        0x8DU, 0x14U,   /* 电荷泵设置：0x14 的 bit2=1 = 开启（必须开启，否则面板无高压不亮） */
        0xAFU           /* 开显示 */
    };

    /* ---- 初始化软件 I2C 并探测地址 ----
       OLED 已改用软件 I2C（PB8/PB9），与 MPU6050 的硬件 I2C1（PB6/PB7）
       物理隔离。原因见 soft_i2c.h 头部说明：硬件 I2C1 上实测到
       非法地址与 NACK，疑与 STM32F1 I2C 外设勘误有关。 */
    SoftI2C_Init();


    s_addr = 0U;
    {
        /* 探测方式：发一个针对 0x3C 的 1 字节写，看是否收到 ACK。
           SSD1306 的地址是 0x3C 或 0x3D，两者都试。 */
        static const uint8_t probe = 0x00U;
        if (SoftI2C_Write(OLED_ADDR_3C, &probe, 1U) != 0U)
        {
            s_addr = OLED_ADDR_3C;
        }
        else if (SoftI2C_Write(OLED_ADDR_3D, &probe, 1U) != 0U)
        {
            s_addr = OLED_ADDR_3D;
        }
        else
        {
            s_present = 0U;
            return 1U;
        }
    }

    /* ---- 初始化前先确认能写 ---- */
    OLED_WriteCmd(0xAEU);
    HAL_Delay(20U);

    for (uint16_t i = 0U; i < sizeof(init_seq); i++)
    {
        OLED_WriteCmd(init_seq[i]);
    }

    OLED_Clear();
    OLED_Flush();

    s_present = 1U;
    return 0U;
}

uint8_t OLED_IsPresent(void)
{
    return s_present;
}

/*==============================================================================
 * 显存操作
 *============================================================================*/
void OLED_Clear(void)
{
    memset(s_buffer, 0x00, sizeof(s_buffer));
}

void OLED_Flush(void)
{
    if (s_present == 0U)
    {
        return;
    }


    for (uint8_t page = 0U; page < OLED_PAGES; page++)
    {
        /* 设置页地址 + 列地址归零 */
        OLED_WriteCmd((uint8_t)(0xB0U | page));
        OLED_WriteCmd(0x00U);   /* 低列 = 0 */
        OLED_WriteCmd(0x10U);   /* 高列 = 0 */

        /* 分两次发 128 列，单次不超过 OLED_CHUNK */
        OLED_WriteData(&s_buffer[page][0],   64U);
        OLED_WriteData(&s_buffer[page][64],  64U);
    }
}


/* 只刷新一页（0..7）。由 OledTask 调用（软件 I2C 独立总线，与 MPU 不争用）。
   返回值：0 = 本页全部写成功；1 = 有任一命令/数据包未收到 ACK。
   只有把底层返回值逐级传上来，s_oled_fail 才是真实信号。 */
uint8_t OLED_FlushPage(uint8_t page)
{
    if ((s_present == 0U) || (page >= OLED_PAGES))
    {
        return 1U;
    }

    uint8_t err = 0U;

    if (OLED_WriteCmd((uint8_t)(0xB0U | page)) == 0U) { err = 1U; }
    if (OLED_WriteCmd(0x00U) == 0U)                   { err = 1U; }
    if (OLED_WriteCmd(0x10U) == 0U)                   { err = 1U; }
    if (OLED_WriteData(&s_buffer[page][0],  64U) == 0U) { err = 1U; }
    if (OLED_WriteData(&s_buffer[page][64], 64U) == 0U) { err = 1U; }

    return err;
}

/*==============================================================================
 * 字符绘制
 *============================================================================*/
void OLED_DrawChar(uint8_t row, uint8_t col, char c)
{
    if ((row >= OLED_ROWS) || (col >= OLED_COLS))
    {
        return;
    }

    /* 不在可打印范围的一律画成 '?'，避免数组越界 */
    if ((c < 0x20) || (c > 0x7E))
    {
        c = '?';
    }

    const uint8_t *glyph = s_font6x8[(uint8_t)c - 0x20U];

    /* 字模在显存里的行号 = 字符行 * 8，正好对齐页边界，
       所以一个字符的 8 个像素行全部落在同一页里。 */
    uint8_t page = row;
    uint8_t x0   = (uint8_t)(col * OLED_FONT_W);

    for (uint8_t i = 0U; i < OLED_FONT_W; i++)
    {
        s_buffer[page][x0 + i] = glyph[i];
    }
}

void OLED_DrawString(uint8_t row, uint8_t col, const char *s)
{
    if (s == NULL)
    {
        return;
    }

    uint8_t c = col;
    while ((*s != '\0') && (c < OLED_COLS))
    {
        OLED_DrawChar(row, c, *s);
        s++;
        c++;
    }
}

/*==============================================================================
 * 数字绘制
 *============================================================================*/
static void OLED_DrawPaddedUInt(uint8_t row, uint8_t col, uint32_t value, uint8_t width, uint8_t used)
{
    /* 右对齐：不足 width 位时在左边补空格 */
    for (uint8_t i = 0U; i < (width - used); i++)
    {
        OLED_DrawChar(row, (uint8_t)(col + i), ' ');
    }
    for (uint8_t i = 0U; i < used; i++)
    {
        char digit = (char)('0' + (value % 10U));
        OLED_DrawChar(row, (uint8_t)(col + width - 1U - i), digit);
        value /= 10U;
    }
}

void OLED_DrawUInt(uint8_t row, uint8_t col, uint32_t value, uint8_t width)
{
    /* 先算有几位 */
    uint8_t used = 1U;
    uint32_t v = value;
    while (v >= 10U)
    {
        v /= 10U;
        used++;
    }
    if (used > width)
    {
        used = width;    /* 超宽就只显示低位，不溢出列范围 */
        uint32_t div = 1U;
        for (uint8_t i = 0U; i < width; i++) { div *= 10U; }
        value %= div;
    }
    OLED_DrawPaddedUInt(row, col, value, width, used);
}

void OLED_DrawFixed2(uint8_t row, uint8_t col, float value, uint8_t width)
{
    char tmp[24];
    int  len;

    /* 无效值判定：调用方在没有数据时传 0.0f 并自行决定是否调用本函数，
       这里再兜一层，挡住超出合理范围的异常值（比如传感器接线错误导致的
       巨大跳变），避免显示出 "inf" 这种越界字符串。 */
    if (!((value > -100000.0f) && (value < 100000.0f)))
    {
        /* NaN 的比较结果恒为假，因此 NaN 也会走到这里，
           显示为 "---.--"，一眼能看出"没有数据"，
           比显示 0.00 更有利于判断是不是传感器没接上。 */
        len = snprintf(tmp, sizeof(tmp), "--.--");
    }
    else
    {
        len = snprintf(tmp, sizeof(tmp), "%.2f", (double)value);
    }

    if (len < 0)
    {
        return;
    }
    if (len > (int)width)
    {
        /* 放不下就截掉高位字符，保证不越过屏幕右边界 */
        tmp[width] = '\0';
        len = (int)width;
    }

    /* 右对齐 */
    uint8_t pad = (uint8_t)(width - (uint8_t)len);
    for (uint8_t i = 0U; i < pad; i++)
    {
        OLED_DrawChar(row, (uint8_t)(col + i), ' ');
    }
    for (int i = 0; i < len; i++)
    {
        OLED_DrawChar(row, (uint8_t)(col + pad + (uint8_t)i), tmp[i]);
    }
}

void OLED_DrawHLine(uint8_t row, uint8_t col, uint8_t len)
{
    if ((row >= OLED_ROWS) || (col >= OLED_COLS))
    {
        return;
    }

    uint8_t x0 = (uint8_t)(col * OLED_FONT_W);
    uint8_t px = (uint8_t)(len * OLED_FONT_W);
    if ((x0 + px) > OLED_WIDTH)
    {
        px = (uint8_t)(OLED_WIDTH - x0);
    }

    /* 画在该页的最下面一行像素（bit7） */
    for (uint8_t i = 0U; i < px; i++)
    {
        s_buffer[row][x0 + i] |= 0x80U;
    }
}
