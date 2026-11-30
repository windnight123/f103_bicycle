/**
  ******************************************************************************
  * @file    ssd1306.h
  * @brief   0.96 寸 SSD1306 OLED（128x64，I2C 接口）
  *
  * 接线
  * ----
  *   VCC -> 3V3, GND -> GND, SCL -> PB6, SDA -> PB7
  *   与 MPU6050 共用 I2C1 总线（地址不同：OLED 0x78，MPU 0xD0）。
  *
  * 缓冲策略
  * --------
  * 本驱动在 RAM 里维护一块 128x64/8 = 1024 字节的显存，所有绘图都作用在
  * 缓冲上，最后 OLED_Flush() 一次性推给屏幕。这样：
  *   1. 绘图过程中屏幕不闪（对比每画一个点就发 I2C）；
  *   2. I2C 传输集中在一次连续写（128 字节一页，共 8 页）。
  * F103C8 有 20 KB RAM，1 KB 显存的开销可以接受。
  ******************************************************************************
  */
#ifndef __SSD1306_H
#define __SSD1306_H

#include <stdint.h>

/* 屏幕尺寸 */
#define OLED_WIDTH      128U
#define OLED_HEIGHT     64U
#define OLED_PAGES      (OLED_HEIGHT / 8U)     /* 8 页 */

/* 字号：只提供 6x8，一屏 21 字符 x 8 行，够放速度/里程/温度/倾角 */
#define OLED_FONT_W     6U
#define OLED_FONT_H     8U
#define OLED_COLS       (OLED_WIDTH / OLED_FONT_W)    /* 21 */
#define OLED_ROWS       (OLED_HEIGHT / OLED_FONT_H)   /* 8  */

/** 初始化面板（发初始化命令序列）。返回 0 成功。 */
uint8_t OLED_Init(void);

/** 清空显存（还需要 Flush 才上屏）。 */
void    OLED_Clear(void);

/** 把整块显存推到屏幕。 */
void    OLED_Flush(void);
/** 只刷新一页（0..7）。DisplayTask 分页调用，避免长时间占用 I2C。 */
uint8_t OLED_FlushPage(uint8_t page);

/**
 * 在指定字符位置画字符串。
 * row: 0..7，col: 0..20，超出范围的字符自动截断。
 */
void    OLED_DrawString(uint8_t row, uint8_t col, const char *s);

/** 画一个 ASCII 字符。 */
void    OLED_DrawChar(uint8_t row, uint8_t col, char c);

/**
 * 画无符号整数，右对齐到 width 个字符（左侧补空格）。
 * 用于让数字在刷新时不左右跳动。
 */
void    OLED_DrawUInt(uint8_t row, uint8_t col, uint32_t value, uint8_t width);

/**
 * 画带两位小数的定点数（比如 12.34），右对齐到 width 个字符。
 * 负数前面带 '-'。
 */
void    OLED_DrawFixed2(uint8_t row, uint8_t col, float value, uint8_t width);

/** 横向进度/分隔线（画在 row 对应页的最后一行像素）。 */
void    OLED_DrawHLine(uint8_t row, uint8_t col, uint8_t len);

/** 初始化时的 I2C 应答探测结果，1 = 屏幕在线。 */
uint8_t OLED_IsPresent(void);

#endif /* __SSD1306_H */
