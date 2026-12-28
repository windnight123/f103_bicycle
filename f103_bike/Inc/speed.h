/**
  ******************************************************************************
  * @file    speed.h
  * @brief   A3144 霍尔开关测速测里程
  *
  * 原理
  * ----
  * A3144 是开关型霍尔传感器：磁铁靠近输出拉低，离开输出放高，内部带
  * 施密特触发器和开集输出，非常适合直接接 MCU。模块一般是 3 线
  * （VCC / GND / DO），我们只接 DO。
  *
  * DO 上拉后接 PA1，配置成下降沿外部中断（GPIO_MODE_IT_FALLING）。
  * 车轮每转一圈（磁铁经过传感器一次）产生一个下降沿：
  *   1. 累计里程 += 2 * π * R（一圈的周长）
  *   2. 用两次中断的时间差算瞬时速度 v = 周长 / 时间差
  *
  * 为什么用 DWT 内核周期计数器而不是定时器
  * ------------------------------------------
  * STM32F103C8T6 属于中容量产品线，可用定时器是 TIM1/TIM2/TIM3/TIM4，
  * 其中**只有 TIM2 是 32 位**（TIM3/TIM4 是 16 位）。
  * 16 位定时器在 1 MHz 下只有 65.5 ms 量程，而车轮转一圈要几百毫秒
  * 到几秒，计数器必然多次回绕；用 32 位无符号相减算时间差时，跨越
  * 回绕点会得到巨额数值，速度直接算飞。
  * 早先担心 TIM3/TIM4 的 16 位回绕，而 DWT 方案已实测可用，继续沿用。
  *
  * 因此改用 Cortex-M3 内核自带的 DWT->CYCCNT：
  *   - 32 位，每 CPU 周期加 1，72 MHz 下 2^32 个周期 ≈ 59.65 s 回绕；
  *   - 不占定时器、不需要中断、读取只是一条 load。
  *
  * ★ 回绕必须在【周期域】处理 ★
  * CYCCNT 的模数是 2^32 个【周期】。若先除以 72 变成微秒、再让中断里做
  * uint32 相减，模数就变成了 2^32/72 µs，与减法宽度（2^32）不一致：
  * 每 59.65 s 跨过回绕点的那一个脉冲会算出巨额周期、速度归零
  * （2026-11-14 实测 per_us=4236225726，应显示 8.20 km/h 实显 0.00）。
  * 所以中断里保存原始周期计数（Speed_Cycles），先相减再换算微秒。
  * 正确性前提是真实间隔 < 59.65 s，8 s 的停车判定满足该前提。
  *
  * 代价是先要使能 DEMCR.TRCENA 与 DWT.CTRL.CYCCNTENA（见 Speed_Init）。
  ******************************************************************************
  */
#ifndef __SPEED_H
#define __SPEED_H

#include <stdint.h>

/* 车轮半径：唯一需要修改的量（要求.txt 第 9 条）。
   默认值来自 bike_config.h，运行期可直接赋值改掉，立即生效。 */
extern float    g_bike_wheel_radius_mm;

/* 运行时报警阈值（同样可在调试器里直接改） */
extern float    g_bike_tilt_alarm_deg;
extern float    g_bike_speed_alarm_kmh;

/** 初始化：启动 TIM3 微秒计数、挂上 EXTI1 中断。 */
void    Speed_Init(void);

/** 主循环轮询调用：处理停车判定、滑动平均。 */
void    Speed_Task(uint32_t now_ms);

/** 当前瞬时速度，保留两位小数（km/h）。 */
float   Speed_GetKmh(void);

/** 累计里程（米）。 */
float   Speed_GetDistanceM(void);

/** 累计霍尔脉冲数（圈数）。 */
uint32_t Speed_GetRevolutions(void);

/** 最近一圈的周期（微秒），0 表示停车或数据无效。 */
uint32_t Speed_GetLastPeriodUs(void);

/** 程序启动以来收到的脉冲总数，含被判为抖动而丢弃的（诊断用）。 */
uint32_t Speed_GetRawPulses(void);

/** 被判为抖动丢弃的脉冲数（诊断用）。 */
uint32_t Speed_GetGlitchDropped(void);

/** 供 EXTI1 中断服务程序调用。 */
void    Speed_OnHallEdge(void);

/** 清零里程与统计。 */
void    Speed_Reset(void);

/** 读取微秒时间戳（32 位，59.65 s 回绕）。仅供延时类用途（DS18B20 位时序）；
 *  霍尔测速的时间差不要用它，改用 Speed_Cycles() 在周期域相减。 */
uint32_t Speed_Micros(void);

/** 读取原始内核周期计数（32 位，59.65 s 回绕）。霍尔测速用它做时间差。 */
uint32_t Speed_Cycles(void);

#endif /* __SPEED_H */
