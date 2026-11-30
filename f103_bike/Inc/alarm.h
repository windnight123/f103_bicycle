/**
  ******************************************************************************
  * @file    alarm.h
  * @brief   声光报警：无源蜂鸣器（TIM2_CH3 PWM）+ LED（PC13）
  *
  * 无源 vs 有源蜂鸣器
  * ------------------
  * 无源蜂鸣器内部没有振荡电路，必须由外部给它一个方波才响，
  * 方波的频率决定音高。这就是需要 PWM 的原因：
  *   有源蜂鸣器：给电就响，频率固定，只能用 GPIO 开关；
  *   无源蜂鸣器：必须给 2~5 kHz 方波，改频率就能改音色。
  *
  * 本系统用不同音高区分两种报警：
  *   2700 Hz 急促（鸣 120 ms / 停 180 ms）-> 倾角超限（可能摔倒）
  *   1800 Hz 舒缓（鸣 120 ms / 停 600 ms）-> 车速超限
  *
  * PWM 参数
  * --------
  * TIM2 时钟 72 MHz，预分频 71 -> 计数频率 1 MHz。
  * 周期寄存器 = 1000 - 1，即 1 MHz / 1000 = 1 kHz 的 PWM 底频。
  * 要出 f Hz 的方波，需要把周期改成 1 MHz / f - 1，并让占空比 50%
  * （因为蜂鸣器要的是对称方波，占空比 50% 时音量最大）。
  * 这里不用"固定周期改占空比"，因为那样频率被锁死在 1 kHz。
  ******************************************************************************
  */
#ifndef __ALARM_H
#define __ALARM_H

#include <stdint.h>

/** 报警源位掩码 */
#define ALARM_SRC_NONE      0x00U
#define ALARM_SRC_TILT      0x01U   /* 倾角超限 */
#define ALARM_SRC_SPEED     0x02U   /* 车速超限 */

/** 初始化：启动 PWM、LED 熄灭。 */
void    Alarm_Init(void);

/**
 * 主循环周期调用（建议 >= 50 Hz，决定蜂鸣器节奏的时间精度）。
 * 内部按位掩码决定是否鸣叫、用哪个音高。
 */
void    Alarm_Task(uint32_t now_ms);

/**
 * 设置当前报警源。传 ALARM_SRC_NONE 表示全部正常。
 * 由应用层每轮根据传感器值算好后写入。
 */
void    Alarm_SetSource(uint8_t src_mask);

/** 当前报警源掩码。 */
uint8_t Alarm_GetSource(void);

/** 是否正在报警（供显示用）。 */
uint8_t Alarm_IsActive(void);

/** 直接控制 LED（调试用）。 */
void    Alarm_SetLed(uint8_t on);

/** 让蜂鸣器以指定频率响指定时长（非阻塞，会覆盖自动报警音）。 */
void    Alarm_PlayOnce(uint16_t freq_hz, uint16_t duration_ms);

#endif /* __ALARM_H */
