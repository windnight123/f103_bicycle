/**
  ******************************************************************************
  * @file    alarm.h
  * @brief   声光报警：有源蜂鸣器（PA2 推挽 GPIO）+ 外接 LED（PB0）
  *
  * 有源 vs 无源蜂鸣器
  * ------------------
  * 有源蜂鸣器内部自带振荡电路，给直流电压就响，音高由器件固定，
  * 单片机只需要用 GPIO 推挽输出开关，不需要定时器输出 PWM 方波。
  * 无源蜂鸣器必须由外部给 2~5 kHz 方波才能响，改频率才能改音高。
  *
  * 本系统用鸣停节奏区分两种报警：
  *   倾角超限（可能摔倒）：急促（鸣 120 ms / 停 180 ms）
  *   车速超限：舒缓（鸣 120 ms / 停 600 ms）
  * 蜂鸣器一旦被驱动就持续鸣叫一个"鸣"阶段，不再由固件调制音高；
  * 实际音高由有源蜂鸣器自身决定。
  ******************************************************************************
  */
#ifndef __ALARM_H
#define __ALARM_H

#include <stdint.h>

/** 报警源位掩码 */
#define ALARM_SRC_NONE      0x00U
#define ALARM_SRC_TILT      0x01U   /* 倾角超限 */
#define ALARM_SRC_SPEED     0x02U   /* 车速超限 */

/** 初始化：确保蜂鸣器静音、LED 熄灭。 */
void    Alarm_Init(void);

/**
 * 主循环周期调用（建议 >= 50 Hz，决定蜂鸣器节奏的时间精度）。
 * 内部按位掩码决定是否鸣叫，并按报警源选择鸣停节奏。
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

/** 让蜂鸣器以固定音调响指定时长（非阻塞，会覆盖自动报警节奏）。 */
void    Alarm_PlayOnce(uint16_t duration_ms);

#endif /* __ALARM_H */
