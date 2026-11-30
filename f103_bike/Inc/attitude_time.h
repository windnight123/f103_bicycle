/**
  ******************************************************************************
  * @file    attitude_time.h
  * @brief   姿态积分专用时基（TIM4，1 ms 中断）
  *
  * 为什么需要独立时基
  * ------------------
  * 早期版本用 HAL_GetTick() + 10 ms 软时间片驱动 MPU_Update()。
  * 主循环会被 OLED 整屏刷新（约 20 ms 的阻塞式 I2C）拖住，
  * 两次采样间隔变成 10/20/30 ms 混排，且 Task_Due 把 last_ms 设成 now，
  * 节拍整体漂移。陀螺积分用"当前瞬时角速度 × 不准确的 dt"，
  * 转动时漏算的角度在回正后无法抵消。
  *
  * 实测（2026-11-07 日志）：用户只做"放正-左右转 30 度-放正"循环，
  * 每次放正后 roll 残留累计 -4.78 度，且残留符号严格跟随上一次转动方向。
  *
  * 本模块用 TIM4 产生 1 ms 中断，ISR 里只累加一个 32 位计数。
  * 无论主循环被阻塞多久，这个计数都按真实时间前进，
  * 因此 MPU_Update() 能拿到准确的 dt，角度积分不再漏算。
  *
  * 注意：不在 ISR 里读 MPU6050 —— HAL_I2C 是阻塞式的，禁止在中断上下文调用。
  *       中断只负责"计时"，I2C 读取仍在主循环里完成。
  ******************************************************************************
  */
#ifndef __ATTITUDE_TIME_H
#define __ATTITUDE_TIME_H

#include <stdint.h>
#include "main.h"

/** TIM4 句柄（供 TIM4_IRQHandler 调用 HAL_TIM_IRQHandler 用）。 */
extern TIM_HandleTypeDef s_htim4;

/** 初始化 TIM4 为 1 ms 中断时基。 */
void     AttTime_Init(void);

/** 读取自初始化以来的累计毫秒数（32 位，回绕周期约 49.7 天）。 */
uint32_t AttTime_GetMs(void);

/** 中断里累加的计数（供调试观察）。 */
extern volatile uint32_t g_att_ms_ticks;

#endif /* __ATTITUDE_TIME_H */
