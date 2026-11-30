/**
  ******************************************************************************
  * @file    bike_app.h
  * @brief   自行车监看系统 —— FreeRTOS 任务版（4 任务 + 后台标定）
  *
  * 任务划分（优先级从高到低，configMAX_PRIORITIES = 8）：
  *   TempTask   (6)  DS18B20 温度（单总线位时序敏感）+ 任务级看门狗检查
  *                   + 硬件看门狗喂狗（仅在全部任务健康时）
  *   SensorTask (5)  独占硬件 I2C1，读 MPU6050 + Mahony 姿态解算，10 ms 节拍
  *   UiTask     (2)  报警节奏 + 测速统计 + 串口 CSV 日志（不碰 I2C）
  *   OledTask   (1)  独占软件 I2C（PB8/PB9），分页刷 OLED
  *   CalTask    (1)  MPU 静止标定（约 15 s，延时用 vTaskDelay 让出 CPU）
  *
  * 共享资源：
  *   - 硬件 I2C1 由 SensorTask 与 CalTask 使用，靠 MPU_IsCalibrating() 互斥
  *   - 软件 I2C 只由 OledTask 使用
  *   两条总线物理隔离，因此不需要互斥锁。
  ******************************************************************************
  */
#ifndef __BIKE_APP_H
#define __BIKE_APP_H

#include <stdint.h>
#include "FreeRTOS.h"

/** 创建全部任务（在 vTaskStartScheduler 之前调用一次）。 */
void Bike_App_CreateTasks(void);

/** 打印各任务栈的历史最小剩余（调用一次即可，用于核对栈深度是否够）。 */
void Bike_ReportStackWatermarks(void);

/** 供 main.c 在调度器启动前回写传感器探测结果。 */
void Bike_SetMpuOk(uint8_t ok);
void Bike_SetDsOk(uint8_t ok);
void Bike_SetDisplayOk(uint8_t ok);

#endif /* __BIKE_APP_H */
