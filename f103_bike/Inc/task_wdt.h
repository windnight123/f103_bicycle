/**
  ******************************************************************************
  * @file    task_wdt.h
  * @brief   任务级看门狗：定位"逻辑卡死"
  *
  * 背景
  * ----
  * 本工程出现过"运行一段时间后串口停、屏幕冻、无任何 FAULT 输出"的问题。
  * 实测 CFSR/HFSR 全为 0，说明不是硬件异常，而是**逻辑卡死**——
  * CPU 在空转，但某个高优先级任务占住了它，低优先级任务（显示、日志）
  * 永远拿不到 CPU。
  *
  * 这类故障的难点是"什么都看不到"。本模块的做法：
  *   1. 每个任务每轮循环给自己的心跳计数 +1；
  *   2. 由**优先级最高的任务**（TempTask，prio 6）定期检查；
  *   3. 发现某任务心跳停滞超过阈值，立即把任务名和停滞时长打到串口。
  *
  * 为什么检测者必须是最高优先级任务
  * --------------------------------
  * 如果卡死的是 AttitudeTask（prio 5），而检测者优先级更低，
  * 它自己就抢不到 CPU，检测形同虚设。TempTask 是 prio 6，
  * 唯一可能饿死它的是中断级故障（那会走 HardFault 路径，另有诊断）。
  ******************************************************************************
  */
#ifndef __TASK_WDT_H
#define __TASK_WDT_H

#include <stdint.h>

/* 被监视的任务（顺序即打印顺序） */
typedef enum
{
    WDT_TASK_ATTITUDE = 0,   /* 姿态，prio 5 */
    WDT_TASK_DISPLAY,        /* 显示，prio 2 */
    WDT_TASK_TEMP,           /* 温度，prio 6 */
    WDT_TASK_ALARM,          /* 报警，prio 4 */
    WDT_TASK_LOG,            /* 日志，prio 1 */
    WDT_TASK_COUNT
} wdt_task_id_t;

/** 各任务在每轮循环里调用，给自己的心跳 +1。 */
void Wdt_Kick(wdt_task_id_t id);

/**
 * @brief 检查所有任务心跳（由最高优先级任务定期调用）。
 *
 * 某任务超过 WDT_STALL_MS 未更新时打印一次告警（不重复刷屏）。
 * @param now_ms 当前时基（用 AttTime_GetMs，不依赖调度器）
 */
void Wdt_Check(uint32_t now_ms);

/**
 * @brief 所有被监视任务的心跳是否都在阈值内。
 *
 * 供 IWDG 喂狗条件使用：只有全部任务都健康才喂狗；
 * 任何一个停滞就停止喂狗，让硬件看门狗复位系统。
 *
 * @param now_ms 当前时基（AttTime_GetMs）
 * @return 1 = 全部健康；0 = 有任务停滞（或尚未完成首次基线）
 */
uint8_t Wdt_AllAlive(uint32_t now_ms);

/**
 * @brief 板载 LED（PC13）心跳指示：任务健康则闪烁，否则灭灯。
 *
 * 语义：
 *   - 全部任务心跳正常  → PC13 约 1 Hz 闪烁（每 500 ms 翻转）
 *   - 任一任务停滞      → 立即灭灯并保持（"不闪 = 有问题"）
 *
 * 必须由低优先级任务周期调用（本工程在 UiTask 的 10 ms 循环里），
 * 这样"灯还在闪"本身就说明调度器与所有任务都还活着。
 * 硬件为低电平点亮。
 *
 * @param now_ms 当前时基（AttTime_GetMs）
 */
void Wdt_StatusLed(uint32_t now_ms);

#endif /* __TASK_WDT_H */
