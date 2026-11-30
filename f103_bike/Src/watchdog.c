/**
  ******************************************************************************
  * @file    watchdog.c
  * @brief   IWDG 独立看门狗实现
  *
  * 超时时间推导
  * ------------
  *   IWDG 时钟 = LSI，STM32F1 上典型 40 kHz（数据手册 30~60 kHz）。
  *   预分频 64  -> 计数频率 = 40000 / 64 = 625 Hz
  *   重装值 2500 -> 超时 = 2500 / 625 = 4.0 s
  *
  * LSI 实际频率有 ±25% 以上偏差，所以真实超时约在 2.7~5.3 s 之间，
  * 都远大于喂狗周期（1 s），也不会长到无法及时复位。
  ******************************************************************************
  */
#include "watchdog.h"
#include "main.h"

/* IWDG 寄存器操作码（参考手册 RM0008，未用 HAL 以避免依赖） */
#define IWDG_KEY_ENABLE     0x5555U   /* 允许写 PR/RLR */
#define IWDG_KEY_RELOAD     0xAAAAU   /* 重装计数器（喂狗） */
#define IWDG_KEY_START      0xCCCCU   /* 启动看门狗 */

void Wdg_Init(void)
{
    /* 1) 打开写保护，允许修改预分频与重装值 */
    IWDG->KR = IWDG_KEY_ENABLE;

    /* 2) 预分频 64（PR=4）。LSI ≈ 40 kHz -> 625 Hz */
    IWDG->PR = 4U;

    /* 3) 重装值 2500 -> 约 4 s 超时 */
    IWDG->RLR = 2500U;

    /* 4) 先喂一次，把计数从 0xFFF 拉到 RLR */
    IWDG->KR = IWDG_KEY_RELOAD;

    /* 5) 启动（此步之后无法关闭） */
    IWDG->KR = IWDG_KEY_START;
}

void Wdg_Feed(void)
{
    IWDG->KR = IWDG_KEY_RELOAD;
}
