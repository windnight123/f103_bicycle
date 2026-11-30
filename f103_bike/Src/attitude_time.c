/**
  ******************************************************************************
  * @file    attitude_time.c
  * @brief   姿态积分专用时基（TIM4，1 ms 中断）
  ******************************************************************************
  */
#include "attitude_time.h"
#include "main.h"

/* TIM4 挂在 APB1，APB1 timer 时钟 = 72 MHz（见 .ioc 的 APB1TimFreq_Value）
   PSC = 72 - 1 -> 计数频率 1 MHz（1 个计数 = 1 us）
   ARR = 1000 - 1 -> 每 1000 us = 1 ms 溢出一次，产生更新中断 */
#define ATT_TIM_PSC       (72U - 1U)
#define ATT_TIM_ARR       (1000U - 1U)

TIM_HandleTypeDef s_htim4;

volatile uint32_t g_att_ms_ticks;

void AttTime_Init(void)
{
    __HAL_RCC_TIM4_CLK_ENABLE();

    s_htim4.Instance               = TIM4;
    s_htim4.Init.Prescaler         = ATT_TIM_PSC;
    s_htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim4.Init.Period            = ATT_TIM_ARR;
    s_htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&s_htim4) != HAL_OK)
    {
        Error_Handler();
    }

    /* 中断优先级契约：TIM4 用优先级 2，高于 FreeRTOS 的
       configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)。
       本 ISR 只做 g_att_ms_ticks++，**不得调用任何 FreeRTOS API**
       （会破坏内核临界区）。需要保证 1 ms 计数不被内核临界区屏蔽，
       所以刻意不降到 5 以下。 */
    /* 中断优先级：高于 SysTick 无必要，但要保证不被长时间屏蔽。
       用优先级 2，低于 EXTI1（霍尔脉冲，优先级 0），避免影响测速中断。 */
    HAL_NVIC_SetPriority(TIM4_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);

    g_att_ms_ticks = 0U;

    if (HAL_TIM_Base_Start_IT(&s_htim4) != HAL_OK)
    {
        Error_Handler();
    }
}

uint32_t AttTime_GetMs(void)
{
    return g_att_ms_ticks;
}

/**
  * @brief TIM4 更新中断：只累加毫秒计数，绝不做 I2C / 浮点运算。
  *        由 HAL_TIM_Base_Start_IT 启动，HAL_TIM_IRQHandler 会调用本回调。
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4)
    {
        g_att_ms_ticks++;
    }
}
