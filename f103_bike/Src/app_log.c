/**
  ******************************************************************************
  * @file    app_log.c
  * @brief   非阻塞串口日志实现（环形缓冲 + USART1 TX 中断）
  ******************************************************************************
  */
#include "app_log.h"
#include "main.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/* 环形缓冲大小。512 字节约容纳 3~4 条完整日志行。
   太小会在 1 Hz 日志 + 故障打印叠加时丢消息；太大浪费 RAM。 */
#define LOG_RING_SIZE      512U

/* 单条消息上限（格式化临时缓冲，放栈上）。
   vsnprintf 的栈开销与格式化内容相关，160 字节足够本项目所有日志行。 */
#define LOG_MSG_MAX        160U

static uint8_t           s_ring[LOG_RING_SIZE];
static volatile uint16_t s_head;        /* 写指针（仅任务侧推进） */
static volatile uint16_t s_tail;        /* 读指针（仅发送完成推进） */
static volatile uint8_t  s_tx_busy;     /* 1 = 有一段正在发送 */
static volatile uint16_t s_tx_len;      /* 正在发送的长度 */
static volatile uint32_t s_dropped;

extern UART_HandleTypeDef huart1;

/*==============================================================================
 * 极短临界区
 *
 * 不能用 taskENTER_CRITICAL()：USART1 中断优先级是 1，高于
 * configMAX_SYSCALL_INTERRUPT_PRIORITY(5)，在该 ISR 里调用任何内核原语
 * 都是违规的。改用 PRIMASK 保存/恢复，在任务与中断上下文都成立。
 *============================================================================*/
static uint32_t Log_Lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void Log_Unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 环形缓冲中的连续可读长度（到回绕点为止） */
static uint16_t Log_Contiguous(void)
{
    uint16_t head = s_head;
    uint16_t tail = s_tail;

    if (head >= tail)
    {
        return (uint16_t)(head - tail);
    }
    return (uint16_t)(LOG_RING_SIZE - tail);
}

/**
 * @brief 启动一段发送（任务或中断上下文都可调用）。
 */
static void Log_Kick(void)
{
    if (s_tx_busy != 0U)
    {
        return;
    }

    uint32_t pm = Log_Lock();
    uint16_t len = Log_Contiguous();
    if (len > 0U)
    {
        s_tx_busy = 1U;
        s_tx_len  = len;
    }
    Log_Unlock(pm);

    if (len == 0U)
    {
        return;
    }

    /* HAL_UART_Transmit_IT 内部只写寄存器并使能 TXE 中断，可在中断里调用。
       若返回非 OK（上一次还没彻底收尾），清掉 busy 让后续再试。 */
    if (HAL_UART_Transmit_IT(&huart1, &s_ring[s_tail], len) != HAL_OK)
    {
        pm = Log_Lock();
        s_tx_busy = 0U;
        Log_Unlock(pm);
    }
}

void AppLog_Init(void)
{
    s_head = 0U;
    s_tail = 0U;
    s_tx_busy = 0U;
    s_tx_len = 0U;
    s_dropped = 0U;
}

void AppLog_Printf(const char *fmt, ...)
{
    char msg[LOG_MSG_MAX];
    va_list ap;
    int n;

    if (fmt == NULL)
    {
        return;
    }

    va_start(ap, fmt);
    n = vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    if (n <= 0)
    {
        return;
    }
    if (n > (int)sizeof(msg) - 1)
    {
        n = (int)sizeof(msg) - 1;
    }

    /* 一次性拷进环形缓冲：空间不够就整条丢弃并计数，
       绝不部分写入（部分写入会产生半行日志，比丢掉更难读）。 */
    uint32_t pm = Log_Lock();

    uint16_t head = s_head;
    uint16_t tail = s_tail;
    uint16_t used = (head >= tail) ? (uint16_t)(head - tail)
                                   : (uint16_t)(LOG_RING_SIZE - tail + head);
    uint16_t free_bytes = (uint16_t)(LOG_RING_SIZE - 1U - used);

    if ((uint16_t)n > free_bytes)
    {
        s_dropped++;
        Log_Unlock(pm);
        return;
    }

    uint16_t idx = head;
    for (int i = 0; i < n; i++)
    {
        s_ring[idx] = (uint8_t)msg[i];
        idx++;
        if (idx >= LOG_RING_SIZE)
        {
            idx = 0U;
        }
    }
    s_head = idx;

    Log_Unlock(pm);

    Log_Kick();
}

uint32_t AppLog_GetDropped(void)
{
    return s_dropped;
}

/**
 * @brief USART1 发送完成回调（中断上下文）。
 *
 * 本 ISR 优先级为 1，**禁止调用任何 FreeRTOS API**，
 * 所以这里只用 PRIMASK 临界区 + 寄存器操作。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
    {
        return;
    }

    uint32_t pm = Log_Lock();
    s_tail = (uint16_t)((s_tail + s_tx_len) % LOG_RING_SIZE);
    s_tx_busy = 0U;
    s_tx_len  = 0U;
    Log_Unlock(pm);

    Log_Kick();
}
