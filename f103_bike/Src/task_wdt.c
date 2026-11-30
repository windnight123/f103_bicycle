/**
  ******************************************************************************
  * @file    task_wdt.c
  * @brief   任务级看门狗实现
  ******************************************************************************
  */
#include "task_wdt.h"
#include "fault_diag.h"
#include "main.h"

/* 心跳停滞判定阈值。
   取 3000 ms 的理由：最慢的 LogTask 周期是 1000 ms，加上串口发送
   约 6 ms 与调度抖动，正常情况下 1000~1100 ms 必然更新一次。
   3 倍余量既能容忍偶发的大延迟，又能及时发现真卡死。 */
#define WDT_STALL_MS        3000U

/* 各任务心跳计数 */
static volatile uint32_t s_kick[WDT_TASK_COUNT];

/* 上一次检查时观察到的值，用于判断"这段时间有没有涨" */
static uint32_t s_last_seen[WDT_TASK_COUNT];

/* 每个任务最近一次"心跳有变化"的时刻（ms） */
static uint32_t s_last_alive_ms[WDT_TASK_COUNT];

/* 是否已经为某个任务报过警，避免刷屏 */
static uint8_t  s_reported[WDT_TASK_COUNT];

static const char *const k_names[WDT_TASK_COUNT] = {
    "attitude",
    "display",
    "temp",
    "alarm",
    "log"
};

static uint8_t s_initialized;

void Wdt_Kick(wdt_task_id_t id)
{
    if (id < WDT_TASK_COUNT)
    {
        s_kick[id]++;
    }
}

void Wdt_Check(uint32_t now_ms)
{
    /* 首次调用只记录基线，否则会把"还没跑起来"误判为停滞 */
    if (s_initialized == 0U)
    {
        for (uint8_t i = 0U; i < (uint8_t)WDT_TASK_COUNT; i++)
        {
            s_last_seen[i]     = s_kick[i];
            s_last_alive_ms[i] = now_ms;
            s_reported[i]      = 0U;
        }
        s_initialized = 1U;
        return;
    }

    /* 先同步心跳（这段与下面的报警判定共用，逻辑与原先一致） */
    for (uint8_t i = 0U; i < (uint8_t)WDT_TASK_COUNT; i++)
    {
        uint32_t cur = s_kick[i];

        if (cur != s_last_seen[i])
        {
            s_last_seen[i]     = cur;
            s_last_alive_ms[i] = now_ms;
            s_reported[i]      = 0U;   /* 恢复后允许再次报警 */
        }
    }

    /* 再统一判定并打印 */
    for (uint8_t i = 0U; i < (uint8_t)WDT_TASK_COUNT; i++)
    {
        uint32_t stalled = now_ms - s_last_alive_ms[i];

        if ((stalled >= WDT_STALL_MS) && (s_reported[i] == 0U))
        {
            s_reported[i] = 1U;

            /* 只打关键信息：哪个任务停了、停了多久、其余任务是否还在跑。
               "其余任务是否还在跑"决定后续排查方向：
                 若其它任务都在跑 -> 只有这一个任务卡住（多半是它内部死循环）
                 若全部停住       -> CPU 被某处占满或无调度                    */
            Fault_Puts("\r\n[WDT] task '");
            Fault_Puts(k_names[i]);
            Fault_Puts("' stalled ");
            Fault_PutUint(stalled);
            Fault_Puts(" ms | others: ");

            for (uint8_t j = 0U; j < (uint8_t)WDT_TASK_COUNT; j++)
            {
                if (j == i) { continue; }
                Fault_Puts(k_names[j]);
                Fault_PutChar('=');
                /* 用"距上次活性多久"表示，0 表示刚刚还在跑 */
                Fault_PutUint(now_ms - s_last_alive_ms[j]);
                Fault_PutChar(' ');
            }
            Fault_Puts("\r\n");
        }
    }
}

uint8_t Wdt_AllAlive(uint32_t now_ms)
{
    /* 还没完成首次基线：认为健康（此时刚启动，任务尚未全部进入循环） */
    if (s_initialized == 0U)
    {
        return 1U;
    }

    for (uint8_t i = 0U; i < (uint8_t)WDT_TASK_COUNT; i++)
    {
        if ((now_ms - s_last_alive_ms[i]) >= WDT_STALL_MS)
        {
            return 0U;
        }
    }
    return 1U;
}

/*==============================================================================
 * 板载 LED（PC13）任务心跳指示
 *
 * 电平：开发板 PC13 低电平点亮。
 * 含义：闪 = 所有任务都在跑；不闪（灭）= 有任务停滞。
 *
 * 为什么放在 UiTask 里驱动而不是 TempTask：
 *   UiTask 是优先级 2 的普通任务，它还能每 10 ms 跑一次，
 *   本身就说明调度器与所有更高优先级任务都没有卡死。
 *   如果只在 TempTask（prio 6）里闪，即使 Sensor/Ui 全部饿死，
 *   灯照样会闪，就失去了指示意义。
 *============================================================================*/
#define STATUS_LED_PORT     LED_ALARM_GPIO_Port   /* PC13 */
#define STATUS_LED_PIN      LED_ALARM_Pin
#define STATUS_LED_ON       GPIO_PIN_RESET        /* 低电平点亮 */
#define STATUS_LED_OFF      GPIO_PIN_SET

#define STATUS_LED_BLINK_MS 500U                  /* 每 500 ms 翻转 -> 约 1 Hz */

void Wdt_StatusLed(uint32_t now_ms)
{
    static uint32_t next_toggle_ms;
    static uint8_t  led_on;

    /* 有任务停滞：灭灯并保持。
       同时把下次翻转点重置到"现在"，这样恢复后立刻开始闪，
       不用等半个周期。 */
    if (Wdt_AllAlive(now_ms) == 0U)
    {
        if (led_on != 0U)
        {
            led_on = 0U;
            HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, STATUS_LED_OFF);
        }
        next_toggle_ms = now_ms;
        return;
    }

    /* 健康：按 500 ms 节拍翻转。
       用有符号差比较，毫秒计数回绕时也正确。 */
    if ((int32_t)(now_ms - next_toggle_ms) >= 0)
    {
        next_toggle_ms = now_ms + STATUS_LED_BLINK_MS;
        led_on = (led_on != 0U) ? 0U : 1U;
        HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN,
                          (led_on != 0U) ? STATUS_LED_ON : STATUS_LED_OFF);
    }
}
