/**
  ******************************************************************************
  * @file    alarm.c
  * @brief   声光报警实现：有源蜂鸣器 GPIO 开关 + LED，共用同一鸣停节奏
  ******************************************************************************
  */
#include "alarm.h"
#include "bike_config.h"
#include "main.h"
#include "attitude_time.h"

/* 外接 LED：PB0，高电平点亮（GPIO -> 限流电阻 -> LED -> GND）。
   这是报警唯一的灯光输出。
   注意：板载 PC13 已改为"任务心跳指示"，不再跟随报警，
   由 task_wdt.c 的 Wdt_StatusLed() 驱动。 */
#define LED_AUX_ON_LEVEL    GPIO_PIN_SET
#define LED_AUX_OFF_LEVEL   GPIO_PIN_RESET

/* 有源蜂鸣器：PA2 普通推挽 GPIO，给直流就响，不需要 PWM 方波。
   CubeMX 已在 MX_GPIO_Init() 里把 PA2 配成推挽输出并置低；
   这里只负责开关，鸣停节奏由 Alarm_Task() 按毫秒推进。
   若所用有源蜂鸣器模块是低电平触发，交换下面两个宏即可。 */
#define BUZZER_ON_LEVEL     GPIO_PIN_SET
#define BUZZER_OFF_LEVEL    GPIO_PIN_RESET

/*==============================================================================
 * 状态
 *============================================================================*/
static volatile uint8_t s_src_mask;      /* UiTask 写、OledTask/UiTask 读 */
static uint8_t  s_buzzer_on;
static uint8_t  s_led_on;

static uint32_t s_phase_start_ms;   /* 当前"鸣"或"停"阶段的起点 */
static uint8_t  s_phase_on;         /* 1 = 正在鸣叫阶段 */

static uint8_t  s_manual_active;    /* 非阻塞单次播放 */
static uint32_t s_manual_start_ms;
static uint16_t s_manual_dur_ms;

/*==============================================================================
 * 底层：蜂鸣器开关
 *============================================================================*/
static void Buzzer_Set(uint8_t on)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin,
                      on ? BUZZER_ON_LEVEL : BUZZER_OFF_LEVEL);
    s_buzzer_on = on ? 1U : 0U;
}

static void Buzzer_On(void)
{
    Buzzer_Set(1U);
}

static void Buzzer_Off(void)
{
    Buzzer_Set(0U);
}

/*==============================================================================
 * LED
 *============================================================================*/
void Alarm_SetLed(uint8_t on)
{
    /* 报警只驱动 PB0 外接 LED（高电平点亮）。
       板载 PC13 已改为任务心跳指示，由 Wdt_StatusLed() 单独驱动，
       两路不再同步。 */
    HAL_GPIO_WritePin(LED_AUX_GPIO_Port, LED_AUX_Pin,
                      on ? LED_AUX_ON_LEVEL : LED_AUX_OFF_LEVEL);
    s_led_on = on ? 1U : 0U;
}

/*==============================================================================
 * 初始化
 *
 * PA2 已经由 CubeMX 的 MX_GPIO_Init() 配成普通推挽输出并置低，
 * 这里只需再明确关断一次，保证上电不"滴"。
 *============================================================================*/
void Alarm_Init(void)
{
    s_src_mask        = ALARM_SRC_NONE;
    s_led_on          = 0U;
    s_phase_on        = 0U;
    s_phase_start_ms  = AttTime_GetMs();
    s_manual_active   = 0U;
    s_manual_dur_ms   = 0U;

    Buzzer_Off();
    Alarm_SetLed(0U);
}

/*==============================================================================
 * 设置报警源
 *============================================================================*/
void Alarm_SetSource(uint8_t src_mask)
{
    uint8_t was = s_src_mask;
    s_src_mask = src_mask;

    if (src_mask == ALARM_SRC_NONE)
    {
        /* 恢复正常：立即停声、灭灯，不用等当前阶段走完 */
        Buzzer_Off();
        Alarm_SetLed(0U);
        s_phase_on = 0U;
    }
    else if (was == ALARM_SRC_NONE)
    {
        /* 刚进入报警：立刻开始"鸣"阶段，让用户马上听到 */
        s_phase_on       = 1U;
        s_phase_start_ms = AttTime_GetMs();
    }
    /* 报警源之间切换（倾角<->超速）不重置节奏，避免节奏被反复打断 */
}

uint8_t Alarm_GetSource(void)
{
    return s_src_mask;
}

uint8_t Alarm_IsActive(void)
{
    return (s_src_mask != ALARM_SRC_NONE) ? 1U : 0U;
}

/*==============================================================================
 * 单次播放（非阻塞，有源蜂鸣器音高固定，只指定时长）
 *============================================================================*/
void Alarm_PlayOnce(uint16_t duration_ms)
{
    s_manual_active   = 1U;
    s_manual_dur_ms   = duration_ms;
    s_manual_start_ms = AttTime_GetMs();
    Buzzer_On();
    Alarm_SetLed(1U);
}

/*==============================================================================
 * 周期任务：推进"鸣/停"节奏
 *============================================================================*/
void Alarm_Task(uint32_t now_ms)
{
    /* ---- 优先处理手动单次播放 ---- */
    if (s_manual_active != 0U)
    {
        if ((now_ms - s_manual_start_ms) >= s_manual_dur_ms)
        {
            s_manual_active = 0U;
            Buzzer_Off();
            Alarm_SetLed(0U);
        }
        return;
    }

    if (s_src_mask == ALARM_SRC_NONE)
    {
        if (s_buzzer_on != 0U)
        {
            Buzzer_Off();
        }
        if (s_led_on != 0U)
        {
            Alarm_SetLed(0U);
        }
        return;
    }

    /* ---- 选节奏：倾角优先（安全性更高），有源蜂鸣器不改音高 ---- */
    uint16_t on_ms  = BIKE_BEEP_ON_MS;
    uint16_t gap_ms = BIKE_BEEP_TILT_GAP_MS;

    if ((s_src_mask & ALARM_SRC_TILT) == 0U)
    {
        gap_ms = BIKE_BEEP_SPEED_GAP_MS;
    }

    uint32_t elapsed = now_ms - s_phase_start_ms;

    if (s_phase_on != 0U)
    {
        /* 鸣叫阶段 */
        if (s_buzzer_on == 0U)
        {
            Buzzer_On();
            Alarm_SetLed(1U);
        }

        if (elapsed >= on_ms)
        {
            /* 切换到"停"阶段 */
            Buzzer_Off();
            Alarm_SetLed(0U);
            s_phase_on       = 0U;
            s_phase_start_ms = now_ms;
        }
    }
    else
    {
        /* 停顿阶段 */
        if (elapsed >= gap_ms)
        {
            s_phase_on       = 1U;
            s_phase_start_ms = now_ms;
            Buzzer_On();
            Alarm_SetLed(1U);
        }
    }
}
