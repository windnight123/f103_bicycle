/**
  ******************************************************************************
  * @file    bike_app.c
  * @brief   自行车监看系统 —— FreeRTOS 任务实现（4 任务版）
  *
  * 任务划分变更原因（2026-11-12 实测定位）
  * ---------------------------------------
  * 原先是 5 个任务，其中 SensorTask 的前身 AttitudeTask 与 DisplayTask
  * 都要访问 I2C1，靠 xI2C1Mutex 串行化。实测死机时读到：
  *     I2C1->SR2 = 0x00000003  (BUSY=1, MSL=1)
  *     I2C1->SR1 = 0x00000102  (ADDR=1, BTF=1)
  * 即总线卡在 BUSY 无法释放。此后 HAL 的每次 I2C 调用都要等满
  * 25ms 的 BUSY 超时才返回，把高频的姿态任务拖成满 CPU 占用。
  *
  * 多任务争用同一条 I2C 总线是复杂度与风险的来源。现在改为
  * **I2C 只由单一任务访问**，从结构上消除总线争用，
  * 互斥锁也就不再需要（已从本文件移除）。
  *
  * 四个任务的分工（2026-11-12 第十六轮：OLED 拆出独立任务）
  * --------------
  *   TempTask   (prio 6)  DS18B20 单总线（不碰 I2C，占最高优先级）
  *   SensorTask (prio 5)  独占硬件 I2C1：只读 MPU6050，保 10ms 节拍
  *   OledTask   (prio 1)  独占软件 I2C（PB8/PB9）：刷 OLED，优先级最低
  *   UiTask     (prio 2)  报警节奏 + 测速统计 + 串口日志（不碰 I2C）
  *
  * 为什么 OLED 从 SensorTask 拆出来
  *   OLED 改软件 I2C 后刷一页约 11ms，留在 10ms 周期的 SensorTask 里
  *   会把周期撑成 21ms，实测采样率掉到 81.9Hz（应 100Hz）。拆成独立
  *   任务后两条总线物理隔离、互不争用，MPU 节拍恢复稳定。
  *
  * 延时一律用 vTaskDelay（不用 vTaskDelayUntil）
  *   vTaskDelayUntil 内部用 xLastWakeTime += period 追赶节拍，
  *   一旦某轮耗时超过周期就再也追不上，会变成满速空转饿死低优先级任务。
  ******************************************************************************
  */
#include "bike_app.h"
#include "bike_config.h"
#include "speed.h"
#include "mpu6050.h"
#include "ds18b20.h"
#include "ssd1306.h"
#include "alarm.h"
#include "attitude_time.h"
#include "task_wdt.h"
#include "app_log.h"
#include "watchdog.h"
#include "soft_i2c.h"
#if BIKE_FAULT_INJECT_ENABLE
#include "fault_inject.h"
#endif
#if BIKE_HALL_SIM_ENABLE
#include "hall_sim.h"
#endif
#include "main.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

/* FreeRTOS 头放最后，保证 config 引用一致 */
#include "FreeRTOS.h"
#include "task.h"

extern UART_HandleTypeDef huart1;

/* 纯加速度计倾角（绝对参考，与陀螺积分无关）。
   acc 与融合值接近 -> 模块真的歪了；acc≈0 而融合值大 -> 积分漂了。 */
extern volatile float g_acc_tilt_deg;

/*==============================================================================
 * 串口日志
 *
 * 实现已移到 app_log.c（环形缓冲 + USART1 TX 中断），调用方不再阻塞：
 * 每条日志只做格式化 + 入队，约几十微秒。缓冲满时整条丢弃并计数。
 * ============================================================================*/
#define Log_Printf AppLog_Printf

/*==============================================================================
 * 共享状态
 *============================================================================*/
static volatile uint8_t s_mpu_ok;
static volatile uint8_t s_ds_ok;
static volatile uint8_t s_display_ok;

static volatile float    s_temperature_c;
static volatile uint8_t  s_temp_valid;

static uint8_t  s_cond_tilt;
static uint8_t  s_cond_speed;

/* OLED 分页刷新状态与诊断（SensorTask 写，UiTask 只读） */
static volatile uint8_t  s_oled_page;
static volatile uint16_t s_oled_fail;

/* main.c 的传感器探测结果回写 */
void Bike_SetMpuOk(uint8_t ok)     { s_mpu_ok     = ok; }
void Bike_SetDsOk(uint8_t ok)      { s_ds_ok      = ok; }
void Bike_SetDisplayOk(uint8_t ok) { s_display_ok = ok; }

/*==============================================================================
 * 报警判定（带回差）
 *============================================================================*/
static void Alarm_Evaluate(void)
{
    uint8_t mask = ALARM_SRC_NONE;

    /* 标定期间/未标定时，倾角是相对单位四元数的临时值（实测能到 67°），
       完全没有物理意义。若照常参与报警判定，标定的 15 秒里蜂鸣器会一直叫。
       所以这里要求"已标定且不在标定中"才评估倾角报警。 */
    if ((s_mpu_ok != 0U) &&
        (MPU_IsCalibrating() == 0U) &&
        (MPU_IsCalibrated() != 0U))
    {
        float tilt = MPU_GetTiltDeg();
        if (s_cond_tilt == 0U)
        {
            if (tilt > g_bike_tilt_alarm_deg) { s_cond_tilt = 1U; }
        }
        else if (tilt < (g_bike_tilt_alarm_deg - BIKE_TILT_ALARM_HYST_DEG))
        {
            s_cond_tilt = 0U;
        }
        if (s_cond_tilt != 0U) { mask |= ALARM_SRC_TILT; }
    }
    else
    {
        s_cond_tilt = 0U;
    }

    float kmh = Speed_GetKmh();
    if (s_cond_speed == 0U)
    {
        if (kmh > g_bike_speed_alarm_kmh) { s_cond_speed = 1U; }
    }
    else if (kmh < (g_bike_speed_alarm_kmh - BIKE_SPEED_ALARM_HYST_KMH))
    {
        s_cond_speed = 0U;
    }
    if (s_cond_speed != 0U) { mask |= ALARM_SRC_SPEED; }

    Alarm_SetSource(mask);
}

/*==============================================================================
 * 显示画面组装（只操作显存，不碰 I2C）
 *============================================================================*/
static void Display_BuildFrame(void)
{
    char line[24];

    OLED_Clear();

    OLED_DrawString(0, 0, "BIKE MONITOR");
    OLED_DrawHLine(1, 0, (uint8_t)OLED_COLS);

    OLED_DrawString(2, 0, "SPD");
    OLED_DrawFixed2(2, 5, Speed_GetKmh(), 6);
    OLED_DrawString(2, 12, "km/h");

    OLED_DrawString(3, 0, "DST");
    OLED_DrawFixed2(3, 5, Speed_GetDistanceM() / 1000.0f, 6);
    OLED_DrawString(3, 12, "km");

    OLED_DrawString(4, 0, "TMP");
    if (s_temp_valid != 0U)
    {
        OLED_DrawFixed2(4, 5, s_temperature_c, 5);
        OLED_DrawString(4, 11, "C");
    }
    else
    {
        OLED_DrawString(4, 5, " --.- C");
    }

    OLED_DrawString(5, 0, "TIL");
    if (MPU_IsCalibrating() != 0U)
    {
        /* 标定约 15 秒，期间明确告诉用户"在做什么"，而不是显示 0.0 */
        OLED_DrawString(5, 5, " CALIBRATING");
    }
    else if ((s_mpu_ok == 0U) || (MPU_IsCalibrated() == 0U))
    {
        OLED_DrawString(5, 5, " --.-");
    }
    else
    {
        OLED_DrawFixed2(5, 5, MPU_GetTiltDeg(), 5);
        OLED_DrawString(5, 11, "deg");
    }

    if (s_mpu_ok != 0U)
    {
        (void)snprintf(line, sizeof(line), "R%6.1f P%6.1f",
                       (double)MPU_GetRollDeg(), (double)MPU_GetPitchDeg());
        OLED_DrawString(6, 0, line);
    }
    else
    {
        OLED_DrawString(6, 0, "MPU6050 NOT FOUND");
    }

    uint8_t src = Alarm_GetSource();
    if ((src & ALARM_SRC_TILT) != 0U)
    {
        OLED_DrawString(7, 0, "!TILT ALARM");
    }
    else if ((src & ALARM_SRC_SPEED) != 0U)
    {
        OLED_DrawString(7, 0, "!OVERSPEED");
    }
    else
    {
        (void)snprintf(line, sizeof(line), "OK T:%s D:%s",
                       (s_ds_ok != 0U) ? "y" : "n",
                       (s_mpu_ok != 0U) ? "y" : "n");
        OLED_DrawString(7, 0, line);
    }
}

/*==============================================================================
 * 任务 1：传感器（独占硬件 I2C1，只读 MPU6050）
 *
 * 本任务只做一件事：按 10ms 节拍读 MPU，保证姿态采样率稳定。
 *
 * 为什么 OLED 不在这里刷了（2026-11-12 实测）
 * ------------------------------------------
 * 软件 I2C 刷一页约 11ms。原先挤在本任务里，实测 MPU 事务间隔是
 *   10 10 10 21 10 10 10 10 21 ...
 * 每个刷页周期都多花 11ms，采样率被拉到 81.9Hz（应 100Hz），
 * 而且这 11ms 是纯忙等，期间低优先级任务拿不到 CPU。
 * 拆到独立 OledTask 后，两条 I2C 物理隔离（MPU=PB6/PB7 硬件，
 * OLED=PB8/PB9 软件），互不争用，本任务节拍恢复稳定。
 *============================================================================*/
static void SensorTask(void *arg)
{
    (void)arg;

    uint8_t mpu_fail = 0U;

    /* 采样节拍的目标时刻（绝对毫秒）。见循环末尾的对齐逻辑。 */
    uint32_t next_start = AttTime_GetMs() + BIKE_MPU_PERIOD_MS;

    for (;;)
    {
        /* 心跳放在循环最开头：掉线重试分支也算"本任务还活着"。
           原实现只在成功读完 MPU 后才 Kick，于是 MPU 掉线期间
           任务明明在正常重试，WDT 却每 3 秒报一次 'attitude' stalled
           （故障注入实测发现），把真正的故障信息淹掉。 */
        Wdt_Kick(WDT_TASK_ATTITUDE);

        /* 标定期间让出 I2C1：CalTask 正在读同一个 MPU6050。
           硬件 I2C1 是独占的，两个任务同时访问会重现早期的总线争用问题。 */
        if (MPU_IsCalibrating() != 0U)
        {
            vTaskDelay(pdMS_TO_TICKS(BIKE_MPU_PERIOD_MS));
            continue;
        }

        if (s_mpu_ok == 0U)
        {
            /* 掉线后每 500ms 重试一次（支持带电插拔） */
            vTaskDelay(pdMS_TO_TICKS(500));

            /* 重连一律走"保留零位"的快速路径：只重建 I2C 通信，不清零偏、
               不做标定（耗时从 6~15 s 降到 <1 s，显示不冻结）。
               若此前从未标定成功，CalTask 会在后台接手补标定
               （它检测 MPU_IsCalibrated()==0 就做），
               而不是在这里以优先级 5 阻塞十几秒。 */
            if (MPU_InitKeepState() == MPU_OK)
            {
                s_mpu_ok = 1U;
                Log_Printf("[MPU] reconnected\r\n");
            }
            continue;
        }

        /* ---- MPU 读取 ----
           必须检查返回值。原实现写成 (void)MPU_Update()，
           I2C 失败后 s_mpu_ok 仍是 1，于是永远不走重试分支、
           姿态数据冻结也不报警，表现为 acc_deg 卡在某个值不动。 */
        if (MPU_Update() != MPU_OK)
        {
            mpu_fail++;
            if (mpu_fail >= 20U)      /* 连续 20 次失败（约 200ms） */
            {
                mpu_fail = 0U;

                /* 先分清两种失败：
                   - 总线 BUSY（从机把线拉住）→ 原地做一次总线恢复，通常能自愈
                   - 总线空闲但器件不应答 → 真掉线，转入 500ms 重试分支
                   不做这个区分的话，总线偶然卡死会一直被当成"器件还在"，
                   姿态数据静默冻结 —— 正是上一轮修过的那个坑的变种。 */
                if (MPU_BusIsFree() == 0U)
                {
                    (void)MPU_BusRecover();
                    Log_Printf("[MPU] bus locked, recovered\r\n");
                }
                else
                {
                    s_mpu_ok = 0U;
                    Log_Printf("[MPU] lost, retrying\r\n");
                }
            }
        }
        else
        {
            mpu_fail = 0U;
        }

        /* OLED 刷新已移到独立的 OledTask（见下方）：
           软件 I2C 刷一页约 11ms，若留在本任务会把 10ms 采样周期
           撑到 21ms（实测 10,10,10,21 的周期性抖动）。
           拆出去后本任务只剩 MPU 读取，节拍稳定。 */

        /* 按"绝对目标时刻"对齐节拍：
           每个周期的起点严格相差 10 ms，把读取耗时与 vTaskDelay 的
           tick 取整误差都吸收掉。若因掉线重试等原因明显落后，
           直接重新对齐，避免补拍造成突发。 */
        {
            uint32_t now = AttTime_GetMs();
            int32_t remain = (int32_t)(next_start - now);
            if (remain > 0)
            {
                vTaskDelay(pdMS_TO_TICKS((uint32_t)remain));
            }

            next_start += BIKE_MPU_PERIOD_MS;
            if ((int32_t)(AttTime_GetMs() - next_start) > 0)
            {
                next_start = AttTime_GetMs() + BIKE_MPU_PERIOD_MS;
            }
        }
    }
}

/*==============================================================================
 * 任务 2：OLED 刷新（软件 I2C，PB8/PB9，与 MPU 的硬件 I2C1 物理隔离）
 *
 * 优先级放在最低（1），理由：
 *   - 显示是最不关键的功能，任何时候都该给采样/报警/日志让路
 *   - 若放在 Ui(2) 之上，它每 20ms 的 11ms 忙等会把 UiTask 明显拖慢
 *     （实测日志周期从 1000ms 变成 1222ms，报警节奏也跟着变）
 *   - 放最低后它只在别人都睡眠时用 CPU，UiTask 仍是精确 10ms 节拍
 *
 * 刷新策略：每 2 个 10ms 周期刷一页（20ms/页），8 页 160ms 轮完。
 * 单页约 11ms，这是本任务唯一的阻塞，已经和 MPU 采样彻底解耦。
 * 仍为最低优先级，只在其它任务让出 CPU 时运行，不拖慢 10ms 采样/报警。
 *============================================================================*/
static void OledTask(void *arg)
{
    (void)arg;

    uint8_t tick = 0U;
    uint16_t fail_run = 0U;      /* 连续失败次数，用于触发软件总线恢复 */

    for (;;)
    {
        /* 心跳必须在**每轮循环开头**无条件喂。
           原实现只在"刷页成功"分支里 Kick，于是 OLED 不在线
           （s_display_ok==0）时本任务永不喂心跳。
           在没有 IWDG 的年代这只是一条误报；现在会直接导致
           "每 4 秒被硬件看门狗复位"的启动循环。 */
        Wdt_Kick(WDT_TASK_DISPLAY);

        tick++;
        if ((tick >= 2U) && (s_display_ok != 0U))
        {
            tick = 0U;

            /* 一页刷完再拼下一帧的显存，避免拼一半又被中断 */
            if (s_oled_page == 0U)
            {
                Display_BuildFrame();
            }

            if (OLED_FlushPage(s_oled_page) != 0U)
            {
                s_oled_fail++;      /* 写失败累计（现在这个值是真的了） */
                fail_run++;

                /* 连续 8 页都写不进去（约 160ms），多半是 SDA 被拉死，
                   打 9 个时钟 + STOP 尝试复位总线；成功后清零继续。 */
                if (fail_run >= 8U)
                {
                    uint8_t free_now = SoftI2C_BusRecover();
                    fail_run = 0U;
                    Log_Printf("[OLED] bus recover attempted (free=%u)\r\n",
                               (unsigned)free_now);
                }
            }
            else
            {
                fail_run = 0U;
            }

            s_oled_page = (uint8_t)((s_oled_page + 1U) % OLED_PAGES);
        }

        vTaskDelay(pdMS_TO_TICKS(BIKE_MPU_PERIOD_MS));
    }
}

/*==============================================================================
 * 任务：MPU 静止标定（优先级 1）
 *
 * 标定有约 15 秒固定延时（8 s 热平衡 + 3 × 400 样本 × 5 ms），
 * 因此必须放在低优先级任务里做；MPU_Calibrate 内部的延时已改为
 * vTaskDelay（调度器运行时主动让出 CPU），不会饿死其它任务。
 *
 * 标定期间置 MPU_IsCalibrating()=1，SensorTask 据此让出 I2C1 ——
 * 两个任务不能同时读同一个硬件 I2C。
 *============================================================================*/
static void CalTask(void *arg)
{
    (void)arg;

    /* 等显示与日志先跑起来，避免开机瞬间的打印与标定互相抢占 */
    vTaskDelay(pdMS_TO_TICKS(300));

    uint8_t attempts = 0U;

    for (;;)
    {
        if ((s_mpu_ok != 0U) &&
            (MPU_IsCalibrated() == 0U) &&
            (MPU_IsCalibrating() == 0U))
        {
            if (attempts < 9U) { attempts++; }

            Log_Printf("[CAL] start (attempt %u)\r\n", (unsigned)attempts);

            if (MPU_Calibrate() == MPU_OK)
            {
                attempts = 0U;
                Log_Printf("[CAL] done\r\n");
            }
            else
            {
                /* 标定要求静止。失败多半是车在动，退避后重试 */
                Log_Printf("[CAL] failed\r\n");
                vTaskDelay(pdMS_TO_TICKS(5000));
            }
            continue;
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/*==============================================================================
 * 任务 2：温度（单总线，不碰 I2C）
 *============================================================================*/
static void TempTask(void *arg)
{
    (void)arg;

    if (s_ds_ok != 0U) { (void)DS18B20_StartConversion(); }

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));

        /* 心跳 + 检查其它任务。TempTask 优先级最高（6），
           即使 SensorTask（5）卡住也能抢占到 CPU 完成检查。 */
        Wdt_Kick(WDT_TASK_TEMP);
        Wdt_Check(AttTime_GetMs());

        /* 硬件看门狗喂狗条件：**只有所有被监视任务心跳都新鲜才喂**。
           任何一个任务停滞超过阈值就停止喂狗，IWDG 约 4 秒后复位系统，
           不需要人工断电。 */
        if (Wdt_AllAlive(AttTime_GetMs()) != 0U)
        {
            Wdg_Feed();
        }

        if (s_ds_ok == 0U) { continue; }

        float c;
        if (DS18B20_ReadCelsius(&c) == DS_OK)
        {
            s_temperature_c = c;
            s_temp_valid    = 1U;
        }
        (void)DS18B20_StartConversion();
    }
}

/*==============================================================================
 * 任务 3：报警 + 测速 + 日志（都不碰 I2C）
 *============================================================================*/
static void UiTask(void *arg)
{
    (void)arg;

    uint8_t log_div   = 0U;

    Log_Printf("\r\n=== BIKE MONITOR v2.2 (4-task) ===\r\n");
    Log_Printf("wheel_r=%.1fmm  tilt_alarm=%.1fdeg  spd_alarm=%.1fkm/h\r\n",
               (double)g_bike_wheel_radius_mm,
               (double)g_bike_tilt_alarm_deg,
               (double)g_bike_speed_alarm_kmh);
    Log_Printf("sensors: mpu=%d ds18b20=%d oled=%d\r\n",
               (int)s_mpu_ok, (int)s_ds_ok, (int)s_display_ok);
    Log_Printf("t_ms,kmh,m,deg,roll,pitch,temp_c,alarm,rev,glitch,per_us,ds_ok,acc_deg,oled_fail,oled_pg\r\n");

    for (;;)
    {
#if BIKE_FAULT_INJECT_ENABLE
        /* 故障注入时间表推进 + 到点的任务饿死（会阻塞本任务，必须在低优先级任务里做） */
        FaultInj_Tick();
        FaultInj_TaskStarve();
#endif
#if BIKE_HALL_SIM_ENABLE
        /* 霍尔脉冲注入：按骑行剧本触发真实 EXTI1，验证测速算法。
           放在 UiTask 里与测速统计同源，10 ms 粒度由欠账顺延补偿。 */
        HallSim_Tick();
#endif
        /* 测速先于报警：先消费本拍到点的新霍尔周期、更新速度与超时清零，
           再评估超速，避免同一拍里报警读到上一状态的速度而多滞后一周期。
           原实现每 50 ms 才跑一次，且排在 Alarm_Evaluate 之后。 */
        Speed_Task(AttTime_GetMs());

        /* 报警判定与节奏：每 10ms
           蜂鸣器与 LED 的明暗节奏靠这个粒度维持。 */
        Alarm_Evaluate();
        Alarm_Task(AttTime_GetMs());
        Wdt_Kick(WDT_TASK_ALARM);

        /* 板载 LED（PC13）：任务健康则约 1 Hz 心跳闪烁，
           任一任务停滞则灭灯。由本任务驱动 —— 本任务还能跑，
           本身就说明调度器与更高优先级任务都没卡死。 */
        Wdt_StatusLed(AttTime_GetMs());

        /* 串口日志：每 1 秒 */
        log_div++;
        if (log_div >= (uint8_t)(BIKE_LOG_PERIOD_MS / 10U))
        {
            log_div = 0U;

            char temp_buf[12];
            if (s_temp_valid != 0U)
            {
                (void)snprintf(temp_buf, sizeof(temp_buf), "%.2f",
                               (double)s_temperature_c);
            }
            else
            {
                (void)snprintf(temp_buf, sizeof(temp_buf), "nan");
            }

            /* 标定期间（约 14 秒）姿态四元数还没收敛，deg/roll/pitch/acc_deg
               都是没有物理意义的临时值（实测 69.3 / -2.2 / -69.3 / 90.00）。
               直接输出会让每次上电看起来像"MPU 数据异常几秒"，
               因此标定完成前这四列统一输出 nan，与温度无效时的写法一致。 */
            char deg_buf[12], roll_buf[12], pitch_buf[12], acc_buf[12];
            if ((MPU_IsCalibrated() != 0U) && (MPU_IsCalibrating() == 0U))
            {
                (void)snprintf(deg_buf,   sizeof(deg_buf),   "%.1f", (double)MPU_GetTiltDeg());
                (void)snprintf(roll_buf,  sizeof(roll_buf),  "%.1f", (double)MPU_GetRollDeg());
                (void)snprintf(pitch_buf, sizeof(pitch_buf), "%.1f", (double)MPU_GetPitchDeg());
                (void)snprintf(acc_buf,   sizeof(acc_buf),   "%.2f", (double)g_acc_tilt_deg);
            }
            else
            {
                (void)snprintf(deg_buf,   sizeof(deg_buf),   "nan");
                (void)snprintf(roll_buf,  sizeof(roll_buf),  "nan");
                (void)snprintf(pitch_buf, sizeof(pitch_buf), "nan");
                (void)snprintf(acc_buf,   sizeof(acc_buf),   "nan");
            }

            Log_Printf("%lu,%.2f,%.1f,%s,%s,%s,%s,%u,%lu,%lu,%lu,%lu,%s,%u,%u\r\n",
                       (unsigned long)AttTime_GetMs(),
                       (double)Speed_GetKmh(),
                       (double)Speed_GetDistanceM(),
                       deg_buf,
                       roll_buf,
                       pitch_buf,
                       temp_buf,
                       (unsigned)Alarm_GetSource(),
                       (unsigned long)Speed_GetRevolutions(),
                       (unsigned long)Speed_GetGlitchDropped(),
                       (unsigned long)Speed_GetLastPeriodUs(),
                       (unsigned long)DS18B20_GetOkCount(),
                       acc_buf,
                       (unsigned)s_oled_fail,
                       (unsigned)s_oled_page);

            Wdt_Kick(WDT_TASK_LOG);
        }

        /* 栈高水位上报：跑起来 2 秒后统计一次历史最小剩余，
           用来验证 440/420/300/600/420 这些估算值是否留够余量。 */
        {
            static uint8_t stack_reported = 0U;
            if ((stack_reported == 0U) && (AttTime_GetMs() > 2000U))
            {
                stack_reported = 1U;
                Bike_ReportStackWatermarks();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/*==============================================================================
 * 任务创建
 *============================================================================*/
/* 任务句柄：栈高水位上报要用（uxTaskGetStackHighWaterMark） */
static TaskHandle_t s_h_sensor;
static TaskHandle_t s_h_oled;
static TaskHandle_t s_h_temp;
static TaskHandle_t s_h_ui;
static TaskHandle_t s_h_cal;

void Bike_App_CreateTasks(void)
{
    /* 五个任务全部静态分配，栈按最坏调用链估算：
         SensorTask: MPU_Update(Mahony 浮点 + sqrtf)
         OledTask  : Display_BuildFrame(snprintf×5 浮点) + OLED_FlushPage
         TempTask  : DS18B20 位操作（无浮点）、任务级看门狗检查
         UiTask    : Log_Printf(vsnprintf 浮点) + Alarm_Evaluate
         CalTask   : MPU_Calibrate（Mahony + sqrtf，运行 15 s）
       估算值不再靠猜：启动后会打印一次各任务的栈高水位（见 UiTask），
       若余量不足 30% 再调大。 */
    static StackType_t  s_sensor_stack[440];
    static StackType_t  s_oled_stack[420];
    static StackType_t  s_temp_stack[300];
    static StackType_t  s_ui_stack[600];
    static StackType_t  s_cal_stack[420];
    static StaticTask_t s_sensor_tcb;
    static StaticTask_t s_oled_tcb;
    static StaticTask_t s_temp_tcb;
    static StaticTask_t s_ui_tcb;
    static StaticTask_t s_cal_tcb;

    s_h_sensor = xTaskCreateStatic(SensorTask, "sensor", 440, NULL, 5U,
                                   s_sensor_stack, &s_sensor_tcb);
    s_h_oled   = xTaskCreateStatic(OledTask,   "oled",   420, NULL, 1U,
                                   s_oled_stack,   &s_oled_tcb);
    s_h_temp   = xTaskCreateStatic(TempTask,   "temp",   300, NULL, 6U,
                                   s_temp_stack,   &s_temp_tcb);
    s_h_ui     = xTaskCreateStatic(UiTask,     "ui",     600, NULL, 2U,
                                   s_ui_stack,     &s_ui_tcb);
    s_h_cal    = xTaskCreateStatic(CalTask,    "cal",    420, NULL, 1U,
                                   s_cal_stack,    &s_cal_tcb);
}

/* 上报各任务栈的历史最小剩余（单位：字）。只在上电后打印一次。 */
void Bike_ReportStackWatermarks(void)
{
    if (s_h_sensor == NULL) { return; }

    Log_Printf("[STACK] free(words) sensor=%u oled=%u temp=%u ui=%u cal=%u\r\n",
               (unsigned)uxTaskGetStackHighWaterMark(s_h_sensor),
               (unsigned)uxTaskGetStackHighWaterMark(s_h_oled),
               (unsigned)uxTaskGetStackHighWaterMark(s_h_temp),
               (unsigned)uxTaskGetStackHighWaterMark(s_h_ui),
               (unsigned)uxTaskGetStackHighWaterMark(s_h_cal));
}

/*==============================================================================
 * 静态分配模式要求应用提供空闲任务的内存
 *============================================================================*/
#if ( configSUPPORT_STATIC_ALLOCATION == 1 )
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer,
                                    StackType_t **ppxIdleTaskStackBuffer,
                                    uint32_t *pulIdleTaskStackSize )
{
    static StaticTask_t xIdleTCB;
    static StackType_t  xIdleStack[64];

    *ppxIdleTaskTCBBuffer   = &xIdleTCB;
    *ppxIdleTaskStackBuffer = xIdleStack;
    *pulIdleTaskStackSize   = (uint32_t)(sizeof(xIdleStack) / sizeof(StackType_t));
}
#endif
