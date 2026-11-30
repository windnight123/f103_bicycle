/**
  ******************************************************************************
  * @file    fault_inject.h
  * @brief   故障注入（测试用）：按时间表主动制造故障，验证各条容错分支
  *
  * 为什么需要它
  * ------------
  * 本工程的容错代码（总线恢复、掉线重连、任务看门狗）平时根本不会触发，
  * 改完只能"看起来对"，无法证明真的能救回来。靠拔线、碰线来制造故障
  * 既不可重复也说不清是哪一种。
  *
  * 本模块在 BIKE_FAULT_INJECT_ENABLE=1 时，上电后按固定时间表依次注入：
  *
  *   t=5s    I2C1 总线卡死     拉低 PB7(SDA) 并保持 2s
  *   t=15s   软件 I2C 写失败   让 SoftI2C_Write 直接返回失败，持续 1s
  *   t=25s   MPU 掉线          让 MPU_Update 直接返回错误，持续 3s
  *   t=40s   任务饿死 3.5s     UiTask 忙等，触发 [WDT] 告警
  *
  * 每项注入开始/结束都会打串口标记 `[FI] n/4 ...`，便于与正常日志区分。
  *
  * 关闭方式：bike_config.h 里 BIKE_FAULT_INJECT_ENABLE 置 0。
  * 关闭后整个实现被预处理掉，不占 Flash，也没有任何运行期开销。
  ******************************************************************************
  */
#ifndef __FAULT_INJECT_H
#define __FAULT_INJECT_H

#include <stdint.h>

/**
 * @brief 时间表推进。由 UiTask 每 10ms 调一次（用 TIM4 毫秒时基）。
 */
void FaultInj_Tick(void);

/**
 * @brief MPU 读取是否应当失败（供 mpu6050.c 在 MPU_Update 开头查询）。
 * @return 1 = 注入期，直接返回错误；0 = 正常
 */
uint8_t FaultInj_MpuShouldFail(void);

/**
 * @brief 软件 I2C 写是否应当失败（供 soft_i2c.c 在 SoftI2C_Write 开头查询）。
 * @return 1 = 注入期，直接返回失败；0 = 正常
 */
uint8_t FaultInj_SoftI2cShouldFail(void);

/**
 * @brief 到点则执行"任务饿死"注入（忙等 BIKE_FI_STARVE_MS）。
 *
 * 会阻塞调用者，必须放在**低优先级任务**里调用（本工程放在 UiTask），
 * 否则会把采样任务一起饿死，测不出想看的东西。
 * 只执行一次。
 */
void FaultInj_TaskStarve(void);

#endif /* __FAULT_INJECT_H */
