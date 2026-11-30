/**
  ******************************************************************************
  * @file    app_log.h
  * @brief   非阻塞串口日志（环形缓冲 + 中断发送）
  *
  * 为什么要替换原来的实现
  * ----------------------
  * 原来 bike_app.c 里的 Log_Printf 直接调 HAL_UART_Transmit（阻塞）。
  * 160 字节 @115200 约 14 ms，而 SensorTask 周期只有 10 ms ——
  * 一次日志就把采样节拍顶掉一整拍；UART 异常时还会阻塞满 100 ms。
  *
  * 现在改成：
  *   AppLog_Printf() 只做格式化 + 拷进 512 字节环形缓冲，立即返回；
  *   真正的发送由 USART1 的 TX 中断链式完成（HAL_UART_Transmit_IT），
  *   TxCplt 回调里继续发下一段。
  *
  * 缓冲满时整条消息丢弃并计数，不阻塞调用者。
  *
  * 注意：本模块**不能**用于 HardFault / 断言等故障现场输出 ——
  * 那些路径要求零依赖、可在关中断下工作，请继续用 fault_diag.h 的
  * Fault_Puts/Fault_PutUint（直接轮询寄存器）。
  ******************************************************************************
  */
#ifndef __APP_LOG_H
#define __APP_LOG_H

#include <stdint.h>

/** 初始化（清空缓冲与状态）。必须在 USART1 初始化之后调用。 */
void AppLog_Init(void);

/** 格式化并放入发送队列，不阻塞。 */
void AppLog_Printf(const char *fmt, ...);

/** 因缓冲满被丢弃的消息条数（诊断用）。 */
uint32_t AppLog_GetDropped(void);

#endif /* __APP_LOG_H */
