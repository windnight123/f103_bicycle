/**
  ******************************************************************************
  * @file    fault_diag.h
  * @brief   故障诊断与捕获：让"死机"留下可读的证据
  *
  * 为什么需要这个模块
  * ------------------
  * 本工程曾出现"运行一段时间后串口和屏幕同时冻结、无任何输出"的问题。
  * 当时的固件在故障时完全静默：
  *   - HardFault_Handler 是空的 while(1)，寄存器全部丢失；
  *   - configASSERT 失败会关中断再死循环，看不出是哪条断言；
  *   - 栈溢出检测没开，跑飞了也无从得知。
  * 结果只能靠读代码猜，效率极低且不可靠。
  *
  * 本模块在故障发生的第一时间把关键信息打到串口，
  * 一次复现即可定位，不必再猜。
  *
  * 设计约束
  * --------
  * 1. HardFault 上下文里【不能调用 HAL】，因为中断已关闭、外设状态未知，
  *    且 HAL 内部可能再次触发异常。因此这里直接轮询 USART1 的寄存器。
  * 2. 不能依赖 C 库的 printf（可能有锁、可能用栈过多），
  *    用自写的十进制/十六进制转换。
  * 3. 输出后不重启，保持停机，便于连调试器查看现场。
  ******************************************************************************
  */
#ifndef __FAULT_DIAG_H
#define __FAULT_DIAG_H

#include <stdint.h>

/**
 * @brief 在 HardFault 等异常里安全输出字符串。
 *
 * 直接轮询 USART1 状态寄存器，不经过 HAL、不申请栈空间、可用在中断上下文。
 * 前提：USART1 已经在正常运行时初始化过（本工程启动即初始化，满足）。
 */
void Fault_Puts(const char *s);

/** 输出单个字符（供其他诊断模块拼装输出时使用）。 */
void Fault_PutChar(char c);

/** 输出有符号/无符号十进制整数。 */
void Fault_PutInt(int32_t v);
void Fault_PutUint(uint32_t v);

/** 输出十六进制（固定 8 位，带 0x 前缀）。 */
void Fault_PutHex(uint32_t v);

/**
 * @brief 记录并打印复位原因。
 *
 * 在 main() 的初始化早期调用一次。可区分：
 *   上电 / 引脚复位 / 软件复位 / 独立看门狗 / 窗口看门狗 / 低功耗 /
 *   软件低功耗。用于判断"死机"究竟是没跑起来、还是被复位了。
 */
void Fault_ReportResetCause(void);

/**
 * @brief 把 Cortex-M3 的故障状态寄存器与出错现场打印出来。
 *
 * 供 HardFault_Handler 与 configASSERT 调用。
 * @param fault_type  故障类型标签，例如 "HardFault" / "ASSERT"
 * @param assert_info 断言失败时的表达式文本，可为 NULL
 * @param assert_file 断言失败时的文件名，可为 NULL
 * @param assert_line 断言失败时的行号，0 表示不用
 * @param msp         异常发生时的栈指针（HardFault 传 MSP，断言传 NULL）
 */
void Fault_DumpContext(const char *fault_type,
                       const char *assert_info,
                       const char *assert_file,
                       uint32_t    assert_line);

#endif /* __FAULT_DIAG_H */
