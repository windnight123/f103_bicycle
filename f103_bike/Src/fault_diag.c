/**
  ******************************************************************************
  * @file    fault_diag.c
  * @brief   故障诊断与捕获实现
  *
  * 体积注意事项
  * ------------
  * 初版把每个故障位都写成独立的 Fault_Puts("...") 调用，
  * 导致 Fault_DumpContext 单个函数膨胀到 6632 字节（Flash 占用逼近 88%）。
  * 现改为【查表 + 遍历】：故障位与名称放在同一张 const 表里循环输出，
  * 诊断信息一条不少，体积降到原来的几分之一。
  ******************************************************************************
  */
#include "fault_diag.h"
#include "main.h"

/* FreeRTOS 头：钩子函数要用 TaskHandle_t 与 taskDISABLE_INTERRUPTS */
#include "FreeRTOS.h"
#include "task.h"

/* USART1 寄存器直接访问（HardFault 里不能用 HAL） */
#define USART1_SR_TXE       (1U << 7)

/* 单字符输出：直接轮询 SR，不依赖中断与 HAL */
void Fault_PutChar(char c)
{
    /* 加超时上限，避免在异常里二次死等：
       若 USART1 未被初始化，TXE 永远不为 1。 */
    uint32_t guard = 200000U;
    while (((USART1->SR & USART1_SR_TXE) == 0U) && (guard > 0U))
    {
        guard--;
    }
    if (guard == 0U)
    {
        return;
    }
    USART1->DR = (uint16_t)(uint8_t)c;
}

void Fault_Puts(const char *s)
{
    if (s == NULL)
    {
        return;
    }
    while (*s != '\0')
    {
        if (*s == '\n')
        {
            Fault_PutChar('\r');
        }
        Fault_PutChar(*s);
        s++;
    }
}

void Fault_PutUint(uint32_t v)
{
    char tmp[11];
    int  i = 0;

    if (v == 0U)
    {
        Fault_PutChar('0');
        return;
    }
    while ((v > 0U) && (i < 10))
    {
        tmp[i] = (char)('0' + (v % 10U));
        v /= 10U;
        i++;
    }
    while (i > 0)
    {
        i--;
        Fault_PutChar(tmp[i]);
    }
}

void Fault_PutInt(int32_t v)
{
    if (v < 0)
    {
        Fault_PutChar('-');
        Fault_PutUint((uint32_t)(-(int64_t)v));
    }
    else
    {
        Fault_PutUint((uint32_t)v);
    }
}

void Fault_PutHex(uint32_t v)
{
    static const char hex[] = "0123456789ABCDEF";

    Fault_Puts("0x");
    for (int shift = 28; shift >= 0; shift -= 4)
    {
        Fault_PutChar(hex[(v >> shift) & 0x0FU]);
    }
}

/*==============================================================================
 * 故障位查表
 *
 * 用一张表同时描述"哪一位"和"叫什么"，遍历输出。
 * 体积只随表项线性增长，不会像逐条 if + Puts 那样膨胀。
 *============================================================================*/
typedef struct
{
    uint8_t     bit;
    const char *name;
} fault_bit_t;

/* CFSR 低 8 位 = MemManage */
static const fault_bit_t k_mm[] = {
    { 0, "IACCVIOL"   },   /* 取指违例 */
    { 1, "DACCVIOL"   },   /* 数据访问违例 */
    { 3, "MUNSTKERR"  },   /* 出栈出错 */
    { 4, "MSTKERR"    },   /* 入栈出错 */
    { 5, "MLSPERR"    },   /* 浮点延迟压栈出错 */
    { 7, "MMARVALID"  },   /* MMFAR 有效 */
};
#define K_MM_N  ((uint32_t)(sizeof(k_mm) / sizeof(k_mm[0])))

/* CFSR 中 8 位 = BusFault */
static const fault_bit_t k_bf[] = {
    { 8,  "IBUSERR"    },  /* 取指总线错误 */
    { 9,  "PRECISERR"  },  /* 精确数据总线错误 */
    { 10, "IMPRECISERR"},  /* 不精确总线错误 */
    { 11, "UNSTKERR"   },  /* 出栈出错 */
    { 12, "STKERR"     },  /* 入栈出错 */
    { 13, "LSPERR"     },  /* 浮点延迟压栈出错 */
    { 15, "BFARVALID"  },  /* BFAR 有效 */
};
#define K_BF_N  ((uint32_t)(sizeof(k_bf) / sizeof(k_bf[0])))

/* CFSR 高 16 位 = UsageFault */
static const fault_bit_t k_uf[] = {
    { 16, "UNDEFINSTR" },  /* 未定义指令 */
    { 17, "INVSTATE"   },  /* 非法状态（如 Thumb 位为 0） */
    { 18, "INVPC"      },  /* 非法 PC 加载 */
    { 19, "NOCP"       },  /* 无协处理器 */
    { 24, "UNALIGNED"  },  /* 非对齐访问 */
    { 25, "DIVBYZERO"  },  /* 除零 */
};
#define K_UF_N  ((uint32_t)(sizeof(k_uf) / sizeof(k_uf[0])))

/* 打印一组故障位；命中任意一位则整行输出 */
static void Fault_PrintBits(const fault_bit_t *tab, uint32_t n,
                            uint32_t cfsr, const char *group)
{
    uint8_t hit = 0U;

    for (uint32_t i = 0U; i < n; i++)
    {
        if ((cfsr & (1UL << tab[i].bit)) != 0U)
        {
            if (hit == 0U)
            {
                Fault_Puts("  ");
                Fault_Puts(group);
                Fault_Puts(": ");
            }
            Fault_Puts(tab[i].name);
            Fault_PutChar(' ');
            hit = 1U;
        }
    }
    if (hit != 0U)
    {
        Fault_Puts("\n");
    }
}

/*==============================================================================
 * 复位原因
 *============================================================================*/
static const fault_bit_t k_rst[] = {
    { 27, "POR/PWR "   },   /* 上电/掉电复位 */
    { 26, "PIN "       },   /* 复位引脚 */
    { 28, "SOFTWARE "  },   /* 软件复位 */
    { 29, "IWDG "      },   /* 独立看门狗 */
    { 30, "WWDG "      },   /* 窗口看门狗 */
    { 31, "LOWPOWER "  },   /* 低功耗复位 */
};
#define K_RST_N  ((uint32_t)(sizeof(k_rst) / sizeof(k_rst[0])))

void Fault_ReportResetCause(void)
{
    uint32_t csr = RCC->CSR;

    Fault_Puts("\r\n[BOOT] reset: ");
    uint8_t hit = 0U;
    for (uint32_t i = 0U; i < K_RST_N; i++)
    {
        if ((csr & (1UL << k_rst[i].bit)) != 0U)
        {
            Fault_Puts(k_rst[i].name);
            hit = 1U;
        }
    }
    if (hit == 0U)
    {
        Fault_Puts("unknown");
    }
    Fault_Puts("\r\n");

    RCC->CSR |= RCC_CSR_RMVF;   /* 清标志，便于下次判断 */
}

/*==============================================================================
 * 异常现场
 *============================================================================*/
void Fault_DumpContext(const char *fault_type,
                       const char *assert_info,
                       const char *assert_file,
                       uint32_t    assert_line)
{
    Fault_Puts("\r\n===== FAULT =====\r\n[type] ");
    Fault_Puts((fault_type != NULL) ? fault_type : "unknown");
    Fault_Puts("\r\n");

    if (assert_info != NULL)
    {
        Fault_Puts("[assert] ");
        Fault_Puts(assert_info);
        Fault_Puts("\r\n[at] ");
        Fault_Puts((assert_file != NULL) ? assert_file : "?");
        Fault_PutChar(':');
        Fault_PutUint(assert_line);
        Fault_Puts("\r\n");
    }

    /* ---- Cortex-M3 SCB 故障状态 ----
       CFSR = MMFSR(低8) | BFSR(中8) | UFSR(高16) */
    uint32_t cfsr = SCB->CFSR;

    Fault_Puts("[CFSR] ");
    Fault_PutHex(cfsr);
    Fault_Puts("\r\n");
    Fault_PrintBits(k_mm, K_MM_N, cfsr, "MemManage");
    Fault_PrintBits(k_bf, K_BF_N, cfsr, "BusFault");
    Fault_PrintBits(k_uf, K_UF_N, cfsr, "UsageFault");

    uint32_t hfsr = SCB->HFSR;
    Fault_Puts("[HFSR] ");
    Fault_PutHex(hfsr);
    Fault_Puts("\r\n");
    if ((hfsr & (1UL << 30)) != 0U) { Fault_Puts("  FORCED(由下方故障升级)\r\n"); }
    if ((hfsr & (1UL << 1))  != 0U) { Fault_Puts("  VECTTBL(向量表读取失败)\r\n"); }

    /* MMFAR/BFAR 只在对应 VALID 位为 1 时有意义 */
    if ((cfsr & (1UL << 7)) != 0U)
    {
        Fault_Puts("[MMFAR] ");
        Fault_PutHex(SCB->MMFAR);
        Fault_Puts("\r\n");
    }
    if ((cfsr & (1UL << 15)) != 0U)
    {
        Fault_Puts("[BFAR] ");
        Fault_PutHex(SCB->BFAR);
        Fault_Puts("\r\n");
    }

    Fault_Puts("[SP] MSP=");
    Fault_PutHex(__get_MSP());
    Fault_Puts(" PSP=");
    Fault_PutHex(__get_PSP());
    Fault_Puts("\r\n===== END =====\r\n");
}

/*==============================================================================
 * 断言失败
 *============================================================================*/
void Fault_AssertFailed(const char *expr, const char *file, long line)
{
    Fault_DumpContext("ASSERT", expr, file, (uint32_t)line);
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}

/*==============================================================================
 * FreeRTOS 钩子
 *============================================================================*/

/**
 * @brief 栈溢出钩子（configCHECK_FOR_STACK_OVERFLOW = 2 时启用）。
 *
 * 这是"运行一段时间后自己死"极常见的原因：某任务栈不够，
 * 越界写坏相邻任务的栈或内核数据结构，随后在无关处崩溃。
 * 有了它可以直接指出是哪个任务溢出。
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    Fault_DumpContext("STACK_OVERFLOW", pcTaskName, NULL, 0U);
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}

/** @brief 堆分配失败钩子。本工程任务都用静态分配，触发说明有意外动态内存。 */
void vApplicationMallocFailedHook(void)
{
    Fault_DumpContext("MALLOC_FAILED", NULL, NULL, 0U);
    taskDISABLE_INTERRUPTS();
    for (;;) { }
}
