/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : FreeRTOS 任务创建（原生 API，不用 CMSIS_V2）
  *
  * 为什么不用 CubeMX 默认的 CMSIS_RTOS_V2：
  *   1. 生成的 SysTick_Handler 是空的，HAL 时基与 RTOS tick 都不会走；
  *   2. CMSIS_V2 适配层多一层封装，对本系统的 6 个固定任务没有收益。
  * 本工程直接用 xTaskCreate / vTaskDelayUntil，任务划分见 bike_app.c。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "bike_app.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/**
  * @brief 创建系统全部任务（main.c 通过它进入，唯一入口）。
  *
  * 任务划分见 bike_app.c，当前是 4 个静态任务：
  *   6  TempTask     DS18B20 单总线（位时序敏感，占最高优先级）
  *   5  SensorTask   硬件 I2C1 读 MPU6050，保 10 ms 采样节拍
  *   2  UiTask       报警节奏 + 测速统计 + 串口日志（不碰 I2C）
  *   1  OledTask     软件 I2C 刷 OLED（优先级最低，只在别人睡眠时用 CPU）
  *   1  CalTask      MPU 静止标定（约 15 s，用 vTaskDelay 让出 CPU）
  *
  * 共享资源：MPU 走硬件 I2C1、OLED 走软件 I2C（PB8/PB9），两条总线物理
  * 隔离，因此不需要互斥锁；CalTask 与 SensorTask 共用 I2C1，
  * 由 MPU_IsCalibrating() 标志互斥（标定期间 SensorTask 让出总线）。
  */
void MX_FREERTOS_Init(void)
{
  /* USER CODE BEGIN RTOS_THREADS */
  Bike_App_CreateTasks();
  /* USER CODE END RTOS_THREADS */
}

/* USER CODE END Application */
