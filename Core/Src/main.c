/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "fdcan.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "Emm_V5.h"
#include "board.h"
#include "QD4310.h"
#include "fifo.h"
#include "puzzle_config.h"
#include "puzzle_logic.h"
#include "uart_protocol.h"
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

/* USER CODE BEGIN PV */
// 声明全局变量，状态机依靠它们判断
volatile uint8_t emm_motor_reached[4] = {0}; // 记录ID 1,2,3 的到位状态
QD4310_t Motor_4 = {.id = 4, .hfdcan = &hfdcan1};
QD4310_t Motor_5 = {.id = 5, .hfdcan = &hfdcan1};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  board_init();

  // /* 测试 */
  // /* 张大头步进电机测试 */
  // HAL_Delay(5000);
  // Emm_V5_Pos_Control(1, 0, 1000, 220, 3600, 0, 1);
  // HAL_Delay(1);
  // Emm_V5_Pos_Control(2, 1, 1000, 220, 3600, 0, 1);
  // HAL_Delay(1);
  // Emm_V5_Synchronous_motion(0);
  // HAL_Delay(1);
  // Emm_V5_Pos_Control(3, 0, 1000, 220, 7200, 0, 0);
  // HAL_Delay(1);
  // /*QD4310电机测试*/
  // HAL_Delay(1000);
  // QD4310_Enable(&Motor_4);
  // HAL_Delay(1);
  // QD4310_Enable(&Motor_5);
  // HAL_Delay(1);
  // QD4310_SetStepAngle(&Motor_4, -2*QD4310_PI);
  // HAL_Delay(1);
  // QD4310_SetLowSpeed(&Motor_5, 5);

  // 启动 UART 环形 DMA 接收
  extern uint8_t rx_dma_buf[];
  HAL_UART_Receive_DMA(&huart1, rx_dma_buf, 128); // 开启环形搬运

  HAL_Delay(1);
  QD4310_Enable(&Motor_4);
  HAL_Delay(1);
  QD4310_Enable(&Motor_5);

  uint8_t msg[] = "hello\r\n";
  HAL_UART_Transmit(&huart1, msg, sizeof(msg) - 1, 100);
  HAL_UART_Transmit_DMA(&huart1, msg, sizeof(msg) - 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 轮询环形缓冲区指令
    UART_RingBuf_Poll();

    // 执行底层的分布协同状态机
    Puzzle_Task_Run();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  FDCAN_RxHeaderTypeDef RxHeader;
  uint8_t RxData[8];

  if (hfdcan->Instance == FDCAN1) {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK) {

      // 1. 处理 QD4310 伺服电机反馈 (标准帧 0x500段)
      if (RxHeader.IdType == FDCAN_STANDARD_ID) {
        if (RxHeader.Identifier >= 0x500 && RxHeader.Identifier <= 0x508) {
          uint8_t rx_id = RxHeader.Identifier & 0xFF;
          if (rx_id == Motor_4.id) QD4310_Update(&Motor_4, RxData);
          else if (rx_id == Motor_5.id) QD4310_Update(&Motor_5, RxData);
        }
      }
      // 2. 处理 张大头 步进电机反馈 (扩展帧)
      else if (RxHeader.IdType == FDCAN_EXTENDED_ID) {
        uint8_t motor_id = (RxHeader.Identifier >> 8) & 0xFF;
        uint8_t func_code = RxData[0]; // CAN返回帧中，数据第一位通常是功能码

        // 解析 0x3A (读取状态标志) 的返回值
        if (func_code == 0x3A && motor_id <= 3) {
          // 数据第2字节包含状态：Bit1 (0x02) 是到位标志
          emm_motor_reached[motor_id] = (RxData[1] & 0x02) ? 1 : 0;
        }
      }
    }
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
