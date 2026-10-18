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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "chassis.h"          /* 四轮麦轮底盘控制（迁移自 Arduino v6） */
#if defined(VEHICLE_BUILD)
#include "vehicle_arm.h"      /* 整车固件：机械臂与底盘跑在同一个 while(1) 里 */
#endif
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
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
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

  /* USER CODE END 1  */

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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* 启动四路 PWM、上电刹车、启动串口接收中断（输入层） */
  Chassis_Init();

#if defined(VEHICLE_BUILD)
  /* 整车模式：再起 TIM4 三路 50 Hz，把机械臂锁到初始位。
   * 放在 Chassis_Init() 之后是有意的 —— 那一步才把 USART1 接收中断拉开，
   * 机械臂的指令要等第一帧手柄数据进来才有内容。
   * ⚠ 这一步会让三只舵机一起冲向初始位，舵机务必由独立降压供电，
   *    并从接近初始位的位置上电，别让它们从极限位硬拽。 */
  VehicleArm_Init();
#endif

#if defined(VEHICLE_PINPROBE)
  /* 引脚直驱探针（-DVEHICLE_PINPROBE=1）：把四路 PWM 脚改成普通 GPIO，
   * 用软件方波直接推 DRV8833 的第二个输入脚，方向脚保持低 = 前进方向。
   *
   * 判据只有一条：
   *   轮子转   -> 线是通的，问题在"定时器 -> 引脚"（AF 复用/时钟）
   *   轮子不转 -> 线没通，必须查线
   *
   * ⚠ 跑完之后 TIM3 的 PWM 已被停掉且没有恢复，电机不会响应手柄，
   *   属于一次性判定固件，测完必须重烧正式版。 */
  Chassis_PinProbe();
#elif defined(VEHICLE_WHEELTEST)
  /* 逐轮点动自检（-DVEHICLE_WHEELTEST=1）：上电后 FL → FR → RL → RR，
   * 每只先正转 2 s、再反转 2 s，两圈共约 34 s。
   *
   * 判据：
   *   某一只完全没有反应                        -> 那一路电机线/驱动通道断了。
   *                                              ⚠ 这时串口仍然打印 706，
   *                                              因为固件只知道自己的输出，
   *                                              不知道轮子没转。
   *   只有正转不动、反转能转                    -> 该路的 PWM 输入脚没信号
   *   某一只反转                              -> 改 motor_map[] 的 invert */
  /* 跑两轮共约 34 s：一轮太短，人还没盯住就结束了，容易看成"没转"。
   * 单轮排查时可 -DCHASSIS_WHEELTEST_ROUNDS=50 让它一直循环，方便拿表笔量电平。 */
#ifndef CHASSIS_WHEELTEST_ROUNDS
#define CHASSIS_WHEELTEST_ROUNDS 2u
#endif
  for (uint8_t _r = 0; _r < CHASSIS_WHEELTEST_ROUNDS; _r++) {
      Chassis_WheelTest();
  }
#endif

  /* 台架方向校准时，可临时打开下一行（阻塞约 9 秒，逐轮正转 2 秒）：
   *   Chassis_WheelTest();
   * 哪个轮子反了，就把 chassis.c 的 motor_map[] 对应 invert 改成 1。 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if defined(VEHICLE_BUILD)
    VehicleArm_Loop();       /* 机械臂：内部自管 20 ms 节拍，读状态扩展位 */
#endif
    Chassis_Loop();          /* 内部自管 20 ms 节拍：读输入 → 定意图 → 更新输出 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  *
  *  HSE 8 MHz 晶振 → PLL ×9 = 72 MHz
  *  AHB /1 = 72 MHz，APB1 /2 = 36 MHz（TIM3 计数时钟 = 2×36 = 72 MHz），APB2 /1 = 72 MHz
  *  这样 TIM3 的 PSC=0 / ARR=7199 正好得到 10 kHz 的电机 PWM。
  *  LSE 不使用（板载无 32.768 kHz 晶振，开了会卡在 Error_Handler）。
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;      /* 8 MHz × 9 = 72 MHz */
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;     /* 36 MHz */
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;     /* 72 MHz */

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  *
  *  TIM3 四个通道出四路电机 PWM：
  *    CH1 = PA6 / CH2 = PA7 / CH3 = PB0 / CH4 = PB1
  *    PSC = 0，ARR = 7199（CHASSIS_PWM_ARR）→ 72 MHz / 7200 = 10 kHz
  *  四路必须同频，所以集中在同一个定时器上；舵机另用 TIM2/TIM4 出 50 Hz。
  */
static void MX_TIM3_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef      sConfigOC     = {0};

  htim3.Instance               = TIM3;
  htim3.Init.Prescaler         = 0;
  htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim3.Init.Period            = CHASSIS_PWM_ARR;              /* 7199 */
  htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode     = TIM_OCMODE_PWM1;
  sConfigOC.Pulse      = 0;                                    /* 上电占空比 0 */
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) { Error_Handler(); }

  HAL_TIM_MspPostInit(&htim3);
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  *
  *  策略 B 的手柄链路：Nano 读 PS2 → 打包 8 字节帧 → 本串口发给 STM32。
  *  波特率必须与 Nano 侧 LINK_BAUD 一致（38400）。
  *  接收走中断（chassis_link.c 里 HAL_UART_Receive_IT 逐字节收）。
  */
static void MX_USART1_UART_Init(void)
{
  huart1.Instance          = USART1;
  huart1.Init.BaudRate     = 38400;
  huart1.Init.WordLength   = UART_WORDLENGTH_8B;
  huart1.Init.StopBits     = UART_STOPBITS_1;
  huart1.Init.Parity       = UART_PARITY_NONE;
  huart1.Init.Mode         = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  *
  *  方向脚（按实际接线方式配）：
  *    DRV8833（比赛硬件）：每电机 1 个 DIR，只用 PA0 / PA2 / PA4 / PB12；
  *                          PA1 / PA3 / PA5 / PB13 悬空不用。
  *    L298N              ：每电机 IN1/IN2，八个脚全用。
  *  PB5 = DRV8833 的 nSLEEP（SLP），上电拉高使能 H 桥（见 chassis_config.h）。
  *  PA6/PA7/PB0/PB1（TIM3 通道）与 PA9/PA10（USART1）由各自的 Msp 配置。
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : PA0..PA5 + PB12/PB13 (方向脚) */
  GPIO_InitStruct.Pin   = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3
                        | GPIO_PIN_4 | GPIO_PIN_5;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_13;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB5 —— DRV8833 nSLEEP（SLP）
   * 上电即拉高：低电平会让两个 H 桥关闭，电机完全不转。 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);

  /* 上电先把方向脚全部拉低，避免悬空导致电机抖动 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2
                         | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12 | GPIO_PIN_13, GPIO_PIN_RESET);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
