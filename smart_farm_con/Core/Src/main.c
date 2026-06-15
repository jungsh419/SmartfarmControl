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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can_data.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//LED DEFINE
#define LED_COUNT 16
//
//#define CO2_LIMIT        2000
#define TEMP_LIMIT       25
//#define SOIL_DRY_LIMIT   2000

#define PIR_DETECTED     1
#define FLAME_DETECTED   1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan;

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_ch1;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* Definitions for ActuatorTask */
osThreadId_t ActuatorTaskHandle;
const osThreadAttr_t ActuatorTask_attributes = {
  .name = "ActuatorTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for CanRxTask */
osThreadId_t CanRxTaskHandle;
const osThreadAttr_t CanRxTask_attributes = {
  .name = "CanRxTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for BluetoothTask */
osThreadId_t BluetoothTaskHandle;
const osThreadAttr_t BluetoothTask_attributes = {
  .name = "BluetoothTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for actuatorQueue */
osMessageQueueId_t actuatorQueueHandle;
const osMessageQueueAttr_t actuatorQueue_attributes = {
  .name = "actuatorQueue"
};
/* Definitions for bluetoothQueue */
osMessageQueueId_t bluetoothQueueHandle;
const osMessageQueueAttr_t bluetoothQueue_attributes = {
  .name = "bluetoothQueue"
};
/* USER CODE BEGIN PV */
//bluetooth
uint8_t btRx;

char btCmdBuf[32];
uint8_t btCmdIndex = 0;
uint16_t co2Limit = 2000;
uint16_t soilDryLimit = 2000;

//LED PV
uint8_t led_data[LED_COUNT][3];              // G, R, B ???��
uint16_t pwm_data[(24 * LED_COUNT) + 50];    // WS2812 ?��?��?�� PWM 배열
osSemaphoreId_t ledDmaSemHandle;
osMutexId_t ledMutexHandle;


CAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];

CAN_FilterTypeDef canFilter;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_CAN_Init(void);
static void MX_USART3_UART_Init(void);
void StartActuatorTask(void *argument);
void StartCanRxTask(void *argument);
void StartBluetoothTask(void *argument);

/* USER CODE BEGIN PFP */
//LED
void WS2812_SetLED(uint8_t led, uint8_t red, uint8_t green, uint8_t blue);
void WS2812_Send(void);
void WS2812_SetAll(uint8_t red, uint8_t green, uint8_t blue);


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
		CAN_RX_DATA_t rxMsg;

	    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData);

	    rxMsg.id = RxHeader.StdId;
	    for(int i = 0; i < 8; i++)
	    {
	        rxMsg.data[i] = RxData[i];
	    }

	    osMessageQueuePut(actuatorQueueHandle, &rxMsg, 0, 0);
	    osMessageQueuePut(bluetoothQueueHandle, &rxMsg, 0, 0);

}
void CAN_Filter_Config(void)
{
    canFilter.FilterBank = 0;
    canFilter.FilterMode = CAN_FILTERMODE_IDMASK;
    canFilter.FilterScale = CAN_FILTERSCALE_32BIT;

    canFilter.FilterIdHigh = 0x0000;
    canFilter.FilterIdLow = 0x0000;
    canFilter.FilterMaskIdHigh = 0x0000;
    canFilter.FilterMaskIdLow = 0x0000;

    canFilter.FilterFIFOAssignment = CAN_RX_FIFO0;
    canFilter.FilterActivation = ENABLE;

    HAL_CAN_ConfigFilter(&hcan, &canFilter);
}

void Relay_On(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_RESET);
}

void Relay_Off(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
    HAL_GPIO_WritePin(GPIOx, GPIO_Pin, GPIO_PIN_SET);
}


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
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_CAN_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  //uart2 it
  HAL_UART_Receive_IT(&huart3, &btRx, 1);



//FAN DEFAULT OFF
  HAL_GPIO_WritePin(RELAY_FAN_GPIO_Port,
  	                       RELAY_FAN_Pin,
  	                       GPIO_PIN_SET);
//PUMP DEFAULT OFF
  HAL_GPIO_WritePin(RELAY_PUMP_GPIO_Port,
                    RELAY_PUMP_Pin,
                    GPIO_PIN_SET);

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  ledMutexHandle = osMutexNew(NULL);
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  ledDmaSemHandle = osSemaphoreNew(1, 0, NULL);


  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of actuatorQueue */
  actuatorQueueHandle = osMessageQueueNew (5, 16, &actuatorQueue_attributes);

  /* creation of bluetoothQueue */
  bluetoothQueueHandle = osMessageQueueNew (5, 16, &bluetoothQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ActuatorTask */
  ActuatorTaskHandle = osThreadNew(StartActuatorTask, NULL, &ActuatorTask_attributes);

  /* creation of CanRxTask */
  CanRxTaskHandle = osThreadNew(StartCanRxTask, NULL, &CanRxTask_attributes);

  /* creation of BluetoothTask */
  BluetoothTaskHandle = osThreadNew(StartBluetoothTask, NULL, &BluetoothTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  CAN_Filter_Config();

  if (HAL_CAN_Start(&hcan) != HAL_OK)
  {
      printf("CAN START FAIL\r\n");
  }
  else
  {
      printf("CAN START OK\r\n");
  }

  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
      printf("CAN NOTI FAIL\r\n");
  }
  else
  {
      printf("CAN RX READY\r\n");
  }

  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();
  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

	    HAL_Delay(1000);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  //BUZZER
//	  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
//	  HAL_Delay(5000);
//	  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
//	  HAL_Delay(5000);

	  //LED
/*	    for (int i = 0; i < LED_COUNT; i++)
	    {
	        WS2812_SetLED(i, 255, 0, 0); // RED
	    }

	    WS2812_Send();

	    HAL_Delay(1000);

	    for (int i = 0; i < LED_COUNT; i++)
	    {
	        WS2812_SetLED(i, 0, 0, 0); // OFF
	    }

	    WS2812_Send();

	    HAL_Delay(1000);
*/
	     //FAN ON
//	    HAL_GPIO_WritePin(RELAY_FAN_GPIO_Port,
//	                       RELAY_FAN_Pin,
//	                       GPIO_PIN_RESET);
//
//	    HAL_Delay(3000);
//
//	    // FAN OFF
//	    HAL_GPIO_WritePin(RELAY_FAN_GPIO_Port,
//	                       RELAY_FAN_Pin,
//	                       GPIO_PIN_SET);
//
//	    HAL_Delay(3000);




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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_USART3
                              |RCC_PERIPHCLK_TIM1;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  PeriphClkInit.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN;
  hcan.Init.Prescaler = 4;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 89;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, RELAY_FAN_Pin|BUZZER_Pin|RELAY_PUMP_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RELAY_FAN_Pin BUZZER_Pin RELAY_PUMP_Pin */
  GPIO_InitStruct.Pin = RELAY_FAN_Pin|BUZZER_Pin|RELAY_PUMP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART3)
    {
        if(btRx != '\n' && btRx != '\r' && btCmdIndex < sizeof(btCmdBuf) - 1)
        {
            btCmdBuf[btCmdIndex++] = btRx;
        }
        else
        {
            btCmdBuf[btCmdIndex] = '\0';

            // 일단 앱에서 뭐가 들어오는지 테라텀에 출력
            printf("[BT RX] %s\r\n", btCmdBuf);

            if(strncmp(btCmdBuf, "SOIL:", 5) == 0)
            {
                soilDryLimit = atoi(&btCmdBuf[5]);
                printf("[BT CMD] SOIL LIMIT:%d\r\n", soilDryLimit);
            }
            else if(strncmp(btCmdBuf, "CO2:", 4) == 0)
            {
                co2Limit = atoi(&btCmdBuf[4]);
                printf("[BT CMD] CO2 LIMIT:%d\r\n", co2Limit);
            }
            else if(sscanf(btCmdBuf, "SET CO2:%hu SOIL:%hu", &co2Limit, &soilDryLimit) == 2)
            {
                printf("[BT CMD] CO2 LIMIT:%d\r\n", co2Limit);
                printf("[BT CMD] SOIL LIMIT:%d\r\n", soilDryLimit);
            }
            else
            {
                printf("[BT CMD UNKNOWN]\r\n");
            }

            btCmdIndex = 0;
        }

        HAL_UART_Receive_IT(&huart3, &btRx, 1);
    }
}
//LED
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM1)
    {
        HAL_TIM_PWM_Stop_DMA(&htim1, TIM_CHANNEL_1);
        osSemaphoreRelease(ledDmaSemHandle);
    }
}

void WS2812_SetLED(uint8_t led, uint8_t red, uint8_t green, uint8_t blue)
{
    if (led >= LED_COUNT) return;

    led_data[led][0] = green;
    led_data[led][1] = red;
    led_data[led][2] = blue;
}

void WS2812_Send(void)
{
    osMutexAcquire(ledMutexHandle, osWaitForever);

    uint32_t indx = 0;

    for (int i = 0; i < LED_COUNT; i++)
    {
        for (int color = 0; color < 3; color++)
        {
            for (int bit = 7; bit >= 0; bit--)
            {
                if (led_data[i][color] & (1 << bit))
                    pwm_data[indx++] = 58;
                else
                    pwm_data[indx++] = 29;
            }
        }
    }

    for (int i = 0; i < 50; i++)
    {
        pwm_data[indx++] = 0;
    }

    HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, (uint32_t *)pwm_data, indx);

    osSemaphoreAcquire(ledDmaSemHandle, osWaitForever);

    osMutexRelease(ledMutexHandle);
}

void WS2812_SetAll(uint8_t red, uint8_t green, uint8_t blue)
{
    for (int i = 0; i < LED_COUNT; i++)
    {
        WS2812_SetLED(i, red, green, blue);
    }

    WS2812_Send();
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartActuatorTask */
/**
  * @brief  Function implementing the ActuatorTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartActuatorTask */
void StartActuatorTask(void *argument)
{
  /* USER CODE BEGIN 5 */
    CAN_RX_DATA_t rxMsg;

    uint8_t temp = 0;
    uint8_t humi = 0;
    uint16_t co2 = 0;
    uint16_t soil = 0;
    uint8_t pir = 0;
    uint8_t flame = 0;
  /* Infinite loop */
  for(;;)
  {

	  if(osMessageQueueGet(actuatorQueueHandle, &rxMsg, NULL, osWaitForever) == osOK)
	          {
	              /*
	               * 1. CAN ?���???? ?��?��?�� ?��?��
	               */
	              if(rxMsg.id == CAN_ID_ENV)
	              {
	                  temp = rxMsg.data[0];
	                  humi = rxMsg.data[1];
	                  co2 = (rxMsg.data[2] << 8) | rxMsg.data[3];
	                  soil = (rxMsg.data[4] << 8) | rxMsg.data[5];

	                  printf("[ACT ENV] T:%d H:%d CO2:%d SOIL:%d\r\n",
	                         temp, humi, co2, soil);
	              }

	              /*
	               * 2. CAN ?��벤트 ?��?��?�� ?��?��
	               */
	              else if(rxMsg.id == CAN_ID_EVENT)
	              {
	                  pir = rxMsg.data[0];
	                  flame = rxMsg.data[1];

	                  printf("[ACT EVENT] PIR:%d FLAME:%d\r\n",
	                         pir, flame);
	              }

	              /*
	               * 3. ?�� ?�� ?��?�� ID
	               */
	              else
	              {
	                  printf("[ACT UNKNOWN] ID:0x%03lX\r\n", rxMsg.id);
	              }

	              /*
	               * 4. FAN ?��?��?��?��
	               * CO2�???? ?��?���???? FAN ON
	               */
	              if(co2 >= co2Limit)
	              {
	                  Relay_On(RELAY_FAN_GPIO_Port, RELAY_FAN_Pin);
	                  printf("[CTRL] FAN ON\r\n");
	              }
	              else
	              {
	                  Relay_Off(RELAY_FAN_GPIO_Port, RELAY_FAN_Pin);
	                  printf("[CTRL] FAN OFF\r\n");
	              }

	              /*
	               * 5. PUMP
	               */
	              if(soil >= soilDryLimit)
	              {
	                  Relay_On(RELAY_PUMP_GPIO_Port, RELAY_PUMP_Pin);
	                  printf("[CTRL] PUMP ON\r\n");
	              }
	              else
	              {
	                  Relay_Off(RELAY_PUMP_GPIO_Port, RELAY_PUMP_Pin);
	                  printf("[CTRL] PUMP OFF\r\n");
	              }

	              /*
	               * 6. BUZZER
	               */
	              if(flame == FLAME_DETECTED || pir == PIR_DETECTED )
	              {
	                  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
	                  printf("[CTRL] BUZZER ON\r\n");
	                  WS2812_SetAll(255, 0, 0);
	                  printf("[CTRL] LED ON\r\n");
	              }
	              else
	              {
	                  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
	                  printf("[CTRL] BUZZER OFF\r\n");
	                  WS2812_SetAll(0, 0, 0);
		              printf("[CTRL] LED OFF\r\n");

	              }



	          }
//	  if(osMessageQueueGet(actuatorQueueHandle, &rxMsg, NULL, osWaitForever) == osOK)
//	     {
//	       if(rxMsg.id == CAN_ID_ENV)
//	       {
//	         uint8_t temp = rxMsg.data[0];
//	         uint8_t humi = rxMsg.data[1];
//	         uint16_t co2 = (rxMsg.data[2] << 8) | rxMsg.data[3];
//	         uint16_t soil = (rxMsg.data[4] << 8) | rxMsg.data[5];
//
//	         printf("[ACT] T:%d H:%d CO2:%d SOIL:%d\r\n",
//	                temp, humi, co2, soil);
//	       }
//	       else if(rxMsg.id == CAN_ID_EVENT)
//	       {
//	         printf("[ACT] PIR:%d FLAME:%d\r\n",
//	                rxMsg.data[0], rxMsg.data[1]);
//	       }
//	     }

// FAN,PUMP
//	  	  	Relay_On(RELAY_FAN_GPIO_Port, RELAY_FAN_Pin);
//	        printf("FAN ON\r\n");
//	        Relay_On(RELAY_PUMP_GPIO_Port,RELAY_PUMP_Pin);
//
//	        osDelay(5000);
//
//	        Relay_Off(RELAY_FAN_GPIO_Port, RELAY_FAN_Pin);
//	  	  	Relay_Off(RELAY_PUMP_GPIO_Port,RELAY_PUMP_Pin);
//	        printf("FAN OFF\r\n");
//
//	        osDelay(5000);
//      HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
//      printf("BUZZER ON\r\n");
//      osDelay(1000);
//
//      HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
//      printf("BUZZER OFF\r\n");
//      osDelay(3000);

//      WS2812_SetAll(255, 0, 0);   // RED
//      printf("LED RED ON\r\n");
//      osDelay(1000);
//
//      WS2812_SetAll(0, 0, 0);     // OFF
//      printf("LED OFF\r\n");
//      osDelay(1000);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartCanRxTask */
/**
* @brief Function implementing the CanRxTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCanRxTask */
void StartCanRxTask(void *argument)
{
  /* USER CODE BEGIN StartCanRxTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartCanRxTask */
}

/* USER CODE BEGIN Header_StartBluetoothTask */
/**
* @brief Function implementing the BluetoothTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBluetoothTask */
void StartBluetoothTask(void *argument)
{
  /* USER CODE BEGIN StartBluetoothTask */
  /* Infinite loop */
	CAN_RX_DATA_t rxMsg;

  for(;;)
  {
	  if(osMessageQueueGet(bluetoothQueueHandle,
	                              &rxMsg,
	                              NULL,
	                              osWaitForever) == osOK)
	         {
	             if(rxMsg.id == CAN_ID_ENV)
	             {
	                 uint8_t temp = rxMsg.data[0];
	                 uint8_t humi = rxMsg.data[1];
	                 uint16_t co2 = (rxMsg.data[2] << 8) | rxMsg.data[3];
	                 uint16_t soil = (rxMsg.data[4] << 8) | rxMsg.data[5];

	                 char btBuf[64];

	                 sprintf(btBuf,
	                         "T:%d,H:%d,CO2:%d,SOIL:%d\r\n",
	                         temp, humi, co2, soil);

	                 HAL_UART_Transmit(&huart3,
	                                   (uint8_t*)btBuf,
	                                   strlen(btBuf),
	                                   100);
	             }
	             else if(rxMsg.id == CAN_ID_EVENT)
	             {
	                 uint8_t pir = rxMsg.data[0];
	                 uint8_t flame = rxMsg.data[1];

	                 char btBuf[64];

	                 sprintf(btBuf,
	                         "PIR:%d,FLAME:%d\r\n",
	                         pir, flame);

	                 HAL_UART_Transmit(&huart3,
	                                   (uint8_t*)btBuf,
	                                   strlen(btBuf),
	                                   100);
	             }
	         }

  }
  /* USER CODE END StartBluetoothTask */
}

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

#ifdef  USE_FULL_ASSERT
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
