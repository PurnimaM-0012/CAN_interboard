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
#include<string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAN_TLE_OPCODE 0x03
#define CAN_HKE_OPCODE 0x04
#define CAN_TLE_MAX_BYTES 480U
#define CAN_HKE_MAX_BYTES 256U
#define CAN_FRAME_DATA_BYTES 480U
#define CAN_ID_TLE 0x123U
#define CAN_ID_HKE 0x123U
#define CAN_ID_OPCODE 0x102U
#define CAN_OPCODE_RX_BUFFER_INDEX 0U
#define MY_TX_ID_TLE      0x123U
#define MY_TX_ID_HKE      0x124U
#define PEER_TX_ID_TLE    0x100U
#define PEER_TX_ID_HKE    0x101U
#define MY_TX_ID_OPCODE    0x125U
#define PEER_TX_ID_OPCODE    0x102U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan2;

/* USER CODE BEGIN PV */
FDCAN_TxHeaderTypeDef TxHeader;
FDCAN_RxHeaderTypeDef RxHeader;
volatile uint8_t flag[1]={0x01};
uint8_t opcode = 0;
uint8_t flagg=0x10;
volatile uint32_t len = 8U;
volatile uint32_t max_len=8U;
static uint8_t RxData[8U];
static uint8_t RxDataFifo1[8U];
static uint8_t RxOpcodeData[8U];
uint8_t res_tle[CAN_TLE_MAX_BYTES];
uint8_t res_hke[CAN_HKE_MAX_BYTES];
volatile uint8_t g_rx_callback_hits=0;
volatile uint8_t g_rx_fifo1_hits=0;
volatile uint8_t g_rx_buffer_hits=0;
uint32_t dlc=0;
uint8_t msg_tle[] = {0x10, 0x25};
uint8_t msg_hke[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,0x09,0xA,0xB,0xC,0xD,0xD,0xE,0x10,0x11,0x12,0x13,0x14};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_FDCAN2_Init(void);
/* USER CODE BEGIN PFP */
void CAN_Config(void);
void CAN_SendMessage(uint32_t id, uint8_t *data,uint8_t len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void CAN_Config(void)
{
	flagg=0x20;
	FDCAN_FilterTypeDef sFilterConfig = {0};

	/* TLE traffic: standard ID CAN_ID_TLE -> Rx FIFO 0 */
	sFilterConfig.IdType = FDCAN_STANDARD_ID;
	sFilterConfig.FilterIndex = 0;
	sFilterConfig.FilterType = FDCAN_FILTER_MASK;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	sFilterConfig.FilterID1 = PEER_TX_ID_TLE ;
	sFilterConfig.FilterID2 = 0x7FFU;

	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
		Error_Handler();

	/* HKE traffic: standard ID CAN_ID_HKE -> Rx FIFO 1 */
	sFilterConfig.FilterIndex = 1;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
	sFilterConfig.FilterID1 = PEER_TX_ID_HKE ;
	sFilterConfig.FilterID2 = 0x7FFU;

	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
		Error_Handler();

	/* OPCODE traffic: standard ID CAN_ID_OPCODE -> dedicated Rx Buffer */
	sFilterConfig.FilterIndex = 2;
	sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXBUFFER;
	sFilterConfig.FilterID1 = PEER_TX_ID_OPCODE ;
	sFilterConfig.FilterID2 = 0x7FFU;
	sFilterConfig.IsCalibrationMsg = 0U;
	sFilterConfig.RxBufferIndex = CAN_OPCODE_RX_BUFFER_INDEX;

	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
		Error_Handler();

	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
			FDCAN_REJECT,
			FDCAN_REJECT,
			FDCAN_FILTER_REMOTE,
			FDCAN_FILTER_REMOTE
	);

	if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_BUFFER_NEW_MESSAGE,
			(1UL << CAN_OPCODE_RX_BUFFER_INDEX)) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
		Error_Handler();
}

void CAN_SendMessage(uint32_t id, uint8_t *data,uint8_t len)
{
	switch(len){
	case 0:
		dlc=FDCAN_DLC_BYTES_0;
		break;
	case 1:
		dlc=FDCAN_DLC_BYTES_1;
		break;
	case 2:
		dlc=FDCAN_DLC_BYTES_2;
				break;
	case 3:
		dlc=FDCAN_DLC_BYTES_3;
				break;
	case 4:
		dlc=FDCAN_DLC_BYTES_4;
				break;
	case 5:
		dlc=FDCAN_DLC_BYTES_5;
				break;
	case 6:
		dlc=FDCAN_DLC_BYTES_6;
				break;
	case 7:
		dlc=FDCAN_DLC_BYTES_7;
				break;
	case 8:
		dlc=FDCAN_DLC_BYTES_8;
				break;
	default:
		dlc=FDCAN_DLC_BYTES_0;
				break;


	}
	TxHeader.Identifier = id;
	TxHeader.IdType = FDCAN_STANDARD_ID;
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;
	TxHeader.DataLength = dlc;
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
	TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	TxHeader.MessageMarker = 0;
	flag[0]=0x20;
	if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, data) != HAL_OK)
		Error_Handler();
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)
	{
		g_rx_callback_hits++;
		flag[0] = 0x30;
		(void)HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader,RxData);
	}
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
	if (RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE)
	{
		g_rx_fifo1_hits++;
		flag[0]=0x40;
		(void)HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader, RxDataFifo1);
	}
}

void HAL_FDCAN_RxBufferNewMessageCallback(FDCAN_HandleTypeDef *hfdcan)
{
	g_rx_buffer_hits++;
	flag[0] = 0x50;
	(void)HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_BUFFER0 + CAN_OPCODE_RX_BUFFER_INDEX,&RxHeader, RxOpcodeData);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  /* USER CODE BEGIN 2 */
  HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 1, 0);
      HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
      HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn, 1, 0);
      HAL_NVIC_EnableIRQ(FDCAN1_IT1_IRQn);
    CAN_Config();
    opcode=CAN_TLE_OPCODE;
    CAN_SendMessage( MY_TX_ID_OPCODE,&opcode,1U);
    HAL_Delay(1000);
    switch(RxOpcodeData[0]){
    		case (uint8_t)CAN_TLE_OPCODE:
    			len=sizeof(msg_tle);
    			uint8_t len1=len;
    			uint8_t k=len1>=8?8:len1;
    			for(int i=0;i<len;i=i+k){
    				if(len1<8){
    			CAN_SendMessage( MY_TX_ID_TLE, (msg_tle+i),len1);
    			HAL_Delay(1000);
    			memcpy(res_tle+i,RxData,len1);
    			k=len1;
    				}
    				else{
    					CAN_SendMessage( MY_TX_ID_TLE, (msg_tle+i),8U);
    					    			HAL_Delay(1000);
    					    			memcpy(res_tle+i,RxData,8);
    				}
    				len1=len1-8;
    			}
    			break;
    		case (uint8_t)CAN_HKE_OPCODE:
    				len=sizeof(msg_hke);
    				len1=len;
    				k=len1>=8?8:len1;
    				for(int i=0;i<len;i=i+k){
    				if(len1<8){
    				CAN_SendMessage( MY_TX_ID_HKE , (msg_hke+i),len1);
    				HAL_Delay(1000);
    				memcpy(res_hke+i,RxDataFifo1,len1);
    				k=len1;
    				}
    				else{
    					CAN_SendMessage( MY_TX_ID_HKE, (msg_hke+i),8U);
    					HAL_Delay(1000);
    					memcpy(res_hke+i,RxDataFifo1,8);
    				}
    				len1=len1-8;
    				}
    				break;
    }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
opcode=CAN_TLE_OPCODE;
    CAN_SendMessage(MY_TX_ID_OPCODE ,&opcode,1U);
    HAL_Delay(1000);
    switch(RxOpcodeData[0]){
    		case (uint8_t)CAN_TLE_OPCODE:
    			len=sizeof(msg_tle);
    			uint8_t len1=len;
    			uint8_t k=len1>=8?8:len1;
    			for(int i=0;i<len;i=i+k){
    				if(len1<8){
    			CAN_SendMessage(MY_TX_ID_TLE, (msg_tle+i),len1);
    			HAL_Delay(1000);
    			memcpy(res_tle+i,RxData,len1);
    			k=len1;
    				}
    				else{
    					CAN_SendMessage(MY_TX_ID_TLE, (msg_tle+i),8U);
    					    			HAL_Delay(1000);
    					    			memcpy(res_tle+i,RxData,8);
    				}
    				len1=len1-8;
    			}
    			break;
    		case (uint8_t)CAN_HKE_OPCODE:
    				len=sizeof(msg_hke);
    				len1=len;
    				k=len1>=8?8:len1;
    				for(int i=0;i<len;i=i+k){
    				if(len1<8){
    				CAN_SendMessage(MY_TX_ID_HKE , (msg_hke+i),len1);
    				HAL_Delay(1000);
    				memcpy(res_hke+i,RxDataFifo1,len1);
    				k=len1;
    				}
    				else{
    					CAN_SendMessage(MY_TX_ID_HKE, (msg_hke+i),8U);
    					HAL_Delay(1000);
    					memcpy(res_hke+i,RxDataFifo1,8);
    				}
    				len1=len1-8;
    				}
    				break;
    }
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 9;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOMEDIUM;
  RCC_OscInitStruct.PLL.PLLFRACN = 3072;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 2;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 24;
  hfdcan1.Init.NominalTimeSeg2 = 25;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.MessageRAMOffset = 0;
  hfdcan1.Init.StdFiltersNbr = 3;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.RxFifo0ElmtsNbr = 8;
  hfdcan1.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxFifo1ElmtsNbr = 8;
  hfdcan1.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.RxBuffersNbr = 1;
  hfdcan1.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan1.Init.TxEventsNbr = 0;
  hfdcan1.Init.TxBuffersNbr = 31;
  hfdcan1.Init.TxFifoQueueElmtsNbr = 1;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan1.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief FDCAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */

  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */

  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = ENABLE;
  hfdcan2.Init.TransmitPause = DISABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 2;
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 24;
  hfdcan2.Init.NominalTimeSeg2 = 25;
  hfdcan2.Init.DataPrescaler = 1;
  hfdcan2.Init.DataSyncJumpWidth = 1;
  hfdcan2.Init.DataTimeSeg1 = 1;
  hfdcan2.Init.DataTimeSeg2 = 1;
  hfdcan2.Init.MessageRAMOffset = 0;
  hfdcan2.Init.StdFiltersNbr = 3;
  hfdcan2.Init.ExtFiltersNbr = 0;
  hfdcan2.Init.RxFifo0ElmtsNbr = 8;
  hfdcan2.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxFifo1ElmtsNbr = 8;
  hfdcan2.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.RxBuffersNbr = 1;
  hfdcan2.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
  hfdcan2.Init.TxEventsNbr = 0;
  hfdcan2.Init.TxBuffersNbr = 1;
  hfdcan2.Init.TxFifoQueueElmtsNbr = 31;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  hfdcan2.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */

  /* USER CODE END FDCAN2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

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
