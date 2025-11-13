/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define VREF        		3.3
#define ADC_VALUE_MAX       4095.0
#define RESISTOR     		9650.0

// Коэффициенты Штейнхарта-Харта для NTC 3950 10k
#define TH_A 1.141155e-03
#define TH_B 2.352275e-04
#define TH_C 8.827456e-08

#define ADC_BUFFER_SIZE            2
#define UART_BUFFER_SIZE           64
#define DATA_PAYLOAD  			   55
#define NUMBERS_OF_START_BYTE      4
#define ADC_CHANELS 			   13
#define SAMPLE_COUNT 			   16
float TEMP1;
float TEMP2;

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */
typedef struct {
	uint8_t start_byte[NUMBERS_OF_START_BYTE];
	uint8_t command;
	uint8_t status;
	uint8_t payload_len;
	uint8_t payload[DATA_PAYLOAD];
	uint8_t crc_one;
	uint8_t crc_two;

} FormatCommandToUART;

typedef enum {
	STATE_WAIT_SYNC = 1,
	STATE_READY_FOR_COMMAND = 2,
	STATE_TX_DATA_TEMP = 3,
	STATE_UNKNOWN_COMMAND = 5
} CommandTypeState;

CommandTypeState Step = STATE_WAIT_SYNC;

typedef enum {
	STATE_OK = 0,
	STATE_ERROR = 1,
	STATE_BUSY = 2,
	STATE_BAD_VALID = 3,
	STATE_UNKNOWN = 4,
	STATE_TIMEOUT = 0xFF
} StateProcess;

typedef enum {
	START_BYTE_ONE = 0x01,
	START_BYTE_TWO = 0x02,
	START_BYTE_TRE = 0x03,
	START_BYTE_FOR = 0x04,
	CMD_WAIT_SYNC = 0x3A,
	CMD_GET_DATA_TEMP = 0x3B,
	CMD_ERROR_RESPONSE = 0xFF
} CommandToPC;

typedef enum {
	RESP_OK = 0x00,
	RESP_BUSY = 0x01,
	RESP_ERROR = 0x02,
	RESP_TIMEOUT = 0x03,
	RESP_INVALID_CRC = 0x04,
	RESP_INVALID_CMD = 0x05,
	RESP_CALIBRATING = 0x06
} ResponseStatus;

FormatCommandToUART TXData;
FormatCommandToUART RXData;

uint16_t adc_buffer[ADC_BUFFER_SIZE];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static CommandTypeState WaitSyncPC(void);
static CommandTypeState WaitCommandState(void);
static CommandTypeState TransmittingDataTemp(void);
static CommandTypeState ReceiveData(FormatCommandToUART *data);
static CommandTypeState SendData(FormatCommandToUART *data);
int16_t Read_Temp(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void StartDMA(void) {
        HAL_UART_Receive_DMA(&huart2, (uint8_t*)&RXData, UART_BUFFER_SIZE);
        HAL_ADC_Start_DMA(&hadc1, (uint32_t*) adc_buffer, ADC_BUFFER_SIZE);
}

CommandTypeState ProcessState(CommandTypeState CurrentState) {
	switch (CurrentState) {
	case STATE_WAIT_SYNC:
		return WaitSyncPC();
	case STATE_READY_FOR_COMMAND:
		return WaitCommandState();
	case STATE_TX_DATA_TEMP:
		return TransmittingDataTemp();
	case STATE_UNKNOWN_COMMAND:
		return STATE_READY_FOR_COMMAND;
	default:
		return STATE_READY_FOR_COMMAND;
	}
}

static CommandTypeState WaitSyncPC(void) {

	StateProcess status = ReceiveData(&RXData);

	if (status == STATE_OK && RXData.command == CMD_WAIT_SYNC) {
		TXData.command = CMD_WAIT_SYNC;
		SendData(&TXData);
		return STATE_READY_FOR_COMMAND;
	} else if (status == STATE_TIMEOUT) {
		return STATE_WAIT_SYNC;
	} else {
		return STATE_ERROR;
	}
}

static CommandTypeState WaitCommandState(void) {

	StateProcess status = ReceiveData(&RXData);

	if (status != STATE_ERROR) {

		switch (RXData.command) {
			case CMD_WAIT_SYNC :
				return STATE_WAIT_SYNC;
			case CMD_GET_DATA_TEMP:
				return STATE_TX_DATA_TEMP;
		}
	}
	return STATE_READY_FOR_COMMAND;
}

static CommandTypeState TransmittingDataTemp(void) {

	int16_t temp1_scaled = (int16_t)(TEMP1 * 100.0);
	int16_t temp2_scaled = (int16_t)(TEMP2 * 100.0);

	TXData.command = CMD_GET_DATA_TEMP;
	// TEMP1 - младший и старший байты
	TXData.payload[0] = temp1_scaled & 0xFF;          // Младший байт TEMP1
	TXData.payload[1] = (temp1_scaled >> 8) & 0xFF;   // Старший байт TEMP1

	// TEMP2 - младший и старший байты
	TXData.payload[2] = temp2_scaled & 0xFF;          // Младший байт TEMP2
	TXData.payload[3] = (temp2_scaled >> 8) & 0xFF;   // Старший байт TEMP2
	SendData(&TXData);
	return STATE_READY_FOR_COMMAND;
}


float ReadTempSensor1(void){
    uint32_t sum_adc = 0;

    // Усредняем несколько измерений ADC
    for(int i = 0; i < SAMPLE_COUNT; i++) {
        sum_adc += adc_buffer[0];  // Суммируем raw значения
        HAL_Delay(1);  // Небольшая задержка между измерениями
    }

    uint16_t adc_avg = sum_adc / SAMPLE_COUNT;

    // Затем вычисляем температуру один раз
    float Vadc = (adc_avg / ADC_VALUE_MAX) * VREF;
    float Rntc = RESISTOR * (Vadc / (VREF - Vadc));
    float lnR = logf(Rntc);
    float invT = TH_A + (TH_B * lnR) + (TH_C * lnR * lnR * lnR);
    float T = 1.0 / invT - 273.15;

    return T;
}

float ReadTempSensor2(void){
    uint32_t sum_adc = 0;

    // Усредняем несколько измерений ADC
    for(int i = 0; i < SAMPLE_COUNT; i++) {
        sum_adc += adc_buffer[1];  // Суммируем raw значения
        HAL_Delay(1);  // Небольшая задержка между измерениями
    }

    uint16_t adc_avg = sum_adc / SAMPLE_COUNT;

    // Затем вычисляем температуру один раз
    float Vadc = (adc_avg / ADC_VALUE_MAX) * VREF;
    float Rntc = RESISTOR * (Vadc / (VREF - Vadc));
    float lnR = logf(Rntc);
    float invT = TH_A + (TH_B * lnR) + (TH_C * lnR * lnR * lnR);
    float T = 1.0 / invT - 273.15;

    return T;
}

uint16_t CalcCRC(const uint8_t *data, uint8_t length) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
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
  MX_ADC1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*) adc_buffer, ADC_BUFFER_SIZE);
 // HAL_UART_Receive_DMA(&huart2, (uint8_t*)&RXData, UART_BUFFER_SIZE);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		TEMP1 = ReadTempSensor1();
		TEMP2 = ReadTempSensor2();
	  Step = ProcessState(Step);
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
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc->Instance == ADC1) {

    }
}

bool CheckStartBytes (FormatCommandToUART *data){

	CommandToPC start_bytes[] = {
        START_BYTE_ONE,
        START_BYTE_TWO,
        START_BYTE_TRE,
        START_BYTE_FOR,
    };

	for (int i=0; i<NUMBERS_OF_START_BYTE; i++){
		if (data->start_byte[i] != start_bytes[i]){
			return false;
		}
	}
	return true;
}

static CommandTypeState ReceiveData(FormatCommandToUART *data) {

	uint8_t buffer_crc[61];

	if (HAL_UART_Receive_DMA(&huart2, (uint8_t*) data, UART_BUFFER_SIZE) == HAL_OK) {
		if (CheckStartBytes(data)){
				uint16_t ReceivedCRC = ((uint16_t)data->crc_one << 8) | data->crc_two;
				buffer_crc[0] = data->command;
				buffer_crc[1] = data->status;
				buffer_crc[2] = data->payload_len;
				// Копируем ВСЕ 58 байт из payload
				memcpy(&buffer_crc[3], data->payload, DATA_PAYLOAD);
				uint16_t CalculateCRC = CalcCRC(buffer_crc , DATA_PAYLOAD+3);

				if (ReceivedCRC != CalculateCRC) {return STATE_ERROR;}
			    else{return STATE_OK;}
			}
		}
	return STATE_ERROR;
}

static CommandTypeState SendData(FormatCommandToUART *data) {

	uint8_t buffer_crc[61];
	// Фиксированный ответ пока что, возможно стоит сделать что бы стартовый байт был неизменным?
	data->start_byte[0] = START_BYTE_ONE;
	data->start_byte[1] = START_BYTE_TWO;
	data->start_byte[2] = START_BYTE_TRE;
	data->start_byte[3] = START_BYTE_FOR;
	data->status = RESP_OK;
	data->payload_len = 2 + DATA_PAYLOAD;

	// Заполняем буфер правильно
	buffer_crc[0] = data->command;
	buffer_crc[1] = data->status;
	buffer_crc[2] = data->payload_len;

	// Копируем ВСЕ 58 байт из payload
	memcpy(&buffer_crc[3], data->payload, DATA_PAYLOAD);

	uint16_t crcValue = CalcCRC(buffer_crc, DATA_PAYLOAD + 3);

	data->crc_one = (crcValue >> 8) & 0xFF;
	data->crc_two = crcValue & 0xFF;

	if (HAL_UART_Transmit_DMA(&huart2, (uint8_t*) data, UART_BUFFER_SIZE)
			!= HAL_OK) {
	return STATE_ERROR;
	}
	return STATE_OK;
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
