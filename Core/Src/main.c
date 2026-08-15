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
#include "eth.h"
#include "i2c.h"
#include "icache.h"
#include "tim.h"
#include "usart.h"
#include "usb.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bmp384.h"
#include <math.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Set to 0 to drop the USART3 (ST-Link VCP, 115200 8N1) sample trace. */
#define BMP384_UART_TRACE   1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* BMP384 pressure / temperature sensor on I2C4 (PB8/PB9), sampled once per
   TIM7 update event. TIM7 runs at 250 MHz / 10001 / 50001 = 0.5 Hz. */
static BMP384_HandleTypeDef hbmp384;

/* Set from the TIM7 interrupt, consumed by the main loop. The I2C exchange is
   deliberately kept out of the ISR: a forced-mode conversion needs ~20 ms. */
static volatile uint8_t bmp384_sample_due;

/* Latest results, kept as globals so they can be watched over the debugger. */
BMP384_Data_t   bmp384_last_sample;
uint32_t        bmp384_sample_count;
BMP384_Status_t bmp384_init_status   = BMP384_OK;
BMP384_Status_t bmp384_sample_status = BMP384_OK;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static void BMP384_TraceSample(const BMP384_Data_t *data);
static void BMP384_TraceError(const char *what, BMP384_Status_t status);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_ICACHE_Init();
  MX_ETH_Init();
  MX_USART3_UART_Init();
  MX_USB_PCD_Init();
  MX_TIM1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_I2C4_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */

  /* SparkFun Qwiic Pressure Sensor (BMP384) ships with the ADR jumper set for
     0x77. Solder the jumper to the alternate pads for BMP384_I2C_ADDR_PRIMARY. */
  bmp384_init_status = BMP384_Init(&hbmp384, &hi2c4, BMP384_I2C_ADDR_SECONDARY);
  if (bmp384_init_status == BMP384_OK)
  {
    /* Only run the 0.5 Hz sample tick once the sensor is known good. */
    if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK)
    {
      Error_Handler();
    }
  }
  else
  {
    BMP384_TraceError("init", bmp384_init_status);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (bmp384_sample_due != 0U)
    {
      bmp384_sample_due = 0U;

      bmp384_sample_status = BMP384_Measure(&hbmp384, &bmp384_last_sample);
      if (bmp384_sample_status == BMP384_OK)
      {
        bmp384_sample_count++;
        BMP384_TraceSample(&bmp384_last_sample);
      }
      else
      {
        BMP384_TraceError("measure", bmp384_sample_status);
      }
    }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_CSI;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.CSIState = RCC_CSI_ON;
  RCC_OscInitStruct.CSICalibrationValue = RCC_CSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_CSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 125;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the programming delay
  */
  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
}

/* USER CODE BEGIN 4 */

/**
  * @brief  Timer update callback. TIM7 paces the sensor at 0.5 Hz; the actual
  *         I2C exchange is deferred to the main loop.
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM7)
  {
    bmp384_sample_due = 1U;
  }
}

/**
  * @brief  Emit one sample on USART3. Formatted with integer arithmetic so the
  *         reduced-size newlib printf (nano.specs) is enough.
  */
static void BMP384_TraceSample(const BMP384_Data_t *data)
{
#if BMP384_UART_TRACE
  char line[64];
  int32_t milli_c = (int32_t)lroundf(data->temperature_c * 1000.0f);
  int32_t pascal  = (int32_t)lroundf(data->pressure_pa);
  int32_t abs_mc  = (milli_c < 0) ? -milli_c : milli_c;
  int len;

  len = snprintf(line, sizeof(line),
                 "BMP384 T=%s%ld.%03ld C  P=%ld.%02ld hPa\r\n",
                 (milli_c < 0) ? "-" : "",
                 (long)(abs_mc / 1000), (long)(abs_mc % 1000),
                 (long)(pascal / 100), (long)(pascal % 100));

  if (len > 0)
  {
    HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 100U);
  }
#else
  (void)data;
#endif
}

/**
  * @brief  Report a driver failure on USART3.
  */
static void BMP384_TraceError(const char *what, BMP384_Status_t status)
{
#if BMP384_UART_TRACE
  char line[64];
  int len = snprintf(line, sizeof(line),
                     "BMP384 %s failed, status %d\r\n", what, (int)status);

  if (len > 0)
  {
    HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 100U);
  }
#else
  (void)what;
  (void)status;
#endif
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  MPU_Attributes_InitTypeDef MPU_AttributesInit = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region 0 and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x08FFF000;
  MPU_InitStruct.LimitAddress = 0x08FFFFFF;
  MPU_InitStruct.AttributesIndex = MPU_ATTRIBUTES_NUMBER0;
  MPU_InitStruct.AccessPermission = MPU_REGION_ALL_RO;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Attribute 0 and the memory to be protected
  */
  MPU_AttributesInit.Number = MPU_ATTRIBUTES_NUMBER0;
  MPU_AttributesInit.Attributes = INNER_OUTER(MPU_NOT_CACHEABLE);

  HAL_MPU_ConfigMemoryAttributes(&MPU_AttributesInit);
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
