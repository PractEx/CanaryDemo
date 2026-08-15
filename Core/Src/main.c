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

/*
 * Sample trace on USART3, which on this board is the ST-Link virtual COM port:
 * open it in a terminal at 115200 baud, 8 data bits, no parity, 1 stop bit.
 *
 * Set to 0 to compile the trace out entirely. It is behind a #define rather
 * than a runtime flag so that turning it off costs nothing at all - the
 * preprocessor removes the code before the compiler ever sees it.
 */
#define BMP384_UART_TRACE   1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/*
 * BMP384 pressure / temperature sensor, wired to I2C4 on PB8 (SCL) and PB9
 * (SDA). One reading is taken per TIM7 update event.
 *
 * The timer sets the sampling rate: rate = f_TIM7 / ((PSC + 1) * (ARR + 1)),
 * with TIM7 clocked from APB1 at 250 MHz. Both register fields count from
 * zero, which is why each divisor is one more than the value programmed.
 * With PSC = 24999 the counter ticks at 250 MHz / 25000 = 10 kHz (0.1 ms per
 * tick), and with ARR = 4999 it rolls over every 5000 ticks - so exactly
 * 500 ms, or 2 Hz. Change these in CubeMX, not here: tim.c is generated.
 *
 * This is the handle for our one sensor. It holds the bus, the address and the
 * chip's factory calibration, and every driver call takes it as its first
 * argument - so fitting a second BMP384 later would just mean a second handle.
 */
static BMP384_HandleTypeDef hbmp384;

/*
 * The handshake between the timer interrupt and the main loop.
 *
 * The interrupt does not read the sensor itself. A forced-mode conversion
 * takes about 20 ms, and an interrupt handler that blocks for 20 ms starves
 * every other interrupt in the system - including the SysTick that HAL_Delay()
 * and HAL_GetTick() depend on, which is how you deadlock a program. So the ISR
 * does the one thing it can do instantly: it sets a flag and returns. The main
 * loop notices the flag and does the slow work at its leisure.
 *
 * 'volatile' is essential here. It tells the compiler this variable can change
 * behind its back, so it must re-read it from memory every time. Without it,
 * the optimiser sees a loop that tests a variable nothing in the loop modifies
 * and is entitled to hoist the read out - producing a loop that spins forever
 * on a stale value. Any variable shared between an ISR and normal code needs
 * it.
 */
static volatile uint8_t bmp384_sample_due;

/*
 * Latest results. Deliberately globals rather than locals: globals live at a
 * fixed address for the whole run, so you can add them to a debugger watch or
 * live-expression window and see each new reading land without setting a
 * single breakpoint.
 */
BMP384_Data_t   bmp384_last_sample;    /* Most recent temperature + pressure */
uint32_t        bmp384_sample_count;   /* Successful readings since boot     */
BMP384_Status_t bmp384_init_status   = BMP384_OK;   /* Result of start-up    */
BMP384_Status_t bmp384_sample_status = BMP384_OK;   /* Result of last read   */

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

  /*
   * Bring up the sensor. This must happen after MX_I2C4_Init() above, because
   * the driver talks over that bus immediately - it reads the chip ID and the
   * factory calibration before returning.
   *
   * The SparkFun Qwiic Pressure Sensor (BMP384) ships with its ADR jumper set
   * for address 0x77, which is BMP384_I2C_ADDR_SECONDARY. A bare sensor with
   * SDO tied low would instead be BMP384_I2C_ADDR_PRIMARY (0x76).
   */
  bmp384_init_status = BMP384_Init(&hbmp384, &hi2c4, BMP384_I2C_ADDR_SECONDARY);
  if (bmp384_init_status == BMP384_OK)
  {
    /*
     * Start TIM7 in interrupt mode. HAL_TIM_Base_Start_IT() (as opposed to
     * plain HAL_TIM_Base_Start()) is what enables the update interrupt, so
     * that HAL_TIM_PeriodElapsedCallback() below is called on every rollover.
     *
     * We only start it once the sensor has answered. There is no point pacing
     * reads of a device that is not there - and this way a wiring fault shows
     * up as one clear message at boot instead of an error every two seconds.
     */
    if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK)
    {
      Error_Handler();
    }
  }
  else
  {
    /* Sensor missing or miswired. Say so and carry on; the rest of the
       application does not depend on it. */
    BMP384_TraceError("init", bmp384_init_status);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /*
     * The deferred half of the timer handshake. The ISR raised the flag; here
     * is where the actual work happens, safely outside interrupt context.
     *
     * Clear the flag BEFORE doing the work, not after. If TIM7 fires again
     * while we are mid-conversion, clearing first means that tick is recorded
     * and we come straight back round for it; clearing afterwards would wipe
     * it out and silently drop a sample.
     */
    if (bmp384_sample_due != 0U)
    {
      bmp384_sample_due = 0U;

      /* Blocks for roughly 20 ms while the sensor converts. That is fine in
         the main loop - it would not be in the ISR. */
      bmp384_sample_status = BMP384_Measure(&hbmp384, &bmp384_last_sample);

      if (bmp384_sample_status == BMP384_OK)
      {
        bmp384_sample_count++;
        BMP384_TraceSample(&bmp384_last_sample);
      }
      else
      {
        /* Report and keep going. A single dropped reading is not a reason to
           stop the program; the next tick will try again in 500 ms. */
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
  * @brief  Timer update callback - the sensor's heartbeat.
  *
  * The HAL calls this from inside TIM7_IRQHandler() (see stm32h5xx_it.c) every
  * time a timer's counter rolls over. Note the name: it is a single shared
  * callback for ALL timers, not one per timer. That is why the first thing it
  * does is check which timer called it - TIM6 is also running with interrupts
  * enabled and would otherwise trigger a sensor read too.
  *
  * Everything here runs in interrupt context, so it stays as short as
  * physically possible: set a flag, return. The main loop picks it up.
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM7)
  {
    bmp384_sample_due = 1U;
  }
}

/**
  * @brief  Print one sample on USART3 (the ST-Link virtual COM port).
  *
  * The formatting looks roundabout because it avoids printf's %f. This project
  * links the cut-down newlib ("nano.specs"), whose printf leaves out
  * floating-point support unless you pass an extra linker flag to pull it back
  * in - and that flag costs several KB of flash. Converting to integers first
  * sidesteps the issue entirely.
  *
  * The trick is to scale, round, then split. 23.4567 C becomes 23457
  * millidegrees; dividing by 1000 gives the whole part and the remainder gives
  * the fraction, printed with %03ld so that 23.007 does not come out as
  * "23.7". The sign is handled separately because integer division truncates
  * towards zero, which would print -0.5 as "0.-500".
  */
static void BMP384_TraceSample(const BMP384_Data_t *data)
{
#if BMP384_UART_TRACE
  char line[64];
  int32_t milli_c = (int32_t)lroundf(data->temperature_c * 1000.0f);
  int32_t pascal  = (int32_t)lroundf(data->pressure_pa);
  int32_t abs_mc  = (milli_c < 0) ? -milli_c : milli_c;
  int len;

  /* snprintf, not sprintf: it is told the size of the buffer and will not
     write past the end of it. Use it as a habit - a buffer overrun here would
     corrupt whatever happens to sit next to 'line' on the stack. */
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
  *
  * The number printed is the BMP384_Status_t enum value - look it up in
  * bmp384.h. The one you are most likely to see is 1 (BMP384_ERR_I2C), which
  * means nothing acknowledged on the bus: wrong address, sensor not powered,
  * or missing pull-up resistors.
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
