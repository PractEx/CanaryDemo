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
#include "tmp117.h"
#include <math.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* Sensor measurement cycle. Two states so the main loop can start a
   conversion and come back later instead of blocking for 20-135 ms. */
typedef enum
{
  SENSOR_IDLE = 0,      /*!< Waiting for the next tick                       */
  SENSOR_CONVERTING     /*!< Conversion started; waiting for it to finish    */
} SensorState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Trace on USART3 (ST-Link VCP, 115200 8N1). 0 compiles it out entirely. */
#define BMP384_UART_TRACE   1

/* Bound on the PTP addend handshake - takes a few clock cycles, so this only
   exists so a wrong assumption errors out instead of hanging. */
#define ETH_PPS_ADDEND_TIMEOUT_MS   10U

/* Slack past a sensor's own conv_time_ms before abandoning the reading.
   Backstop for an unresponsive sensor, not a normal timing allowance. */
#define SENSOR_GRACE_MS             50U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/*
 * BMP384 (0x77) and TMP117 (0x48) share I2C4 on PB8/PB9. Their addresses do
 * not collide, and the bus is only ever touched from the main loop - so there
 * is exactly one owner of it and no locking is needed.
 *
 * Each sensor is paced by its own timer (TIM7 / TIM6) and runs an independent
 * state machine, so their conversions overlap without any coordination.
 * Sampling rates are set in CubeMX; tim.c is generated, so change them there.
 */
static BMP384_HandleTypeDef hbmp384;

/* Set by the TIM7 ISR, consumed by the main loop. volatile because the ISR
   writes it behind the compiler's back. */
static volatile uint8_t bmp384_sample_due;

/* Non-static so they resolve by plain name in Live Watch. */
BMP384_Data_t   bmp384_last_sample;    /* Most recent temperature + pressure */
uint32_t        bmp384_sample_count;   /* Successful readings since boot     */
BMP384_Status_t bmp384_init_status   = BMP384_OK;   /* Result of start-up    */
BMP384_Status_t bmp384_sample_status = BMP384_OK;   /* Result of last read   */

/* 'state' is volatile because the ISR reads it to detect overruns. */
static volatile SensorState_t bmp384_state;
static uint32_t bmp384_ready_at;    /* Tick the conversion should be done at */
static uint32_t bmp384_expire_at;   /* Tick we stop believing it ever will   */

/* Ticks that arrived while the previous reading was still in progress. Should
   stay at zero; anything else means the rate is outrunning the sensor. */
uint32_t        bmp384_overrun_count;

/* TMP117 - same arrangement, paced by TIM6. */
static TMP117_HandleTypeDef htmp117;

static volatile uint8_t tmp117_sample_due;

float           tmp117_last_sample;     /* Most recent temperature, degrees C */
uint32_t        tmp117_sample_count;    /* Successful readings since boot     */
TMP117_Status_t tmp117_init_status   = TMP117_OK;
TMP117_Status_t tmp117_sample_status = TMP117_OK;

static volatile SensorState_t tmp117_state;
static uint32_t tmp117_ready_at;
static uint32_t tmp117_expire_at;
uint32_t        tmp117_overrun_count;

/* Start-up bus scan results. First thing to check when a sensor "isn't
   working": it separates "not on the bus" from "there but misbehaving". */
uint8_t  i2c_scan_found[16];
uint8_t  i2c_scan_count;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static void BMP384_TraceSample(const BMP384_Data_t *data);
static void BMP384_TraceError(const char *what, BMP384_Status_t status);
static void TMP117_TraceSample(float celsius);
static void TraceError(const char *what, int status);
static void I2C_ScanBus(I2C_HandleTypeDef *hi2c);
static HAL_StatusTypeDef ETH_PPS_Init(void);
static void TMP117_Service(void);
static void BMP384_Service(void);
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
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_I2C4_Init();
  MX_TIM7_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  /* Start the PTP clock so ETH_PPS_OUT on PB5 has something to divide.
     Must follow MX_ETH_Init(), which brings the MAC out of reset. */
  if (ETH_PPS_Init() != HAL_OK)
  {
    TraceError("eth pps init", 1);
  }

  /* Log what is actually on the bus, independently of whether any driver
     likes it. Expect 0x48 (TMP117) and 0x77 (BMP384). */
  I2C_ScanBus(&hi2c4);

  /* Must follow MX_I2C4_Init() - both drivers talk to their sensor during
     init. The SparkFun BMP384 board ships strapped for 0x77; a bare sensor
     with SDO low would be BMP384_I2C_ADDR_PRIMARY. */
  bmp384_init_status = BMP384_Init(&hbmp384, &hi2c4, BMP384_I2C_ADDR_SECONDARY);
  tmp117_init_status = TMP117_Init(&htmp117, &hi2c4, TMP117_I2C_ADDR_GND);

  /* Each timer starts only if its own sensor answered, so one missing device
     does not stop the other. _IT is what enables the update interrupt. */
  if (bmp384_init_status == BMP384_OK)
  {
    if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK)
    {
      Error_Handler();
    }
  }

  if (tmp117_init_status == TMP117_OK)
  {
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    {
      Error_Handler();
    }
  }

  if (tmp117_init_status != TMP117_OK)
  {
    TraceError("tmp117 init", (int)tmp117_init_status);
  }

  if (bmp384_init_status != BMP384_OK)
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

    /* Both non-blocking: at most one short I2C transaction per call. */
    TMP117_Service();
    BMP384_Service();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 62;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 4096;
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
    /* Overrun: flag not yet consumed, or still converting from last time.
       Either way the rate is faster than the system can deliver. */
    if ((bmp384_sample_due != 0U) || (bmp384_state != SENSOR_IDLE))
    {
      bmp384_overrun_count++;
    }

    bmp384_sample_due = 1U;
  }
  else if (htim->Instance == TIM6)
  {
    if ((tmp117_sample_due != 0U) || (tmp117_state != SENSOR_IDLE))
    {
      tmp117_overrun_count++;
    }

    tmp117_sample_due = 1U;
  }
  else
  {
    /* Some other timer - not ours. */
  }
}

/**
  * @brief  Print one sample on USART3 (the ST-Link virtual COM port).
  *
  * Formatted with integers because nano.specs printf omits %f unless you link
  * it back in at a cost of several KB. Scale, round, then split: %03ld on the
  * remainder so 23.007 does not print as "23.7", and the sign handled
  * separately because integer division truncates towards zero.
  */
static void BMP384_TraceSample(const BMP384_Data_t *data)
{
#if BMP384_UART_TRACE
  char line[64];
  int32_t milli_c = (int32_t)lroundf(data->temperature_c * 1000.0f);
  int32_t pascal  = (int32_t)lroundf(data->pressure_pa);
  int32_t abs_mc  = (milli_c < 0) ? -milli_c : milli_c;
  int len;

  /* snprintf, not sprintf - bounded by the buffer size. */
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

/* Status number is the BMP384_Status_t value - see bmp384.h. 1 (ERR_I2C)
   means nothing ACKed: wrong address, no power, or missing pull-ups. */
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

/* Integer formatting as in BMP384_TraceSample() - see the note there. */
static void TMP117_TraceSample(float celsius)
{
#if BMP384_UART_TRACE
  char line[64];
  int32_t milli_c = (int32_t)lroundf(celsius * 1000.0f);
  int32_t abs_mc  = (milli_c < 0) ? -milli_c : milli_c;
  int len;

  len = snprintf(line, sizeof(line),
                 "TMP117 T=%s%ld.%03ld C\r\n",
                 (milli_c < 0) ? "-" : "",
                 (long)(abs_mc / 1000), (long)(abs_mc % 1000));

  if (len > 0)
  {
    HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 100U);
  }
#else
  (void)celsius;
#endif
}

/* Plain int so one function serves both drivers; look the value up in the
   matching header, since the two status enums are separate types. */
static void TraceError(const char *what, int status)
{
#if BMP384_UART_TRACE
  char line[64];
  int len = snprintf(line, sizeof(line),
                     "%s failed, status %d\r\n", what, status);

  if (len > 0)
  {
    HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 100U);
  }
#else
  (void)what;
  (void)status;
#endif
}

/**
  * @brief  Probe every valid 7-bit I2C address and report which ones answer.
  *
  * A bare address probe - no registers, no protocol - so it isolates presence
  * from behaviour. Nothing responds at all: bus is dead (pull-ups, swapped
  * SDA/SCL, no power). Others respond but yours does not: that device's
  * address jumper or power. Yours responds but the driver fails: the fault is
  * in what is being said to it.
  *
  * 0x00-0x07 and 0x78-0x7F are reserved by the I2C spec and skipped.
  */
static void I2C_ScanBus(I2C_HandleTypeDef *hi2c)
{
  i2c_scan_count = 0U;

  for (uint8_t addr = 0x08U; addr <= 0x77U; addr++)
  {
    /* Two attempts, 10 ms each - rides out a slow-waking device. */
    if (HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr << 1), 2U, 10U) == HAL_OK)
    {
      if (i2c_scan_count < (uint8_t)(sizeof(i2c_scan_found)))
      {
        i2c_scan_found[i2c_scan_count] = addr;
        i2c_scan_count++;
      }

#if BMP384_UART_TRACE
      {
        char line[48];
        int len = snprintf(line, sizeof(line),
                           "I2C device at 0x%02X\r\n", (unsigned)addr);
        if (len > 0)
        {
          HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 100U);
        }
      }
#endif
    }
  }

#if BMP384_UART_TRACE
  {
    char line[48];
    int len = snprintf(line, sizeof(line),
                       "I2C scan: %u device(s)\r\n", (unsigned)i2c_scan_count);
    if (len > 0)
    {
      HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 100U);
    }
  }
#endif
}

/**
  * @brief  Start the Ethernet PTP clock and enable the 1 Hz PPS output on PB5.
  *
  * PB5 is an output of the MAC's IEEE 1588 timestamp unit, not a GPIO - it
  * stays flat until the PTP system-time counter runs, however it is muxed.
  *
  * The counter advances by SSINC every time a 32-bit accumulator overflows,
  * and 'addend' is what gets added to that accumulator each PTP clock:
  *
  *     overflow rate = f_ptp * addend / 2^32
  *     time rate     = overflow rate * SSINC
  *
  * SSINC = 20 ns needs a 50 MHz overflow rate, so at 250 MHz the addend is
  * 2^32 * 0.2 = 858993459. The addend is the steering knob for disciplining
  * to GNSS_PPS_IN later, and 0.2 of full scale leaves symmetric room to steer
  * both ways. Digital rollover keeps SSINC in whole nanoseconds.
  *
  * The ETH HAL has no PPS support at all, so the last step is a direct
  * register write.
  */
static HAL_StatusTypeDef ETH_PPS_Init(void)
{
  ETH_PTP_ConfigTypeDef ptp = {0};
  uint32_t tickstart;

  /* Fine update is the only mode in which the addend does anything. */
  ptp.Timestamp             = ENABLE;
  ptp.TimestampUpdateMode   = ENABLE;   /* fine, not coarse                  */
  ptp.TimestampInitialize   = ENABLE;
  ptp.TimestampRolloverMode = ENABLE;   /* digital: nanoseconds, not 0.465ns */

  /*
   * MUST stay DISABLE - setting it to ENABLE hangs the MCU forever.
   *
   * HAL bug: HAL_ETH_PTP_SetConfig() writes MACTSCR through MODIFY_REG with a
   * mask covering TSCFUPDT but never sets it, so fine-update mode is CLEARED;
   * it then sets TSADDREG and spins waiting for the hardware to clear it. In
   * coarse mode the addend register is unused, so that never happens
   * (stm32h5xx_hal_eth.c:1585). It only enables fine mode afterwards, at a
   * line it can no longer reach - which also rules out pre-setting TSCFUPDT.
   *
   * So we let the HAL run and latch the addend ourselves below.
   */
  ptp.TimestampAddendUpdate = DISABLE;

  ptp.TimestampSubsecondInc = 20U;          /* nanoseconds per tick          */
  ptp.TimestampAddend       = 858993459U;   /* 2^32 * 0.2                    */

  /* Remaining fields concern timestamping received PTP packets, not PPS. */

  if (HAL_ETH_PTP_SetConfig(&heth, &ptp) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* Fine mode is on now and MACTSAR already holds the value, so this just
     triggers the latch. Bounded, unlike the HAL's version. */
  SET_BIT(ETH->MACTSCR, ETH_MACTSCR_TSADDREG);

  tickstart = HAL_GetTick();
  while (READ_BIT(ETH->MACTSCR, ETH_MACTSCR_TSADDREG) != 0U)
  {
    if ((HAL_GetTick() - tickstart) > ETH_PPS_ADDEND_TIMEOUT_MS)
    {
      return HAL_TIMEOUT;
    }
  }

  /* Simple mode, 1 Hz, on PB5. */
  MODIFY_REG(ETH->MACPPSCR,
             ETH_MACPPSCR_PPSEN0 | ETH_MACPPSCR_PPSCTRL,
             0U);

  return HAL_OK;
}

/**
  * @brief  Advance the TMP117 measurement state machine by one step.
  *
  * At most one short I2C transaction per call; never waits for the sensor.
  * Unlike TMP117_Measure(), which polled data-ready continuously for the whole
  * 125 ms conversion, the wake-up comes from conv_time_ms - so the remaining
  * data-ready check is a correctness check, not the mechanism.
  */
static void TMP117_Service(void)
{
  bool ready = false;

  /* A failed handle holds no valid configuration. */
  if (tmp117_init_status != TMP117_OK)
  {
    return;
  }

  switch (tmp117_state)
  {
    case SENSOR_IDLE:
      if (tmp117_sample_due == 0U)
      {
        break;
      }

      /* Consume before acting, so a tick during the conversion is kept. */
      tmp117_sample_due = 0U;

      tmp117_sample_status = TMP117_TriggerMeasurement(&htmp117);
      if (tmp117_sample_status != TMP117_OK)
      {
        TraceError("tmp117 trigger", (int)tmp117_sample_status);
        break;   /* Stay idle; the next tick retries. */
      }

      tmp117_ready_at  = HAL_GetTick() + htmp117.conv_time_ms;
      tmp117_expire_at = tmp117_ready_at + SENSOR_GRACE_MS;
      tmp117_state     = SENSOR_CONVERTING;
      break;

    case SENSOR_CONVERTING:
      /* Wraparound-safe deadline compare, as in the drivers. */
      if ((int32_t)(HAL_GetTick() - tmp117_ready_at) < 0)
      {
        break;   /* Still converting. */
      }

      tmp117_sample_status = TMP117_IsDataReady(&htmp117, &ready);
      if (tmp117_sample_status != TMP117_OK)
      {
        TraceError("tmp117 drdy", (int)tmp117_sample_status);
        tmp117_state = SENSOR_IDLE;
        break;
      }

      if (!ready)
      {
        /* Give up eventually rather than wedging in this state forever. */
        if ((int32_t)(HAL_GetTick() - tmp117_expire_at) >= 0)
        {
          tmp117_sample_status = TMP117_ERR_TIMEOUT;
          TraceError("tmp117 timeout", (int)tmp117_sample_status);
          tmp117_state = SENSOR_IDLE;
        }
        break;
      }

      tmp117_sample_status = TMP117_ReadTemperature(&htmp117,
                                                    &tmp117_last_sample);
      if (tmp117_sample_status == TMP117_OK)
      {
        tmp117_sample_count++;
        TMP117_TraceSample(tmp117_last_sample);
      }
      else
      {
        TraceError("tmp117 read", (int)tmp117_sample_status);
      }

      tmp117_state = SENSOR_IDLE;
      break;

    default:
      /* Unreachable, but recover rather than wedge. */
      tmp117_state = SENSOR_IDLE;
      break;
  }
}

/**
  * @brief  Advance the BMP384 measurement state machine by one step.
  *
  * Same shape as TMP117_Service(); only the driver calls and the ~20 ms
  * conversion time differ.
  */
static void BMP384_Service(void)
{
  bool ready = false;

  if (bmp384_init_status != BMP384_OK)
  {
    return;
  }

  switch (bmp384_state)
  {
    case SENSOR_IDLE:
      if (bmp384_sample_due == 0U)
      {
        break;
      }

      bmp384_sample_due = 0U;

      bmp384_sample_status = BMP384_TriggerMeasurement(&hbmp384);
      if (bmp384_sample_status != BMP384_OK)
      {
        BMP384_TraceError("trigger", bmp384_sample_status);
        break;
      }

      bmp384_ready_at  = HAL_GetTick() + hbmp384.conv_time_ms;
      bmp384_expire_at = bmp384_ready_at + SENSOR_GRACE_MS;
      bmp384_state     = SENSOR_CONVERTING;
      break;

    case SENSOR_CONVERTING:
      if ((int32_t)(HAL_GetTick() - bmp384_ready_at) < 0)
      {
        break;
      }

      bmp384_sample_status = BMP384_IsDataReady(&hbmp384, &ready);
      if (bmp384_sample_status != BMP384_OK)
      {
        BMP384_TraceError("drdy", bmp384_sample_status);
        bmp384_state = SENSOR_IDLE;
        break;
      }

      if (!ready)
      {
        if ((int32_t)(HAL_GetTick() - bmp384_expire_at) >= 0)
        {
          bmp384_sample_status = BMP384_ERR_TIMEOUT;
          BMP384_TraceError("timeout", bmp384_sample_status);
          bmp384_state = SENSOR_IDLE;
        }
        break;
      }

      bmp384_sample_status = BMP384_ReadData(&hbmp384, &bmp384_last_sample);
      if (bmp384_sample_status == BMP384_OK)
      {
        bmp384_sample_count++;
        BMP384_TraceSample(&bmp384_last_sample);
      }
      else
      {
        BMP384_TraceError("read", bmp384_sample_status);
      }

      bmp384_state = SENSOR_IDLE;
      break;

    default:
      bmp384_state = SENSOR_IDLE;
      break;
  }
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
