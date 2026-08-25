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
#include "gnss.h"
#include <math.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Trace on USART3 (ST-Link VCP, 115200 8N1). 0 compiles it out entirely. */
#define BMP384_UART_TRACE   1

/* Bound on the PTP addend handshake - takes a few clock cycles, so this only
   exists so a wrong assumption errors out instead of hanging. */
#define ETH_PPS_ADDEND_TIMEOUT_MS   10U

/* Silence longer than this on the GNSS UART means the receive chain has
   stalled. The module transmits continuously, so there is no legitimate
   quiet period to confuse this with. */
#define GNSS_RX_WATCHDOG_MS         2000U

/*
 * TIM2 counts the GNSS PPS interval. It runs from APB1 at 250 MHz with no
 * prescaler, so one count is 4 ns and a correct 1 Hz pulse is exactly this
 * many counts apart. TIM2 being 32-bit is what makes this work: it wraps
 * every ~17.2 s, comfortably longer than the 1 s being measured, so plain
 * unsigned subtraction gives the right answer even across a wrap.
 */
#define PPS_TICKS_PER_SECOND        250000000UL
#define PPS_NS_PER_TICK             4

/* An interval more than 1 ms from nominal is not a disciplined PPS - it is a
   missed edge, a glitch, or the receiver free-running without a fix. */
#define PPS_PLAUSIBLE_SLIP_TICKS    250000UL

/*
 * Averaging window for the frequency estimate, in seconds.
 *
 * This buys far more than the usual sqrt(N) noise reduction. Consecutive
 * intervals share their endpoints - interval 1 is t1-t0, interval 2 is t2-t1
 * - so summing them telescopes to t100-t0. Every intermediate capture's
 * jitter cancels exactly, and only the first and last edge contribute. The
 * measurement resolution therefore improves by N, not by sqrt(N): with ~20 ns
 * of PPS jitter, a 1 s measurement resolves ~20 ppb and a 100 s measurement
 * resolves ~0.2 ppb.
 *
 * It is computed as a sum of per-second deltas rather than as
 * (last - first), because TIM2 is 32-bit and wraps every 17.2 s. Each
 * one-second delta is under 2^32 and so subtracts correctly across a wrap;
 * the 100-second span would not.
 */
#define PPS_AVG_WINDOW              100U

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

uint32_t        tmp117_overrun_count;

/* Start-up bus scan results. First thing to check when a sensor "isn't
   working": it separates "not on the bus" from "there but misbehaving". */
uint8_t  i2c_scan_found[16];
uint8_t  i2c_scan_count;

/*
 * GNSS: u-blox MAX-M10 on USART2 (PD5/PD6) for NMEA, PPS into PA0 via TIM2
 * channel 1 input capture. Baud is whatever the module is actually set to -
 * measure it rather than trusting the datasheet default.
 *
 * Capture rather than EXTI because the timer latches its counter in hardware
 * at the edge. An interrupt would only tell us the edge happened and leave us
 * reading the counter afterwards, folding ISR entry jitter into every
 * measurement.
 */
static GNSS_HandleTypeDef hgnss;

/* One byte at a time - about one interrupt per byte, which is nothing even
   at 115200. The RX FIFO gives 8 bytes of slack if the ISR is ever late. */
static volatile uint8_t gnss_rx_byte;

/* Raised by the UART ISR when a checksum-valid sentence is complete. */
static volatile uint8_t gnss_sentence_due;

uint32_t gnss_pps_count;       /* PPS edges captured since boot              */
uint32_t gnss_pps_interval;    /* Counts between the last two edges          */
uint32_t gnss_pps_last_capture; /* CCR1 as latched at the last edge.
                                  Mirrored here because reading CCR1 itself
                                  clears the capture flag - see the callback. */
int32_t  gnss_pps_error_ns;    /* interval - nominal, in nanoseconds         */
uint32_t gnss_pps_slips;       /* Intervals implausibly far from 1 s         */

/*
 * Long-baseline frequency estimate. Once gnss_pps_avg_samples reaches
 * PPS_AVG_WINDOW this is the number to trust; the single-second
 * gnss_pps_error_ns is far noisier.
 *
 * Units are nanoseconds per second, which is the same thing as parts per
 * billion - a positive value means the local clock runs fast.
 */
int32_t  gnss_pps_avg_error_ns;
uint16_t gnss_pps_avg_samples;  /* Valid once this reaches PPS_AVG_WINDOW    */
int32_t  gnss_pps_excess_counts;/* Total excess TIM2 counts over the window  */

uint32_t gnss_sentences_ok;    /* Mirrors of hgnss counters, for Live Watch  */
uint32_t gnss_sentences_bad;
uint32_t gnss_uart_errors;   /* UART framing/overrun errors recovered   */

/*
 * Raw receive diagnostics. gnss_rx_bytes separates the two very different
 * failures that both show up as sentences_ok == 0: nothing arriving at all
 * (wiring, or the RX interrupt never firing) versus bytes arriving that do
 * not assemble into valid sentences (baud mismatch, noise).
 *
 * gnss_rx_tail holds the last 32 bytes as received. Readable ASCII here
 * means the UART is fine and the fault is further up; consistent garbage
 * means the baud rate is wrong.
 */
uint32_t gnss_rx_bytes;
char     gnss_rx_tail[32];
uint8_t  gnss_rx_tail_index;

/* Why the receive chain stopped, if it did. gnss_uart_last_error is
   huart2.ErrorCode: 1=parity 2=noise 4=frame 8=overrun. A frame or noise
   error on a line with nothing driving it is what a floating RX pin
   looks like. gnss_rx_rearm_status is the HAL status of the last attempt
   to restart reception - 2 means HAL_BUSY, i.e. the restart was refused. */
uint32_t gnss_uart_last_error;
uint8_t  gnss_rx_rearm_status;
uint32_t gnss_rx_restarts;   /* Times the watchdog revived the stream   */
static uint32_t pps_window[PPS_AVG_WINDOW];
static uint64_t pps_window_sum;
static uint16_t pps_window_index;

static uint32_t gnss_rx_watchdog_at;
static uint32_t gnss_rx_watchdog_mark;
uint8_t  gnss_satellites;
uint8_t  gnss_fix_quality;
uint8_t  gnss_time_valid;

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
static void GNSS_TraceFix(void);
static HAL_StatusTypeDef ETH_PPS_Init(void);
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

  /*
   * GNSS. The parser holds no hardware state, so it just needs clearing.
   *
   * TIM2 must be started explicitly - MX_TIM2_Init() only configures the
   * capture channel, it does not enable it. Without this, PPS edges arrive on
   * PA0 and are silently discarded.
   */
  GNSS_Init(&hgnss);

  if (HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Arm the first receive. The completion callback re-arms it, so this is the
     only place the chain has to be started. */
  if (HAL_UART_Receive_IT(&huart2, (uint8_t *)&gnss_rx_byte, 1U) != HAL_OK)
  {
    TraceError("gnss uart", 1);
  }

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

    /*
     * Both sensors, non-blocking. The state machines live in the drivers now;
     * what stays here is the application policy - when to start a reading,
     * and what to do with one. Neither call blocks, so the two conversions
     * simply overlap.
     */
    if (tmp117_init_status == TMP117_OK)
    {
      if (tmp117_sample_due != 0U)
      {
        /* Consume before acting, so a tick during the conversion is kept. */
        tmp117_sample_due = 0U;
        (void)TMP117_Start(&htmp117);
      }

      switch (TMP117_Process(&htmp117, &tmp117_last_sample))
      {
        case TMP117_SAMPLE_READY:
          tmp117_sample_count++;
          tmp117_sample_status = TMP117_OK;
          TMP117_TraceSample(tmp117_last_sample);
          break;

        case TMP117_SAMPLE_FAILED:
          tmp117_sample_status = htmp117.last_status;
          TraceError("tmp117", (int)tmp117_sample_status);
          break;

        default:   /* IDLE or BUSY - nothing to do yet. */
          break;
      }
    }

    /*
     * Receive watchdog. Whatever corner case stops the interrupt chain - a
     * refused re-arm, an error path that left the peripheral idle - the
     * symptom is identical: the byte count simply stops. Rather than trying
     * to enumerate every cause, notice the silence and restart.
     *
     * The GNSS talks continuously, so more than a couple of seconds without a
     * byte is always a fault, never normal operation.
     */
    if ((int32_t)(HAL_GetTick() - gnss_rx_watchdog_at) >= 0)
    {
      gnss_rx_watchdog_at = HAL_GetTick() + GNSS_RX_WATCHDOG_MS;

      if (gnss_rx_bytes == gnss_rx_watchdog_mark)
      {
        (void)HAL_UART_AbortReceive(&huart2);
        gnss_rx_rearm_status =
            (uint8_t)HAL_UART_Receive_IT(&huart2, (uint8_t *)&gnss_rx_byte, 1U);
        gnss_rx_restarts++;
      }

      gnss_rx_watchdog_mark = gnss_rx_bytes;
    }

    /* A complete NMEA sentence is waiting. Parsed here rather than in the
       ISR because it walks the whole string. */
    if (gnss_sentence_due != 0U)
    {
      gnss_sentence_due = 0U;

      if (GNSS_ParseSentence(&hgnss))
      {
        gnss_satellites    = hgnss.fix.satellites;
        gnss_fix_quality   = hgnss.fix.fix_quality;
        gnss_time_valid    = hgnss.fix.time_valid ? 1U : 0U;
        gnss_sentences_ok  = hgnss.sentences_ok;
        gnss_sentences_bad = hgnss.sentences_bad;

        /* Trace on RMC only. The module emits several sentence types per
           second; keying off one keeps the log to roughly 1 Hz. */
        if (hgnss.sentence[3] == 'R')
        {
          GNSS_TraceFix();
        }
      }
    }

    if (bmp384_init_status == BMP384_OK)
    {
      if (bmp384_sample_due != 0U)
      {
        bmp384_sample_due = 0U;
        (void)BMP384_Start(&hbmp384);
      }

      switch (BMP384_Process(&hbmp384, &bmp384_last_sample))
      {
        case BMP384_SAMPLE_READY:
          bmp384_sample_count++;
          bmp384_sample_status = BMP384_OK;
          BMP384_TraceSample(&bmp384_last_sample);
          break;

        case BMP384_SAMPLE_FAILED:
          bmp384_sample_status = hbmp384.last_status;
          BMP384_TraceError("measure", bmp384_sample_status);
          break;

        default:
          break;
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
    if ((bmp384_sample_due != 0U) || (hbmp384.state != BMP384_STATE_IDLE))
    {
      bmp384_overrun_count++;
    }

    bmp384_sample_due = 1U;
  }
  else if (htim->Instance == TIM6)
  {
    if ((tmp117_sample_due != 0U) || (htmp117.state != TMP117_STATE_IDLE))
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
  * @brief  UART receive-complete callback - one GNSS byte has arrived.
  *
  * Shared across all UARTs, so check the instance first: USART3 carries the
  * debug trace and must not be fed to the parser.
  *
  * Assembling the sentence here is cheap - one compare and a store per byte -
  * and it must happen at interrupt time because the UART has no FIFO enabled.
  * Miss a byte and the sentence is lost. Parsing, which walks the whole
  * string, is deferred to the main loop.
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2)
  {
    return;
  }

  gnss_rx_bytes++;
  gnss_rx_tail[gnss_rx_tail_index] = (char)gnss_rx_byte;
  gnss_rx_tail_index = (uint8_t)((gnss_rx_tail_index + 1U) %
                                 (uint8_t)sizeof(gnss_rx_tail));

  if (GNSS_FeedByte(&hgnss, (char)gnss_rx_byte) == GNSS_SENTENCE_READY)
  {
    gnss_sentence_due = 1U;
  }

  /* Re-arm immediately. Any gap here is a dropped byte, and a refusal here
     is what silently kills the stream - so the status is recorded. */
  gnss_rx_rearm_status =
      (uint8_t)HAL_UART_Receive_IT(&huart2, (uint8_t *)&gnss_rx_byte, 1U);
}

/**
  * @brief  UART error callback - recover the receive chain.
  *
  * A framing or overrun error aborts the pending receive, and without
  * re-arming it the GNSS stream would stop dead and never restart. Overruns
  * are the expected one here: they happen when something blocks long enough
  * for a second byte to arrive before the first was taken.
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART2)
  {
    return;
  }

  gnss_uart_errors++;
  gnss_uart_last_error = huart->ErrorCode;

  /*
   * Abort before re-arming. On several of the HAL's error paths RxState is
   * left BUSY, and HAL_UART_Receive_IT() then just returns HAL_BUSY - the
   * stream stays dead and nothing says so. Aborting first forces the state
   * machine back to READY so the restart can actually take.
   */
  (void)HAL_UART_AbortReceive(huart);

  gnss_rx_rearm_status =
      (uint8_t)HAL_UART_Receive_IT(&huart2, (uint8_t *)&gnss_rx_byte, 1U);
}

/**
  * @brief  TIM2 input-capture callback - a PPS edge landed on PA0.
  *
  * CCR1 holds the counter value latched by hardware at the edge, so the
  * measurement is free of interrupt latency. Only the interval between edges
  * is computed here; the absolute value is meaningless on its own.
  *
  * The subtraction is deliberately plain unsigned arithmetic. TIM2 is 32-bit
  * and wraps every ~17.2 s, so for a 1 s interval the difference comes out
  * correct across a wrap without any special case.
  */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  static uint32_t last_capture;
  static uint8_t  have_previous;
  uint32_t capture;
  uint32_t interval;

  if ((htim->Instance != TIM2) || (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1))
  {
    return;
  }

  /*
   * This read is also what clears the capture flag - CC1IF is cleared by
   * reading CCR1. That is why gnss_pps_last_capture exists: anything else
   * reading CCR1, a debugger's live watch included, can clear the flag before
   * this handler sees it and silently swallow a PPS edge.
   */
  capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

  if (have_previous != 0U)
  {
    interval = capture - last_capture;

    gnss_pps_interval = interval;

    /*
     * Error in nanoseconds per second, which is also parts per billion. A
     * disciplined receiver holds this within a few hundred ns; a large value
     * means the module is free-running rather than locked.
     */
    gnss_pps_error_ns = (int32_t)((int32_t)(interval - PPS_TICKS_PER_SECOND) *
                                  PPS_NS_PER_TICK);

    /* Anything wildly off is a missed or spurious edge, not a real drift
       measurement - count it separately so it does not pollute the reading. */
    if ((interval > (PPS_TICKS_PER_SECOND + PPS_PLAUSIBLE_SLIP_TICKS)) ||
        (interval < (PPS_TICKS_PER_SECOND - PPS_PLAUSIBLE_SLIP_TICKS)))
    {
      gnss_pps_slips++;
    }
    else
    {
      /*
       * Slipped intervals are deliberately excluded rather than reset the
       * window: one missed edge would otherwise throw away 100 s of good
       * measurement, and a frequency estimate does not require the samples
       * to be contiguous.
       *
       * Subtract-then-add keeps the sum correct without rescanning the
       * array. The slot holds 0 until the window has filled once, so the
       * subtraction is harmless on the first pass.
       */
      pps_window_sum -= (uint64_t)pps_window[pps_window_index];
      pps_window[pps_window_index] = interval;
      pps_window_sum += (uint64_t)interval;

      pps_window_index++;
      if (pps_window_index >= PPS_AVG_WINDOW)
      {
        pps_window_index = 0U;
      }

      if (gnss_pps_avg_samples < PPS_AVG_WINDOW)
      {
        gnss_pps_avg_samples++;
      }

      if (gnss_pps_avg_samples >= PPS_AVG_WINDOW)
      {
        /*
         * Total counts the local clock ran long over the whole window, then
         * scaled to ns and divided down to a per-second figure. Dividing
         * last keeps the resolution the long baseline bought us.
         *
         * One 64-bit divide per second is a few hundred cycles - irrelevant
         * at 1 Hz, and it keeps the value ready to read at any moment.
         */
        int64_t excess = (int64_t)pps_window_sum -
                         ((int64_t)PPS_AVG_WINDOW * (int64_t)PPS_TICKS_PER_SECOND);

        gnss_pps_excess_counts = (int32_t)excess;
        gnss_pps_avg_error_ns =
            (int32_t)((excess * PPS_NS_PER_TICK) / (int64_t)PPS_AVG_WINDOW);
      }
    }
  }

  last_capture = capture;
  have_previous = 1U;
  gnss_pps_last_capture = capture;
  gnss_pps_count++;
}

/**
  * @brief  Print the current GNSS state on the debug UART.
  */
static void GNSS_TraceFix(void)
{
#if BMP384_UART_TRACE
  char line[112];
  int len;

  len = snprintf(line, sizeof(line),
                 "GNSS %02u:%02u:%02u fix=%u sats=%u pps=%lu "
                 "err=%ld avg=%ld/%u ppb %s\r\n",
                 (unsigned)hgnss.fix.hours,
                 (unsigned)hgnss.fix.minutes,
                 (unsigned)hgnss.fix.seconds,
                 (unsigned)hgnss.fix.fix_quality,
                 (unsigned)hgnss.fix.satellites,
                 (unsigned long)gnss_pps_count,
                 (long)gnss_pps_error_ns,
                 (long)gnss_pps_avg_error_ns,
                 (unsigned)gnss_pps_avg_samples,
                 GNSS_PpsIsDisciplined(&hgnss) ? "LOCKED" : "unlocked");

  if (len > 0)
  {
    HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)len, 100U);
  }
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
