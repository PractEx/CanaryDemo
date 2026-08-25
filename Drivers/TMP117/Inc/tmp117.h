/**
  ******************************************************************************
  * @file    tmp117.h
  * @brief   Driver for the Texas Instruments TMP117 high-accuracy digital
  *          temperature sensor over I2C.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  * Licensed under the Apache License, Version 2.0 (the "License");
  * you may not use this file except in compliance with the License.
  * You may obtain a copy of the License at
  *
  *     http://www.apache.org/licenses/LICENSE-2.0
  *
  * Unless required by applicable law or agreed to in writing, software
  * distributed under the License is distributed on an "AS IS" BASIS,
  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  * See the License for the specific language governing permissions and
  * limitations under the License.
  *
  ******************************************************************************
  *
  * WHAT THIS CHIP IS
  * -----------------
  * The TMP117 is a digital thermometer accurate to +/-0.1 C without any
  * calibration by you. That last part is the interesting difference from the
  * BMP384 sitting next to it on this bus: the TMP117 is trimmed in the factory
  * and applies the correction internally, so what you read out is already a
  * temperature. There is no coefficient block to fetch and no compensation
  * polynomial to run - just a signed 16-bit count to scale.
  *
  * That scale is fixed: one count is 7.8125 milli-degrees Celsius, which is
  * 1/128 of a degree. So 3200 counts is exactly 25.000 C.
  *
  * HOW IT DIFFERS FROM THE BMP384 ON THE BUS
  * -----------------------------------------
  * Both are I2C devices and both use a register-pointer protocol, but two
  * details differ and mixing them up is a classic source of nonsense readings:
  *
  *   - TMP117 registers are 16 bits wide, not 8. Every access moves two bytes.
  *   - Those two bytes are BIG endian - most significant byte first. The
  *     BMP384's multi-byte values are little endian. Same bus, opposite order.
  *
  * ADDRESSING
  * ----------
  * Four addresses are available, chosen by what the ADD0 pin is tied to. This
  * is why the TMP117 and BMP384 can share one bus without conflict: 0x48..0x4B
  * versus 0x76..0x77.
  *
  * OPERATING MODES
  * ---------------
  * Continuous mode free-runs at a programmed cycle time. One-shot mode takes a
  * single reading and then shuts down, drawing well under a microamp until you
  * ask again.
  *
  * This driver uses one-shot, for the same reason the BMP384 driver uses forced
  * mode: when something else in the system decides when to sample - here a
  * timer - you want the reading taken then, not whenever a free-running
  * internal counter happened to land.
  *
  * TYPICAL USE
  * -----------
  *   TMP117_HandleTypeDef tmp;
  *   TMP117_Init(&tmp, &hi2c4, TMP117_I2C_ADDR_GND);
  *   ...
  *   float celsius;
  *   TMP117_Measure(&tmp, &celsius);
  *
  * TMP117_Measure() blocks for the conversion time, which at the default 8x
  * averaging is about 125 ms - considerably longer than the BMP384's 20 ms, so
  * budget for it. As always, never call a blocking function like this from an
  * interrupt handler; use TMP117_TriggerMeasurement() there instead and pick
  * the result up later with TMP117_IsDataReady() / TMP117_ReadTemperature().
  ******************************************************************************
  */

#ifndef __TMP117_H
#define __TMP117_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h5xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/**
  * 7-bit I2C addresses, selected by the ADD0 pin.
  *
  * Breakout boards expose this as a solder jumper. The SparkFun Qwiic TMP117
  * ships tied to GND, so it answers on 0x48.
  *
  * As with the BMP384 driver, pass the 7-bit value; the driver applies the
  * left shift that ST's HAL expects.
  */
#define TMP117_I2C_ADDR_GND         0x48U   /*!< ADD0 -> GND  (default)      */
#define TMP117_I2C_ADDR_VPLUS       0x49U   /*!< ADD0 -> V+                  */
#define TMP117_I2C_ADDR_SDA         0x4AU   /*!< ADD0 -> SDA                 */
#define TMP117_I2C_ADDR_SCL         0x4BU   /*!< ADD0 -> SCL                 */

/**
  * Expected device ID, held in the low 12 bits of the DEVICE_ID register.
  * The top 4 bits are a silicon revision and are deliberately masked off
  * before comparing - a revision bump must not stop the driver working.
  */
#define TMP117_DEVICE_ID            0x0117U

/**
  * One LSB of the temperature result, in degrees Celsius.
  *
  * Exactly 1/128, so it is representable in binary floating point with no
  * rounding error at all - the conversion is a single exact multiply.
  */
#define TMP117_LSB_CELSIUS          0.0078125f

/* Exported types ------------------------------------------------------------*/

/** Driver return codes. Mirrors BMP384_Status_t so both drivers feel alike. */
typedef enum
{
  TMP117_OK = 0,          /*!< Operation completed successfully              */
  TMP117_ERR_I2C,         /*!< Bus transfer failed: no ACK, bad wiring, etc. */
  TMP117_ERR_DEVICE_ID,   /*!< Something answered, but it is not a TMP117    */
  TMP117_ERR_TIMEOUT,     /*!< Conversion did not finish in the expected time*/
  TMP117_ERR_PARAM        /*!< A NULL pointer or bad argument was passed in  */
} TMP117_Status_t;

/**
  * Conversion mode, as written to bits 11:10 of the configuration register.
  * @note Value 2 is a second encoding of continuous mode and is deliberately
  *       not offered here - one way to say a thing is enough.
  */
typedef enum
{
  TMP117_MODE_CONTINUOUS = 0U,  /*!< Free-runs at the programmed cycle time  */
  TMP117_MODE_SHUTDOWN   = 1U,  /*!< Idle, drawing sub-microamp              */
  TMP117_MODE_ONESHOT    = 3U   /*!< One conversion, then shut down          */
} TMP117_Mode_t;

/**
  * Averaging: how many back-to-back conversions the chip means before
  * reporting. Same trade as the BMP384's oversampling - averaging N readings
  * cuts random noise by roughly sqrt(N), at N times the time and energy.
  *
  * The listed times are how long a single one-shot measurement then takes.
  */
typedef enum
{
  TMP117_AVG_NONE = 0U,   /*!< 1 conversion,  ~15.5 ms - fastest, noisiest   */
  TMP117_AVG_8    = 1U,   /*!< 8 conversions, ~125 ms  - power-on default    */
  TMP117_AVG_32   = 2U,   /*!< 32 conversions, ~500 ms                       */
  TMP117_AVG_64   = 3U    /*!< 64 conversions, ~1000 ms - quietest, slowest  */
} TMP117_Avg_t;

/**
  * Conversion cycle time, bits 9:7 of the configuration register.
  *
  * This only matters in continuous mode: it is the gap between the end of one
  * conversion and the start of the next. In one-shot mode - what this driver
  * uses - it is ignored entirely, because you are the one deciding the cadence.
  *
  * Note the chip enforces cycle >= conversion time: ask for a cycle shorter
  * than the averaging needs and it silently uses the longer of the two.
  */
typedef enum
{
  TMP117_CONV_15_5_MS = 0U,
  TMP117_CONV_125_MS  = 1U,
  TMP117_CONV_250_MS  = 2U,
  TMP117_CONV_500_MS  = 3U,
  TMP117_CONV_1_S     = 4U,   /*!< Power-on default                          */
  TMP117_CONV_4_S     = 5U,
  TMP117_CONV_8_S     = 6U,
  TMP117_CONV_16_S    = 7U
} TMP117_Conv_t;

/** Sensor configuration. Fill with TMP117_GetDefaultConfig() and adjust. */
typedef struct
{
  TMP117_Avg_t  averaging;    /*!< Conversions averaged per result           */
  TMP117_Conv_t conv_cycle;   /*!< Continuous-mode cycle time; unused in
                                   one-shot, but written so that a later
                                   switch to continuous behaves predictably  */
} TMP117_Config_t;

/** Where a measurement has got to. Internal to the driver. */
typedef enum
{
  TMP117_STATE_IDLE = 0,      /*!< Nothing in flight                         */
  TMP117_STATE_CONVERTING     /*!< Conversion started, awaiting the result   */
} TMP117_State_t;

/** What TMP117_Process() did on this call. */
typedef enum
{
  TMP117_IDLE = 0,        /*!< No measurement running; nothing to do         */
  TMP117_BUSY,            /*!< Conversion still in progress                  */
  TMP117_SAMPLE_READY,    /*!< A new reading was written to the out-param    */
  TMP117_SAMPLE_FAILED    /*!< Reading abandoned; handle->last_status says why */
} TMP117_Result_t;

/**
  * Driver handle - one per physical sensor.
  *
  * Note what is NOT here compared with BMP384_HandleTypeDef: no calibration
  * block. The TMP117 corrects itself internally, so there is nothing to cache.
  */
typedef struct
{
  I2C_HandleTypeDef *hi2c;          /*!< I2C bus the sensor is attached to   */
  uint8_t            addr;          /*!< 7-bit device address                */
  uint16_t           device_id;     /*!< DEVICE_ID low 12 bits, as read      */
  uint8_t            revision;      /*!< DEVICE_ID high 4 bits               */
  uint32_t           conv_time_ms;  /*!< One-shot conversion time, worst case*/
  TMP117_Config_t    config;        /*!< Configuration currently in effect   */

  /* Non-blocking measurement state - see TMP117_Start()/TMP117_Process(). */
  TMP117_State_t     state;
  uint32_t           ready_at;      /*!< Tick the conversion should be done  */
  uint32_t           expire_at;     /*!< Tick we stop waiting for it         */
  TMP117_Status_t    last_status;   /*!< Why the last attempt failed         */
} TMP117_HandleTypeDef;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  Convert a raw TMP117 count to degrees Celsius.
  *
  * Split out and made public deliberately: it is pure arithmetic with no bus
  * access, so it can be unit tested exhaustively on a host machine with no
  * sensor and no microcontroller involved. See Tests/test_tmp117.c.
  *
  * The count is SIGNED - below 0 C the register holds a two's-complement
  * negative number, which is why the parameter is int16_t and not uint16_t.
  * Reading it as unsigned is the single most common TMP117 bug: everything
  * looks perfect on the bench and then -5 C reads as +506 C.
  */
float TMP117_RawToCelsius(int16_t raw);

/**
  * @brief  Fill @p config with the driver defaults: 8x averaging, 1 s cycle.
  */
void TMP117_GetDefaultConfig(TMP117_Config_t *config);

/**
  * @brief  Bring the sensor up: verify its identity, reset it, and apply the
  *         default configuration (leaving it shut down between readings).
  * @param  handle  Handle to initialise. May be uninitialised memory on entry.
  * @param  hi2c    I2C peripheral handle; MX_I2C4_Init() must already have run.
  * @param  addr    7-bit device address, e.g. TMP117_I2C_ADDR_GND.
  */
TMP117_Status_t TMP117_Init(TMP117_HandleTypeDef *handle,
                            I2C_HandleTypeDef *hi2c,
                            uint8_t addr);

/**
  * @brief  Issue a soft reset and wait for the sensor to come back.
  */
TMP117_Status_t TMP117_SoftReset(TMP117_HandleTypeDef *handle);

/**
  * @brief  Apply a new averaging / cycle-time configuration and return the
  *         sensor to shutdown.
  */
TMP117_Status_t TMP117_SetConfig(TMP117_HandleTypeDef *handle,
                                 const TMP117_Config_t *config);

/**
  * @brief  Start a single conversion (one-shot mode).
  * @note   Returns as soon as the command is written - the result is not ready
  *         yet. Short enough to be safe from an ISR.
  */
TMP117_Status_t TMP117_TriggerMeasurement(TMP117_HandleTypeDef *handle);

/**
  * @brief  Ask whether the conversion has finished.
  * @note   The data-ready flag is cleared by reading either the configuration
  *         register or the result register - so calling this and then reading
  *         the result is fine, but calling it twice will report false the
  *         second time.
  */
TMP117_Status_t TMP117_IsDataReady(TMP117_HandleTypeDef *handle, bool *ready);

/**
  * @brief  Read the result register and convert it to degrees Celsius.
  */
TMP117_Status_t TMP117_ReadTemperature(TMP117_HandleTypeDef *handle,
                                       float *celsius);

/**
  * @brief  Trigger a conversion, wait for it, and read the result.
  * @note   BLOCKS for the conversion time (~125 ms at the default 8x
  *         averaging). Main-loop or task context only, never an ISR.
  */
TMP117_Status_t TMP117_Measure(TMP117_HandleTypeDef *handle, float *celsius);

/**
  * @brief  One-shot conversion time in milliseconds for the active
  *         configuration. Determined entirely by the averaging setting.
  */
uint32_t TMP117_GetConversionTimeMs(const TMP117_HandleTypeDef *handle);

/* --- Non-blocking measurement ---------------------------------------------
 *
 * The pair below does the same job as TMP117_Measure() without ever waiting.
 * Call Start() when you want a reading, then Process() every pass of your main
 * loop until it returns something other than TMP117_BUSY:
 *
 *   if (tick_arrived) { TMP117_Start(&tmp); }
 *
 *   switch (TMP117_Process(&tmp, &celsius))
 *   {
 *     case TMP117_SAMPLE_READY:  use(celsius);            break;
 *     case TMP117_SAMPLE_FAILED: report(tmp.last_status); break;
 *     default:                                            break;
 *   }
 *
 * Process() performs at most one short I2C transaction per call. It waits out
 * the conversion using conv_time_ms rather than polling the data-ready flag,
 * so the bus stays idle in between instead of being hammered for the whole
 * conversion the way TMP117_Measure() does.
 */

/**
  * @brief  Begin a measurement and arm its deadlines.
  * @retval TMP117_OK, or the error that stopped it starting. Calling this
  *         while a conversion is already running restarts it.
  */
TMP117_Status_t TMP117_Start(TMP117_HandleTypeDef *handle);

/**
  * @brief  Advance the measurement by one step, without blocking.
  * @param  celsius  Written only when TMP117_SAMPLE_READY is returned; left
  *                  untouched otherwise, so a failed reading never replaces
  *                  good data with invented data.
  */
TMP117_Result_t TMP117_Process(TMP117_HandleTypeDef *handle, float *celsius);

#ifdef __cplusplus
}
#endif

#endif /* __TMP117_H */
