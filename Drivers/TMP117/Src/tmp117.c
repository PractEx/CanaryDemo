/**
  ******************************************************************************
  * @file    tmp117.c
  * @brief   Driver for the Texas Instruments TMP117 high-accuracy digital
  *          temperature sensor over I2C.
  *
  * Read the block comment at the top of tmp117.h first - it covers the chip's
  * behaviour and, importantly, the two ways its bus protocol differs from the
  * BMP384 sharing the same wires.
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
  */

/* Includes ------------------------------------------------------------------*/
#include "tmp117.h"

/* Private define ------------------------------------------------------------*/

/*
 * Register map. Every one of these is 16 bits wide.
 */
#define TMP117_REG_TEMP_RESULT      0x00U   /*!< Signed temperature count    */
#define TMP117_REG_CONFIGURATION    0x01U   /*!< Mode, averaging, flags      */
#define TMP117_REG_THIGH_LIMIT      0x02U
#define TMP117_REG_TLOW_LIMIT       0x03U
#define TMP117_REG_EEPROM_UL        0x04U
#define TMP117_REG_TEMP_OFFSET      0x07U
#define TMP117_REG_DEVICE_ID        0x0FU   /*!< Revision + 0x117            */

/*
 * Configuration register bit fields.
 *
 * The layout, from bit 15 down:
 *   15    HIGH_Alert    (read only)
 *   14    LOW_Alert     (read only)
 *   13    Data_Ready    (read only, self-clearing on read)
 *   12    EEPROM_Busy   (read only)
 *   11:10 MOD           conversion mode
 *   9:7   CONV          conversion cycle time
 *   6:5   AVG           averaging
 *   4     T/nA          therm vs alert mode
 *   3     POL           alert pin polarity
 *   2     DR/Alert      what the ALERT pin reports
 *   1     Soft_Reset
 *   0     (reserved)
 *
 * We only touch MOD, CONV, AVG and Soft_Reset; the alert pin is not wired up
 * on this board, so its settings are left at their power-on values.
 */
#define TMP117_CFG_DATA_READY       0x2000U /*!< Bit 13                      */
#define TMP117_CFG_EEPROM_BUSY      0x1000U /*!< Bit 12                      */
#define TMP117_CFG_SOFT_RESET       0x0002U /*!< Bit 1                       */

#define TMP117_CFG_MODE_SHIFT       10U
#define TMP117_CFG_MODE_MASK        0x0C00U
#define TMP117_CFG_CONV_SHIFT       7U
#define TMP117_CFG_CONV_MASK        0x0380U
#define TMP117_CFG_AVG_SHIFT        5U
#define TMP117_CFG_AVG_MASK         0x0060U

/* DEVICE_ID splits into a 4-bit revision and a 12-bit part number. */
#define TMP117_DEVICE_ID_MASK       0x0FFFU
#define TMP117_REVISION_SHIFT       12U

/* Same rationale as the BMP384 driver: never let a broken bus hang forever. */
#define TMP117_I2C_TIMEOUT_MS       100U

/* The datasheet allows 2 ms for a soft reset; round up for comfort. */
#define TMP117_RESET_DELAY_MS       5U

/* Slack added to the calculated conversion time. */
#define TMP117_CONV_MARGIN_MS       10U

/* Extra time past conv_time_ms before a non-blocking measurement is
   abandoned. Backstop for an unresponsive sensor, not a timing allowance -
   without it a sensor that stops answering would wedge the state machine and
   no further readings would ever be attempted. */
#define TMP117_GRACE_MS             50U

/* Private function prototypes -----------------------------------------------*/
static TMP117_Status_t TMP117_ReadReg(TMP117_HandleTypeDef *handle,
                                      uint8_t reg,
                                      uint16_t *value);
static TMP117_Status_t TMP117_WriteReg(TMP117_HandleTypeDef *handle,
                                       uint8_t reg,
                                       uint16_t value);
static uint16_t TMP117_BuildConfig(const TMP117_Config_t *config,
                                   TMP117_Mode_t mode);

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Read one 16-bit register.
  *
  * The wire format is: send the register number (one byte), then read two
  * bytes back, MOST significant first. That byte order is the thing to watch -
  * the BMP384 on this same bus is little endian, so the two drivers assemble
  * their multi-byte values in opposite directions. Get it backwards here and
  * 25.0 C reads as a wild 16000-ish count instead.
  *
  * Note the address is still shifted left by one, and the register number is
  * still 8 bits (I2C_MEMADD_SIZE_8BIT) even though the register CONTENTS are
  * 16 bits. Those are two different things and it is easy to conflate them.
  */
static TMP117_Status_t TMP117_ReadReg(TMP117_HandleTypeDef *handle,
                                      uint8_t reg,
                                      uint16_t *value)
{
  uint8_t buf[2];

  if (HAL_I2C_Mem_Read(handle->hi2c,
                       (uint16_t)(handle->addr << 1),
                       reg,
                       I2C_MEMADD_SIZE_8BIT,
                       buf,
                       2U,
                       TMP117_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return TMP117_ERR_I2C;
  }

  *value = (uint16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);

  return TMP117_OK;
}

/**
  * @brief  Write one 16-bit register, most significant byte first.
  */
static TMP117_Status_t TMP117_WriteReg(TMP117_HandleTypeDef *handle,
                                       uint8_t reg,
                                       uint16_t value)
{
  uint8_t buf[2];

  buf[0] = (uint8_t)(value >> 8);
  buf[1] = (uint8_t)(value & 0xFFU);

  if (HAL_I2C_Mem_Write(handle->hi2c,
                        (uint16_t)(handle->addr << 1),
                        reg,
                        I2C_MEMADD_SIZE_8BIT,
                        buf,
                        2U,
                        TMP117_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return TMP117_ERR_I2C;
  }

  return TMP117_OK;
}

/**
  * @brief  Assemble a configuration register value.
  *
  * Each setting owns a few bits somewhere in the word, so for each one we mask
  * the value down to its width, shift it up into position, and OR the pieces
  * together. Masking before shifting matters: without it, an out-of-range
  * value would spill into a neighbouring field and change something unrelated.
  *
  * Kept as a separate function purely so the unit tests can check the bit
  * packing directly, rather than inferring it from bus traffic.
  */
static uint16_t TMP117_BuildConfig(const TMP117_Config_t *config,
                                   TMP117_Mode_t mode)
{
  uint16_t reg = 0U;

  reg |= (uint16_t)(((uint16_t)mode << TMP117_CFG_MODE_SHIFT) &
                    TMP117_CFG_MODE_MASK);
  reg |= (uint16_t)(((uint16_t)config->conv_cycle << TMP117_CFG_CONV_SHIFT) &
                    TMP117_CFG_CONV_MASK);
  reg |= (uint16_t)(((uint16_t)config->averaging << TMP117_CFG_AVG_SHIFT) &
                    TMP117_CFG_AVG_MASK);

  return reg;
}

/* Exported functions --------------------------------------------------------*/

float TMP117_RawToCelsius(int16_t raw)
{
  /*
   * One multiply, and it is exact. TMP117_LSB_CELSIUS is 1/128, a power of
   * two, so no precision is lost - unlike most sensor scale factors, this one
   * genuinely round-trips.
   *
   * The cast to float happens before the multiply so that the sign of a
   * negative count is preserved through the conversion.
   */
  return (float)raw * TMP117_LSB_CELSIUS;
}

void TMP117_GetDefaultConfig(TMP117_Config_t *config)
{
  if (config == NULL)
  {
    return;
  }

  /*
   * 8x averaging matches the chip's own power-on default and gives roughly
   * +/-0.1 C for about 125 ms of conversion time. If that 125 ms of blocking
   * is too much for your loop, TMP117_AVG_NONE drops it to ~15.5 ms and is
   * still comfortably better than most temperature sensors.
   */
  config->averaging  = TMP117_AVG_8;
  config->conv_cycle = TMP117_CONV_1_S;
}

TMP117_Status_t TMP117_Init(TMP117_HandleTypeDef *handle,
                            I2C_HandleTypeDef *hi2c,
                            uint8_t addr)
{
  TMP117_Status_t status;
  TMP117_Config_t config;
  uint16_t id;

  if ((handle == NULL) || (hi2c == NULL))
  {
    return TMP117_ERR_PARAM;
  }

  handle->hi2c = hi2c;
  handle->addr = addr;
  handle->device_id = 0U;
  handle->revision = 0U;
  handle->conv_time_ms = 0U;
  handle->state = TMP117_STATE_IDLE;
  handle->ready_at = 0U;
  handle->expire_at = 0U;
  handle->last_status = TMP117_OK;

  /* Step 1: confirm a TMP117 is really there. */
  status = TMP117_ReadReg(handle, TMP117_REG_DEVICE_ID, &id);
  if (status != TMP117_OK)
  {
    return status;
  }

  /*
   * Split the word: the low 12 bits are the part number, the top 4 are a
   * silicon revision. Only the part number is checked - a revision bump is
   * not a reason to refuse to work, and hard-coding the whole word would make
   * this driver fail on a future die for no good reason.
   */
  handle->device_id = (uint16_t)(id & TMP117_DEVICE_ID_MASK);
  handle->revision = (uint8_t)(id >> TMP117_REVISION_SHIFT);

  if (handle->device_id != TMP117_DEVICE_ID)
  {
    return TMP117_ERR_DEVICE_ID;
  }

  /* Step 2: reset, so we start from a known state rather than inheriting
     whatever the previous run left behind. */
  status = TMP117_SoftReset(handle);
  if (status != TMP117_OK)
  {
    return status;
  }

  /* Step 3: apply our settings. */
  TMP117_GetDefaultConfig(&config);

  return TMP117_SetConfig(handle, &config);
}

TMP117_Status_t TMP117_SoftReset(TMP117_HandleTypeDef *handle)
{
  TMP117_Status_t status;

  if (handle == NULL)
  {
    return TMP117_ERR_PARAM;
  }

  status = TMP117_WriteReg(handle,
                           TMP117_REG_CONFIGURATION,
                           TMP117_CFG_SOFT_RESET);
  if (status != TMP117_OK)
  {
    return status;
  }

  /* Busy-wait, but only ever at start-up. */
  HAL_Delay(TMP117_RESET_DELAY_MS);

  return TMP117_OK;
}

TMP117_Status_t TMP117_SetConfig(TMP117_HandleTypeDef *handle,
                                 const TMP117_Config_t *config)
{
  TMP117_Status_t status;
  uint16_t reg;

  if ((handle == NULL) || (config == NULL))
  {
    return TMP117_ERR_PARAM;
  }

  /*
   * Write the settings with the mode set to shutdown. Unlike the BMP384 the
   * TMP117 accepts configuration writes at any time, so this is not a
   * restriction being worked around - it is simply where we want the chip to
   * sit between one-shot readings.
   */
  reg = TMP117_BuildConfig(config, TMP117_MODE_SHUTDOWN);

  status = TMP117_WriteReg(handle, TMP117_REG_CONFIGURATION, reg);
  if (status != TMP117_OK)
  {
    return status;
  }

  handle->config = *config;
  handle->conv_time_ms = TMP117_GetConversionTimeMs(handle);

  return TMP117_OK;
}

uint32_t TMP117_GetConversionTimeMs(const TMP117_HandleTypeDef *handle)
{
  uint32_t ms;

  if (handle == NULL)
  {
    return 0U;
  }

  /*
   * A single conversion takes 15.5 ms, and averaging simply performs several
   * of them back to back. The datasheet quotes the resulting one-shot times
   * directly, so they are listed rather than calculated - 8 * 15.5 is 124, but
   * the datasheet says 125, and the datasheet wins.
   */
  switch (handle->config.averaging)
  {
    case TMP117_AVG_NONE:  ms = 16U;   break;   /* 15.5 ms, rounded up       */
    case TMP117_AVG_8:     ms = 125U;  break;
    case TMP117_AVG_32:    ms = 500U;  break;
    case TMP117_AVG_64:    ms = 1000U; break;
    default:               ms = 1000U; break;   /* Unknown: assume the worst */
  }

  return ms + TMP117_CONV_MARGIN_MS;
}

TMP117_Status_t TMP117_TriggerMeasurement(TMP117_HandleTypeDef *handle)
{
  if (handle == NULL)
  {
    return TMP117_ERR_PARAM;
  }

  /*
   * Writing one-shot mode is what starts the conversion. The chip returns
   * itself to shutdown when it finishes, so this has to be repeated for every
   * reading - exactly like the BMP384's forced mode.
   */
  return TMP117_WriteReg(handle,
                         TMP117_REG_CONFIGURATION,
                         TMP117_BuildConfig(&handle->config,
                                            TMP117_MODE_ONESHOT));
}

TMP117_Status_t TMP117_IsDataReady(TMP117_HandleTypeDef *handle, bool *ready)
{
  TMP117_Status_t status;
  uint16_t reg;

  if ((handle == NULL) || (ready == NULL))
  {
    return TMP117_ERR_PARAM;
  }

  status = TMP117_ReadReg(handle, TMP117_REG_CONFIGURATION, &reg);
  if (status != TMP117_OK)
  {
    *ready = false;
    return status;
  }

  *ready = ((reg & TMP117_CFG_DATA_READY) != 0U);

  return TMP117_OK;
}

TMP117_Status_t TMP117_ReadTemperature(TMP117_HandleTypeDef *handle,
                                       float *celsius)
{
  TMP117_Status_t status;
  uint16_t raw;

  if ((handle == NULL) || (celsius == NULL))
  {
    return TMP117_ERR_PARAM;
  }

  status = TMP117_ReadReg(handle, TMP117_REG_TEMP_RESULT, &raw);
  if (status != TMP117_OK)
  {
    return status;
  }

  /*
   * Reinterpret the 16 bits as signed before scaling. The cast is the whole
   * point of this line: below freezing the register holds a two's-complement
   * negative number, and treating it as unsigned turns -5 C into +506 C.
   */
  *celsius = TMP117_RawToCelsius((int16_t)raw);

  return TMP117_OK;
}

TMP117_Status_t TMP117_Measure(TMP117_HandleTypeDef *handle, float *celsius)
{
  TMP117_Status_t status;
  uint32_t deadline;
  bool ready = false;

  if ((handle == NULL) || (celsius == NULL))
  {
    return TMP117_ERR_PARAM;
  }

  status = TMP117_TriggerMeasurement(handle);
  if (status != TMP117_OK)
  {
    return status;
  }

  /*
   * Same wraparound-safe deadline pattern as the BMP384 driver: compare the
   * SUBTRACTION against zero rather than comparing the tick counts directly,
   * so the loop still behaves when HAL_GetTick() rolls over.
   */
  deadline = HAL_GetTick() + handle->conv_time_ms;

  do
  {
    status = TMP117_IsDataReady(handle, &ready);
    if (status != TMP117_OK)
    {
      return status;
    }
  } while ((!ready) && ((int32_t)(HAL_GetTick() - deadline) < 0));

  if (!ready)
  {
    return TMP117_ERR_TIMEOUT;
  }

  return TMP117_ReadTemperature(handle, celsius);
}

TMP117_Status_t TMP117_Start(TMP117_HandleTypeDef *handle)
{
  TMP117_Status_t status;

  if (handle == NULL)
  {
    return TMP117_ERR_PARAM;
  }

  status = TMP117_TriggerMeasurement(handle);
  if (status != TMP117_OK)
  {
    handle->last_status = status;
    handle->state = TMP117_STATE_IDLE;
    return status;
  }

  handle->ready_at  = HAL_GetTick() + handle->conv_time_ms;
  handle->expire_at = handle->ready_at + TMP117_GRACE_MS;
  handle->state     = TMP117_STATE_CONVERTING;
  handle->last_status = TMP117_OK;

  return TMP117_OK;
}

TMP117_Result_t TMP117_Process(TMP117_HandleTypeDef *handle, float *celsius)
{
  bool ready = false;

  if ((handle == NULL) || (celsius == NULL))
  {
    return TMP117_SAMPLE_FAILED;
  }

  if (handle->state != TMP117_STATE_CONVERTING)
  {
    return TMP117_IDLE;
  }

  /*
   * Wraparound-safe deadline comparison: subtract, then interpret the
   * difference as signed. Comparing the tick values directly breaks across
   * the 32-bit rollover at ~49 days.
   */
  if ((int32_t)(HAL_GetTick() - handle->ready_at) < 0)
  {
    return TMP117_BUSY;   /* Still converting. */
  }

  handle->last_status = TMP117_IsDataReady(handle, &ready);
  if (handle->last_status != TMP117_OK)
  {
    handle->state = TMP117_STATE_IDLE;
    return TMP117_SAMPLE_FAILED;
  }

  if (!ready)
  {
    /* Late. Allow the grace period, then give up rather than staying in this
       state forever and never sampling again. */
    if ((int32_t)(HAL_GetTick() - handle->expire_at) >= 0)
    {
      handle->last_status = TMP117_ERR_TIMEOUT;
      handle->state = TMP117_STATE_IDLE;
      return TMP117_SAMPLE_FAILED;
    }

    return TMP117_BUSY;
  }

  handle->last_status = TMP117_ReadTemperature(handle, celsius);
  handle->state = TMP117_STATE_IDLE;

  return (handle->last_status == TMP117_OK) ? TMP117_SAMPLE_READY
                                            : TMP117_SAMPLE_FAILED;
}
