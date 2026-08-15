/**
  ******************************************************************************
  * @file    bmp384.h
  * @brief   Driver for the Bosch BMP384 barometric pressure / temperature
  *          sensor over I2C.
  *
  * The BMP384 shares its register map and compensation algorithm with the
  * BMP380/BMP388 family. Compensation follows the fixed-point-to-float
  * conversion published in the Bosch BMP3 sensor API.
  *
  * Typical use (forced mode, one conversion per request):
  *
  *   BMP384_HandleTypeDef bmp;
  *   BMP384_Init(&bmp, &hi2c4, BMP384_I2C_ADDR_PRIMARY);
  *   ...
  *   BMP384_Data_t d;
  *   BMP384_Measure(&bmp, &d);   // blocks for the conversion time (~20 ms)
  *
  * For a periodic sampler that must not block in an ISR, split the request:
  * call BMP384_TriggerMeasurement() when the tick fires and poll
  * BMP384_IsDataReady() / BMP384_ReadData() from the main loop.
  ******************************************************************************
  */

#ifndef __BMP384_H
#define __BMP384_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h5xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/** 7-bit I2C addresses. SDO tied low selects the primary address; breakout
    boards that pull SDO high, such as the SparkFun Qwiic BMP384, answer on the
    secondary address instead. */
#define BMP384_I2C_ADDR_PRIMARY     0x76U
#define BMP384_I2C_ADDR_SECONDARY   0x77U

/** Expected content of the CHIP_ID register (shared with BMP380/BMP388). */
#define BMP384_CHIP_ID              0x50U

/* Exported types ------------------------------------------------------------*/

/** Driver return codes. */
typedef enum
{
  BMP384_OK = 0,          /*!< Operation completed successfully              */
  BMP384_ERR_I2C,         /*!< Underlying HAL I2C transfer failed            */
  BMP384_ERR_CHIP_ID,     /*!< CHIP_ID did not match BMP384_CHIP_ID          */
  BMP384_ERR_TIMEOUT,     /*!< Conversion did not complete in time           */
  BMP384_ERR_CONFIG,      /*!< Sensor reported a configuration error         */
  BMP384_ERR_PARAM        /*!< Invalid argument                              */
} BMP384_Status_t;

/** Oversampling settings, applied independently to pressure and temperature. */
typedef enum
{
  BMP384_OSR_X1  = 0x00U,
  BMP384_OSR_X2  = 0x01U,
  BMP384_OSR_X4  = 0x02U,
  BMP384_OSR_X8  = 0x03U,
  BMP384_OSR_X16 = 0x04U,
  BMP384_OSR_X32 = 0x05U
} BMP384_Osr_t;

/** IIR filter coefficient. Normally bypassed when sampling in forced mode. */
typedef enum
{
  BMP384_FILTER_OFF   = 0x00U,
  BMP384_FILTER_C1    = 0x01U,
  BMP384_FILTER_C3    = 0x02U,
  BMP384_FILTER_C7    = 0x03U,
  BMP384_FILTER_C15   = 0x04U,
  BMP384_FILTER_C31   = 0x05U,
  BMP384_FILTER_C63   = 0x06U,
  BMP384_FILTER_C127  = 0x07U
} BMP384_Filter_t;

/** Sensor configuration. */
typedef struct
{
  BMP384_Osr_t    osr_pressure;     /*!< Pressure oversampling               */
  BMP384_Osr_t    osr_temperature;  /*!< Temperature oversampling            */
  BMP384_Filter_t filter;           /*!< IIR filter coefficient              */
} BMP384_Config_t;

/** Trimming parameters, pre-scaled to floating point at init time. */
typedef struct
{
  double par_t1;
  double par_t2;
  double par_t3;
  double par_p1;
  double par_p2;
  double par_p3;
  double par_p4;
  double par_p5;
  double par_p6;
  double par_p7;
  double par_p8;
  double par_p9;
  double par_p10;
  double par_p11;
  double t_lin;                     /*!< Linearised temperature, shared with
                                         the pressure compensation           */
} BMP384_Calib_t;

/** Driver handle. Treat the fields as read-only outside the driver. */
typedef struct
{
  I2C_HandleTypeDef *hi2c;          /*!< I2C bus the sensor is attached to   */
  uint8_t            addr;          /*!< 7-bit device address                */
  uint8_t            chip_id;       /*!< CHIP_ID as read back at init        */
  uint32_t           conv_time_ms;  /*!< Worst-case conversion time          */
  BMP384_Config_t    config;        /*!< Configuration in effect             */
  BMP384_Calib_t     calib;         /*!< Trimming parameters                 */
} BMP384_HandleTypeDef;

/** A compensated measurement. */
typedef struct
{
  float temperature_c;              /*!< Temperature in degrees Celsius      */
  float pressure_pa;                /*!< Pressure in Pascal                  */
} BMP384_Data_t;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  Fill @p config with the driver defaults (pressure x8, temperature
  *         x1, IIR filter bypassed) suited to low-rate forced-mode sampling.
  */
void BMP384_GetDefaultConfig(BMP384_Config_t *config);

/**
  * @brief  Reset the sensor, verify its identity, read the trimming
  *         parameters and apply the default configuration.
  * @param  handle  Handle to initialise.
  * @param  hi2c    Initialised I2C peripheral handle.
  * @param  addr    7-bit device address.
  */
BMP384_Status_t BMP384_Init(BMP384_HandleTypeDef *handle,
                            I2C_HandleTypeDef *hi2c,
                            uint8_t addr);

/**
  * @brief  Apply a new oversampling / filter configuration. The sensor must be
  *         in sleep mode, which is where it sits between forced measurements.
  */
BMP384_Status_t BMP384_SetConfig(BMP384_HandleTypeDef *handle,
                                 const BMP384_Config_t *config);

/**
  * @brief  Issue a soft reset and wait for the sensor to become ready.
  */
BMP384_Status_t BMP384_SoftReset(BMP384_HandleTypeDef *handle);

/**
  * @brief  Start a single conversion in forced mode. Returns as soon as the
  *         command has been written; the sensor needs
  *         @ref BMP384_GetConversionTimeMs milliseconds to finish.
  */
BMP384_Status_t BMP384_TriggerMeasurement(BMP384_HandleTypeDef *handle);

/**
  * @brief  Report whether both pressure and temperature results are ready.
  */
BMP384_Status_t BMP384_IsDataReady(BMP384_HandleTypeDef *handle, bool *ready);

/**
  * @brief  Read the raw result registers and compensate them.
  * @note   Reading the data registers clears the data-ready flags.
  */
BMP384_Status_t BMP384_ReadData(BMP384_HandleTypeDef *handle,
                                BMP384_Data_t *data);

/**
  * @brief  Trigger a conversion, wait for it to complete and read the result.
  *         Blocks for roughly the conversion time, so call it from task or
  *         main-loop context rather than from an interrupt handler.
  */
BMP384_Status_t BMP384_Measure(BMP384_HandleTypeDef *handle,
                               BMP384_Data_t *data);

/**
  * @brief  Worst-case conversion time in milliseconds for the active
  *         configuration.
  */
uint32_t BMP384_GetConversionTimeMs(const BMP384_HandleTypeDef *handle);

#ifdef __cplusplus
}
#endif

#endif /* __BMP384_H */
