/**
  ******************************************************************************
  * @file    bmp384.c
  * @brief   Driver for the Bosch BMP384 barometric pressure / temperature
  *          sensor over I2C.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "bmp384.h"

/* Private define ------------------------------------------------------------*/

/* Register map (identical to the BMP380/BMP388 family) */
#define BMP384_REG_CHIP_ID          0x00U
#define BMP384_REG_ERR              0x02U
#define BMP384_REG_STATUS           0x03U
#define BMP384_REG_DATA_0           0x04U   /* PRESS_XLSB, 6 bytes follow     */
#define BMP384_REG_PWR_CTRL         0x1BU
#define BMP384_REG_OSR              0x1CU
#define BMP384_REG_CONFIG           0x1FU
#define BMP384_REG_CALIB_0          0x31U   /* NVM_PAR_T1_LSB, 21 bytes       */
#define BMP384_REG_CMD              0x7EU

/* ERR_REG bits */
#define BMP384_ERR_FATAL            0x01U
#define BMP384_ERR_CMD              0x02U
#define BMP384_ERR_CONF             0x04U

/* STATUS bits */
#define BMP384_STATUS_CMD_RDY       0x10U
#define BMP384_STATUS_DRDY_PRESS    0x20U
#define BMP384_STATUS_DRDY_TEMP     0x40U

/* PWR_CTRL bits */
#define BMP384_PWR_PRESS_EN         0x01U
#define BMP384_PWR_TEMP_EN          0x02U
#define BMP384_PWR_MODE_SLEEP       0x00U
#define BMP384_PWR_MODE_FORCED      0x10U
#define BMP384_PWR_MODE_NORMAL      0x30U

/* CMD register values */
#define BMP384_CMD_SOFT_RESET       0xB6U

#define BMP384_CALIB_LEN            21U
#define BMP384_DATA_LEN             6U

/* Timeout for a single HAL I2C transfer, in milliseconds. */
#define BMP384_I2C_TIMEOUT_MS       100U

/* Time the sensor needs after a soft reset before it accepts commands. */
#define BMP384_RESET_DELAY_MS       5U

/* Margin added on top of the computed conversion time. */
#define BMP384_CONV_MARGIN_MS       5U

/* Private function prototypes -----------------------------------------------*/
static BMP384_Status_t BMP384_ReadRegs(BMP384_HandleTypeDef *handle,
                                       uint8_t reg,
                                       uint8_t *buf,
                                       uint16_t len);
static BMP384_Status_t BMP384_WriteReg(BMP384_HandleTypeDef *handle,
                                       uint8_t reg,
                                       uint8_t value);
static BMP384_Status_t BMP384_ReadCalibration(BMP384_HandleTypeDef *handle);
static double BMP384_CompensateTemperature(BMP384_Calib_t *calib,
                                           uint32_t uncomp_temp);
static double BMP384_CompensatePressure(const BMP384_Calib_t *calib,
                                        uint32_t uncomp_press);

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Read a block of registers starting at @p reg.
  */
static BMP384_Status_t BMP384_ReadRegs(BMP384_HandleTypeDef *handle,
                                       uint8_t reg,
                                       uint8_t *buf,
                                       uint16_t len)
{
  if (HAL_I2C_Mem_Read(handle->hi2c,
                       (uint16_t)(handle->addr << 1),
                       reg,
                       I2C_MEMADD_SIZE_8BIT,
                       buf,
                       len,
                       BMP384_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return BMP384_ERR_I2C;
  }

  return BMP384_OK;
}

/**
  * @brief  Write a single register.
  */
static BMP384_Status_t BMP384_WriteReg(BMP384_HandleTypeDef *handle,
                                       uint8_t reg,
                                       uint8_t value)
{
  if (HAL_I2C_Mem_Write(handle->hi2c,
                        (uint16_t)(handle->addr << 1),
                        reg,
                        I2C_MEMADD_SIZE_8BIT,
                        &value,
                        1U,
                        BMP384_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return BMP384_ERR_I2C;
  }

  return BMP384_OK;
}

/**
  * @brief  Read the NVM trimming parameters and pre-scale them to the floating
  *         point values used by the compensation formulas.
  */
static BMP384_Status_t BMP384_ReadCalibration(BMP384_HandleTypeDef *handle)
{
  uint8_t buf[BMP384_CALIB_LEN];
  BMP384_Status_t status;
  BMP384_Calib_t *c = &handle->calib;

  status = BMP384_ReadRegs(handle, BMP384_REG_CALIB_0, buf, BMP384_CALIB_LEN);
  if (status != BMP384_OK)
  {
    return status;
  }

  /* Raw NVM words, with the signedness given in the datasheet. */
  uint16_t nvm_t1  = (uint16_t)(((uint16_t)buf[1] << 8) | buf[0]);
  uint16_t nvm_t2  = (uint16_t)(((uint16_t)buf[3] << 8) | buf[2]);
  int8_t   nvm_t3  = (int8_t)buf[4];
  int16_t  nvm_p1  = (int16_t)(((uint16_t)buf[6] << 8) | buf[5]);
  int16_t  nvm_p2  = (int16_t)(((uint16_t)buf[8] << 8) | buf[7]);
  int8_t   nvm_p3  = (int8_t)buf[9];
  int8_t   nvm_p4  = (int8_t)buf[10];
  uint16_t nvm_p5  = (uint16_t)(((uint16_t)buf[12] << 8) | buf[11]);
  uint16_t nvm_p6  = (uint16_t)(((uint16_t)buf[14] << 8) | buf[13]);
  int8_t   nvm_p7  = (int8_t)buf[15];
  int8_t   nvm_p8  = (int8_t)buf[16];
  int16_t  nvm_p9  = (int16_t)(((uint16_t)buf[18] << 8) | buf[17]);
  int8_t   nvm_p10 = (int8_t)buf[19];
  int8_t   nvm_p11 = (int8_t)buf[20];

  /* Scaling factors from the Bosch BMP3 sensor API. */
  c->par_t1  = (double)nvm_t1 * 256.0;                        /* 2^8          */
  c->par_t2  = (double)nvm_t2 / 1073741824.0;                 /* 2^30         */
  c->par_t3  = (double)nvm_t3 / 281474976710656.0;            /* 2^48         */
  c->par_p1  = ((double)nvm_p1 - 16384.0) / 1048576.0;        /* 2^14, 2^20   */
  c->par_p2  = ((double)nvm_p2 - 16384.0) / 536870912.0;      /* 2^14, 2^29   */
  c->par_p3  = (double)nvm_p3 / 4294967296.0;                 /* 2^32         */
  c->par_p4  = (double)nvm_p4 / 137438953472.0;               /* 2^37         */
  c->par_p5  = (double)nvm_p5 * 8.0;                          /* 2^3          */
  c->par_p6  = (double)nvm_p6 / 64.0;                         /* 2^6          */
  c->par_p7  = (double)nvm_p7 / 256.0;                        /* 2^8          */
  c->par_p8  = (double)nvm_p8 / 32768.0;                      /* 2^15         */
  c->par_p9  = (double)nvm_p9 / 281474976710656.0;            /* 2^48         */
  c->par_p10 = (double)nvm_p10 / 281474976710656.0;           /* 2^48         */
  c->par_p11 = (double)nvm_p11 / 36893488147419103232.0;      /* 2^65         */

  c->t_lin = 0.0;

  return BMP384_OK;
}

/**
  * @brief  Convert a raw temperature reading to degrees Celsius, caching the
  *         linearised value needed by the pressure compensation.
  */
static double BMP384_CompensateTemperature(BMP384_Calib_t *calib,
                                           uint32_t uncomp_temp)
{
  double partial_data1 = (double)uncomp_temp - calib->par_t1;
  double partial_data2 = partial_data1 * calib->par_t2;

  calib->t_lin = partial_data2 +
                 (partial_data1 * partial_data1) * calib->par_t3;

  return calib->t_lin;
}

/**
  * @brief  Convert a raw pressure reading to Pascal.
  * @note   BMP384_CompensateTemperature() must have run on the same sample
  *         first: the result depends on the linearised temperature.
  */
static double BMP384_CompensatePressure(const BMP384_Calib_t *calib,
                                        uint32_t uncomp_press)
{
  double t_lin = calib->t_lin;
  double t_lin2 = t_lin * t_lin;
  double t_lin3 = t_lin2 * t_lin;
  double press = (double)uncomp_press;
  double press2 = press * press;
  double press3 = press2 * press;
  double partial_out1;
  double partial_out2;
  double partial_data;

  partial_out1 = calib->par_p5 +
                 calib->par_p6 * t_lin +
                 calib->par_p7 * t_lin2 +
                 calib->par_p8 * t_lin3;

  partial_out2 = press * (calib->par_p1 +
                          calib->par_p2 * t_lin +
                          calib->par_p3 * t_lin2 +
                          calib->par_p4 * t_lin3);

  partial_data = press2 * (calib->par_p9 + calib->par_p10 * t_lin) +
                 press3 * calib->par_p11;

  return partial_out1 + partial_out2 + partial_data;
}

/* Exported functions --------------------------------------------------------*/

void BMP384_GetDefaultConfig(BMP384_Config_t *config)
{
  if (config == NULL)
  {
    return;
  }

  /* Pressure x8 / temperature x1 is the Bosch "standard resolution" preset;
     the IIR filter is bypassed because forced-mode samples are too far apart
     for the filter history to be meaningful. */
  config->osr_pressure    = BMP384_OSR_X8;
  config->osr_temperature = BMP384_OSR_X1;
  config->filter          = BMP384_FILTER_OFF;
}

BMP384_Status_t BMP384_Init(BMP384_HandleTypeDef *handle,
                            I2C_HandleTypeDef *hi2c,
                            uint8_t addr)
{
  BMP384_Status_t status;
  BMP384_Config_t config;

  if ((handle == NULL) || (hi2c == NULL))
  {
    return BMP384_ERR_PARAM;
  }

  handle->hi2c = hi2c;
  handle->addr = addr;
  handle->chip_id = 0U;
  handle->conv_time_ms = 0U;

  status = BMP384_ReadRegs(handle, BMP384_REG_CHIP_ID, &handle->chip_id, 1U);
  if (status != BMP384_OK)
  {
    return status;
  }

  if (handle->chip_id != BMP384_CHIP_ID)
  {
    return BMP384_ERR_CHIP_ID;
  }

  status = BMP384_SoftReset(handle);
  if (status != BMP384_OK)
  {
    return status;
  }

  status = BMP384_ReadCalibration(handle);
  if (status != BMP384_OK)
  {
    return status;
  }

  BMP384_GetDefaultConfig(&config);

  return BMP384_SetConfig(handle, &config);
}

BMP384_Status_t BMP384_SoftReset(BMP384_HandleTypeDef *handle)
{
  BMP384_Status_t status;
  uint8_t reg;

  if (handle == NULL)
  {
    return BMP384_ERR_PARAM;
  }

  status = BMP384_ReadRegs(handle, BMP384_REG_STATUS, &reg, 1U);
  if (status != BMP384_OK)
  {
    return status;
  }

  if ((reg & BMP384_STATUS_CMD_RDY) == 0U)
  {
    return BMP384_ERR_TIMEOUT;
  }

  status = BMP384_WriteReg(handle, BMP384_REG_CMD, BMP384_CMD_SOFT_RESET);
  if (status != BMP384_OK)
  {
    return status;
  }

  HAL_Delay(BMP384_RESET_DELAY_MS);

  /* Reading ERR_REG also clears the command-error flag. */
  status = BMP384_ReadRegs(handle, BMP384_REG_ERR, &reg, 1U);
  if (status != BMP384_OK)
  {
    return status;
  }

  if ((reg & BMP384_ERR_CMD) != 0U)
  {
    return BMP384_ERR_CONFIG;
  }

  return BMP384_OK;
}

BMP384_Status_t BMP384_SetConfig(BMP384_HandleTypeDef *handle,
                                 const BMP384_Config_t *config)
{
  BMP384_Status_t status;
  uint8_t reg;

  if ((handle == NULL) || (config == NULL))
  {
    return BMP384_ERR_PARAM;
  }

  /* OSR, CONFIG and PWR_CTRL are only latched while the sensor sleeps, which
     is where it sits between forced measurements. */
  status = BMP384_WriteReg(handle, BMP384_REG_PWR_CTRL, BMP384_PWR_MODE_SLEEP);
  if (status != BMP384_OK)
  {
    return status;
  }

  reg = (uint8_t)((uint8_t)config->osr_pressure |
                  (uint8_t)((uint8_t)config->osr_temperature << 3));
  status = BMP384_WriteReg(handle, BMP384_REG_OSR, reg);
  if (status != BMP384_OK)
  {
    return status;
  }

  reg = (uint8_t)((uint8_t)config->filter << 1);
  status = BMP384_WriteReg(handle, BMP384_REG_CONFIG, reg);
  if (status != BMP384_OK)
  {
    return status;
  }

  status = BMP384_ReadRegs(handle, BMP384_REG_ERR, &reg, 1U);
  if (status != BMP384_OK)
  {
    return status;
  }

  if ((reg & (BMP384_ERR_CONF | BMP384_ERR_FATAL)) != 0U)
  {
    return BMP384_ERR_CONFIG;
  }

  handle->config = *config;
  handle->conv_time_ms = BMP384_GetConversionTimeMs(handle);

  return BMP384_OK;
}

uint32_t BMP384_GetConversionTimeMs(const BMP384_HandleTypeDef *handle)
{
  uint32_t us;

  if (handle == NULL)
  {
    return 0U;
  }

  /* Datasheet measurement time, both channels enabled:
       234 us + (392 us + 2^osr_p * 2020 us) + (163 us + 2^osr_t * 2020 us) */
  us = 234U + 392U + 163U;
  us += (1UL << (uint32_t)handle->config.osr_pressure) * 2020U;
  us += (1UL << (uint32_t)handle->config.osr_temperature) * 2020U;

  return ((us + 999U) / 1000U) + BMP384_CONV_MARGIN_MS;
}

BMP384_Status_t BMP384_TriggerMeasurement(BMP384_HandleTypeDef *handle)
{
  if (handle == NULL)
  {
    return BMP384_ERR_PARAM;
  }

  /* Forced mode runs one conversion of both channels and returns to sleep. */
  return BMP384_WriteReg(handle,
                         BMP384_REG_PWR_CTRL,
                         (uint8_t)(BMP384_PWR_PRESS_EN |
                                   BMP384_PWR_TEMP_EN |
                                   BMP384_PWR_MODE_FORCED));
}

BMP384_Status_t BMP384_IsDataReady(BMP384_HandleTypeDef *handle, bool *ready)
{
  BMP384_Status_t status;
  uint8_t reg;

  if ((handle == NULL) || (ready == NULL))
  {
    return BMP384_ERR_PARAM;
  }

  status = BMP384_ReadRegs(handle, BMP384_REG_STATUS, &reg, 1U);
  if (status != BMP384_OK)
  {
    *ready = false;
    return status;
  }

  *ready = ((reg & (BMP384_STATUS_DRDY_PRESS | BMP384_STATUS_DRDY_TEMP)) ==
            (BMP384_STATUS_DRDY_PRESS | BMP384_STATUS_DRDY_TEMP));

  return BMP384_OK;
}

BMP384_Status_t BMP384_ReadData(BMP384_HandleTypeDef *handle,
                                BMP384_Data_t *data)
{
  uint8_t buf[BMP384_DATA_LEN];
  BMP384_Status_t status;
  uint32_t uncomp_press;
  uint32_t uncomp_temp;

  if ((handle == NULL) || (data == NULL))
  {
    return BMP384_ERR_PARAM;
  }

  status = BMP384_ReadRegs(handle, BMP384_REG_DATA_0, buf, BMP384_DATA_LEN);
  if (status != BMP384_OK)
  {
    return status;
  }

  /* Both channels are 24-bit unsigned, little endian. */
  uncomp_press = ((uint32_t)buf[2] << 16) |
                 ((uint32_t)buf[1] << 8) |
                 (uint32_t)buf[0];
  uncomp_temp  = ((uint32_t)buf[5] << 16) |
                 ((uint32_t)buf[4] << 8) |
                 (uint32_t)buf[3];

  /* Temperature first: pressure compensation depends on its linearised value. */
  data->temperature_c =
      (float)BMP384_CompensateTemperature(&handle->calib, uncomp_temp);
  data->pressure_pa =
      (float)BMP384_CompensatePressure(&handle->calib, uncomp_press);

  return BMP384_OK;
}

BMP384_Status_t BMP384_Measure(BMP384_HandleTypeDef *handle,
                               BMP384_Data_t *data)
{
  BMP384_Status_t status;
  uint32_t deadline;
  bool ready = false;

  if ((handle == NULL) || (data == NULL))
  {
    return BMP384_ERR_PARAM;
  }

  status = BMP384_TriggerMeasurement(handle);
  if (status != BMP384_OK)
  {
    return status;
  }

  deadline = HAL_GetTick() + handle->conv_time_ms;

  do
  {
    status = BMP384_IsDataReady(handle, &ready);
    if (status != BMP384_OK)
    {
      return status;
    }
  } while ((!ready) && ((int32_t)(HAL_GetTick() - deadline) < 0));

  if (!ready)
  {
    return BMP384_ERR_TIMEOUT;
  }

  return BMP384_ReadData(handle, data);
}
