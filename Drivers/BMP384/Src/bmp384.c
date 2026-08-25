/**
  ******************************************************************************
  * @file    bmp384.c
  * @brief   Driver for the Bosch BMP384 barometric pressure / temperature
  *          sensor over I2C.
  *
  * Read the block comment at the top of bmp384.h first - it explains what the
  * chip does, why raw readings need compensating, and why we use forced mode.
  * This file is the implementation of that plan.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "bmp384.h"

/* Private define ------------------------------------------------------------*/

/*
 * Register map (identical to the BMP380 / BMP388 family).
 *
 * The sensor is a bank of numbered 8-bit registers. Naming every number we use
 * keeps the magic numbers out of the code below - when you read
 * BMP384_REG_PWR_CTRL you know what is being poked, whereas 0x1B tells you
 * nothing without the datasheet open.
 */
#define BMP384_REG_CHIP_ID          0x00U   /* Who are you? Should read 0x50  */
#define BMP384_REG_ERR              0x02U   /* Sticky error flags             */
#define BMP384_REG_STATUS           0x03U   /* Ready flags                    */
#define BMP384_REG_DATA_0           0x04U   /* Results: 6 bytes, 0x04..0x09   */
#define BMP384_REG_PWR_CTRL         0x1BU   /* Power mode, channel enables    */
#define BMP384_REG_OSR              0x1CU   /* Oversampling                   */
#define BMP384_REG_CONFIG           0x1FU   /* IIR filter                     */
#define BMP384_REG_CALIB_0          0x31U   /* Factory trim: 21 bytes         */
#define BMP384_REG_CMD              0x7EU   /* Command register (soft reset)  */

/*
 * Bit masks.
 *
 * Several registers pack unrelated things into one byte, so we pick out
 * individual bits with a mask and a bitwise AND. For example
 *   if ((reg & BMP384_STATUS_DRDY_TEMP) != 0U)
 * asks "is bit 6 set?" without caring about the other seven bits.
 */

/* ERR_REG bits - these latch until read, so a fault cannot go unnoticed */
#define BMP384_ERR_FATAL            0x01U   /* Chip is not functioning        */
#define BMP384_ERR_CMD              0x02U   /* Last command was rejected      */
#define BMP384_ERR_CONF             0x04U   /* Settings are self-contradictory*/

/* STATUS bits - "is there something for me to collect?" */
#define BMP384_STATUS_CMD_RDY       0x10U   /* Ready to accept a command      */
#define BMP384_STATUS_DRDY_PRESS    0x20U   /* New pressure result waiting    */
#define BMP384_STATUS_DRDY_TEMP     0x40U   /* New temperature result waiting */

/* PWR_CTRL bits - which channels run, and in which power mode */
#define BMP384_PWR_PRESS_EN         0x01U   /* Enable the pressure channel    */
#define BMP384_PWR_TEMP_EN          0x02U   /* Enable the temperature channel */
#define BMP384_PWR_MODE_SLEEP       0x00U   /* Idle; accepts config writes    */
#define BMP384_PWR_MODE_FORCED      0x10U   /* One conversion, then sleep     */
#define BMP384_PWR_MODE_NORMAL      0x30U   /* Free-running (unused here)     */

/* The one magic value the CMD register accepts for a reset */
#define BMP384_CMD_SOFT_RESET       0xB6U

#define BMP384_CALIB_LEN            21U     /* Trim block size, in bytes      */
#define BMP384_DATA_LEN             6U      /* 3 bytes pressure + 3 temp      */

/*
 * How long to wait for a single I2C transfer before giving up. Without a
 * timeout, a shorted or disconnected bus would hang the whole program inside
 * the HAL forever. 100 ms is enormously longer than the ~1 ms these transfers
 * actually take, so it only ever trips on a genuine fault.
 */
#define BMP384_I2C_TIMEOUT_MS       100U

/* Time the sensor needs after a soft reset before it will listen again. */
#define BMP384_RESET_DELAY_MS       5U

/* Slack added to the calculated conversion time, to absorb clock tolerance. */
#define BMP384_CONV_MARGIN_MS       5U

/* Extra time past conv_time_ms before a non-blocking measurement is
   abandoned. Backstop for an unresponsive sensor, not a timing allowance -
   without it a sensor that stops answering would wedge the state machine and
   no further readings would ever be attempted. */
#define BMP384_GRACE_MS             50U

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
  * @brief  Read @p len consecutive registers starting at @p reg.
  *
  * An I2C register read is really two transactions back to back: first we tell
  * the sensor which register we are interested in, then we read bytes from it.
  * HAL_I2C_Mem_Read() packages that pattern up for us - "Mem" because ST
  * models the register bank as a little memory.
  *
  * Two details worth knowing:
  *  - The address is shifted left by one. I2C sends a 7-bit address followed
  *    by a read/write bit, and ST's API wants that whole 8-bit byte, whereas
  *    datasheets quote the 7-bit value. Forgetting this shift is the single
  *    most common reason a new I2C device "does not respond".
  *  - The register number is 8 bits wide here, hence I2C_MEMADD_SIZE_8BIT.
  *    Some other chips use 16-bit register numbers; this one does not.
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
  * @note   Same address-shift and register-width rules as BMP384_ReadRegs().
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
  * @brief  Read this chip's factory trimming parameters and pre-scale them.
  *
  * Done once, at start-up. Two things happen here.
  *
  * First we unpack 21 raw bytes into 14 numbers. This is fiddly and there is
  * no shortcut: each parameter has its own width (8 or 16 bits) and its own
  * signedness, both dictated by the datasheet, and you cannot infer either
  * from the bytes themselves. Sixteen-bit values are little endian - the low
  * byte comes first - so we rebuild them as (high << 8) | low.
  *
  * Signedness matters because it decides what the top bit means. In an int8_t
  * the byte 0xF0 is -16; in a uint8_t it is 240. Casting to the wrong one
  * silently corrupts the calibration, and the symptom is a reading that looks
  * almost plausible but is wrong - much harder to spot than an obvious break.
  *
  * Second we divide each value by its scaling factor. The chip stores these as
  * integers with an implied binary scale (par_t2, say, is really its stored
  * value divided by 2^30) to save ROM space. Applying the scale here, once,
  * means the per-reading compensation is plain arithmetic with no shifts.
  */
static BMP384_Status_t BMP384_ReadCalibration(BMP384_HandleTypeDef *handle)
{
  uint8_t buf[BMP384_CALIB_LEN];
  BMP384_Status_t status;
  BMP384_Calib_t *c = &handle->calib;

  /* Registers auto-increment, so all 21 bytes arrive in one transaction. */
  status = BMP384_ReadRegs(handle, BMP384_REG_CALIB_0, buf, BMP384_CALIB_LEN);
  if (status != BMP384_OK)
  {
    return status;
  }

  /* Raw values, with the widths and signedness the datasheet specifies. */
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

  /*
   * Scaling factors, taken verbatim from the Bosch BMP3 sensor API. The
   * comment on each line is the power of two involved; the odd-looking
   * constants are just those powers written out in full. Do not "tidy" these
   * numbers - they are defined by the silicon, not chosen by us.
   */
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

  /* No sample taken yet, so there is no linearised temperature to cache. */
  c->t_lin = 0.0;

  return BMP384_OK;
}

/**
  * @brief  Convert a raw temperature count into degrees Celsius.
  *
  * The correction is a quadratic in (raw - offset): a first-order term handles
  * the bulk of it and a second-order term trims the curvature. Each chip's own
  * coefficients come from BMP384_ReadCalibration().
  *
  * The result is also stashed in calib->t_lin, because the pressure
  * compensation needs it. That is why this function takes a non-const pointer
  * while its pressure counterpart does not.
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
  * @brief  Convert a raw pressure count into Pascal.
  *
  * Far more involved than the temperature case, because a pressure cell's
  * output drifts with temperature: the same air pressure produces a different
  * raw count at 0 C than at 40 C. The polynomial below therefore corrects in
  * two dimensions at once - up to cubic in temperature and cubic in pressure.
  *
  * Grouping it as three partial sums (an offset, a gain applied to the raw
  * reading, and a non-linearity correction) mirrors how the Bosch reference
  * implementation lays it out, which makes the two easy to compare if you ever
  * need to check this against the datasheet.
  *
  * @note  BMP384_CompensateTemperature() MUST have run on the same sample
  *        first, or calib->t_lin still holds the previous reading's value and
  *        the pressure will be quietly wrong.
  * @note  The maths runs in double precision. The Cortex-M33 FPU on this part
  *        only accelerates single precision, so doubles are emulated in
  *        software and are comparatively slow - a few tens of microseconds,
  *        which is nothing against a 500 ms sampling interval, and worth
  *        paying to match the Bosch reference exactly.
  */
static double BMP384_CompensatePressure(const BMP384_Calib_t *calib,
                                        uint32_t uncomp_press)
{
  /* Powers of temperature and pressure, computed once and reused below. */
  double t_lin = calib->t_lin;
  double t_lin2 = t_lin * t_lin;
  double t_lin3 = t_lin2 * t_lin;
  double press = (double)uncomp_press;
  double press2 = press * press;
  double press3 = press2 * press;
  double partial_out1;
  double partial_out2;
  double partial_data;

  /* Offset term: where the reading sits at this temperature. */
  partial_out1 = calib->par_p5 +
                 calib->par_p6 * t_lin +
                 calib->par_p7 * t_lin2 +
                 calib->par_p8 * t_lin3;

  /* Gain term: how much the raw count is worth at this temperature. */
  partial_out2 = press * (calib->par_p1 +
                          calib->par_p2 * t_lin +
                          calib->par_p3 * t_lin2 +
                          calib->par_p4 * t_lin3);

  /* Non-linearity term: the cell's response is not quite a straight line. */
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

  /*
   * Pressure x8 / temperature x1 is Bosch's "standard resolution" preset: a
   * good noise-versus-time compromise at about 19 ms per conversion - well
   * inside our 500 ms sampling interval. The IIR filter is off because those
   * samples are far apart; see the enum comment in bmp384.h for why.
   */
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

  /*
   * Reject NULL pointers rather than dereferencing them. A NULL dereference on
   * a Cortex-M does not throw a tidy exception - it usually ends in a
   * HardFault, which tells you almost nothing about where the mistake was.
   */
  if ((handle == NULL) || (hi2c == NULL))
  {
    return BMP384_ERR_PARAM;
  }

  handle->hi2c = hi2c;
  handle->addr = addr;
  handle->chip_id = 0U;
  handle->conv_time_ms = 0U;
  handle->state = BMP384_STATE_IDLE;
  handle->ready_at = 0U;
  handle->expire_at = 0U;
  handle->last_status = BMP384_OK;

  /* Step 1: confirm something is there, and that it is the right something. */
  status = BMP384_ReadRegs(handle, BMP384_REG_CHIP_ID, &handle->chip_id, 1U);
  if (status != BMP384_OK)
  {
    return status;   /* Nothing acknowledged: wiring, address or pull-ups.   */
  }

  if (handle->chip_id != BMP384_CHIP_ID)
  {
    return BMP384_ERR_CHIP_ID;   /* Someone answered, but it is not a BMP384. */
  }

  /*
   * Step 2: reset. This matters more than it looks. After a firmware reset the
   * MCU restarts but the sensor does not - it keeps whatever mode and settings
   * it had before. Resetting explicitly means we always start from a known
   * state instead of inheriting the previous run's.
   */
  status = BMP384_SoftReset(handle);
  if (status != BMP384_OK)
  {
    return status;
  }

  /* Step 3: read the factory calibration. Without it, readings are garbage. */
  status = BMP384_ReadCalibration(handle);
  if (status != BMP384_OK)
  {
    return status;
  }

  /* Step 4: apply our settings. */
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

  /* Only issue the command if the sensor says it is ready to take one. */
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

  /*
   * Give the sensor time to restart before talking to it again. HAL_Delay()
   * is a busy-wait - acceptable here because this runs once at start-up, but
   * never sprinkle it through code that has other work to do.
   */
  HAL_Delay(BMP384_RESET_DELAY_MS);

  /*
   * Reading ERR_REG tells us whether the command was accepted, and the act of
   * reading it clears the flag - so the next check starts from a clean slate.
   */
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

  /*
   * The sensor only latches configuration changes while it is asleep. Writing
   * OSR or CONFIG mid-conversion is silently ignored, so we put it to sleep
   * first. (Between forced measurements it is already asleep, but doing this
   * unconditionally means the function is safe to call at any time.)
   */
  status = BMP384_WriteReg(handle, BMP384_REG_PWR_CTRL, BMP384_PWR_MODE_SLEEP);
  if (status != BMP384_OK)
  {
    return status;
  }

  /*
   * OSR packs both oversampling settings into one byte: pressure in bits 2:0
   * and temperature in bits 5:3. Shifting the temperature value left by three
   * moves it into its field, and OR-ing combines the two without either
   * disturbing the other.
   */
  reg = (uint8_t)((uint8_t)config->osr_pressure |
                  (uint8_t)((uint8_t)config->osr_temperature << 3));
  status = BMP384_WriteReg(handle, BMP384_REG_OSR, reg);
  if (status != BMP384_OK)
  {
    return status;
  }

  /* CONFIG holds the filter coefficient in bits 3:1, hence the shift by one. */
  reg = (uint8_t)((uint8_t)config->filter << 1);
  status = BMP384_WriteReg(handle, BMP384_REG_CONFIG, reg);
  if (status != BMP384_OK)
  {
    return status;
  }

  /* Ask the sensor whether it was happy with what we just wrote. */
  status = BMP384_ReadRegs(handle, BMP384_REG_ERR, &reg, 1U);
  if (status != BMP384_OK)
  {
    return status;
  }

  if ((reg & (BMP384_ERR_CONF | BMP384_ERR_FATAL)) != 0U)
  {
    return BMP384_ERR_CONFIG;
  }

  /* Only record the settings once the sensor has actually accepted them. */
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

  /*
   * Datasheet measurement time with both channels enabled:
   *
   *   234 us                             fixed start-up overhead
   * + 392 us + 2^osr_p * 2020 us         pressure channel
   * + 163 us + 2^osr_t * 2020 us         temperature channel
   *
   * "1 << osr" is how you compute 2^osr: shifting left by n multiplies by
   * 2^n, and it is cheaper than calling pow(). Because the enum values are
   * 0..5 for x1..x32, the enum doubles as the shift count.
   *
   * The literal is cast to uint32_t rather than written as 1UL: on this
   * target unsigned long is 32 bits, but on a 64-bit host - where the unit
   * tests build - it is 64, and the result would then be narrowed on
   * assignment. Being explicit about the width keeps both builds identical.
   */
  us = 234U + 392U + 163U;
  us += ((uint32_t)1U << (uint32_t)handle->config.osr_pressure) * 2020U;
  us += ((uint32_t)1U << (uint32_t)handle->config.osr_temperature) * 2020U;

  /* Convert to milliseconds, rounding UP so we never wait too little. The
     "+ 999" is the standard trick for integer round-up division. */
  return ((us + 999U) / 1000U) + BMP384_CONV_MARGIN_MS;
}

BMP384_Status_t BMP384_TriggerMeasurement(BMP384_HandleTypeDef *handle)
{
  if (handle == NULL)
  {
    return BMP384_ERR_PARAM;
  }

  /*
   * One register write kicks everything off: enable both channels and select
   * forced mode. The sensor runs a single conversion and puts itself back to
   * sleep, so this must be repeated for every reading you want.
   */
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
    *ready = false;   /* On error, report "not ready" as well as returning it */
    return status;
  }

  /*
   * Require BOTH flags. The two channels finish at different times, and the
   * pressure maths needs the matching temperature - accepting a half-finished
   * conversion would pair fresh pressure with stale temperature.
   */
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

  /* One transaction collects both results: 0x04..0x09 in a single burst. */
  status = BMP384_ReadRegs(handle, BMP384_REG_DATA_0, buf, BMP384_DATA_LEN);
  if (status != BMP384_OK)
  {
    return status;
  }

  /*
   * Each channel is a 24-bit unsigned count spread over three bytes, lowest
   * byte first. There is no 24-bit type in C, so we assemble them into a
   * uint32_t by shifting each byte into place and OR-ing them together.
   */
  uncomp_press = ((uint32_t)buf[2] << 16) |
                 ((uint32_t)buf[1] << 8) |
                 (uint32_t)buf[0];
  uncomp_temp  = ((uint32_t)buf[5] << 16) |
                 ((uint32_t)buf[4] << 8) |
                 (uint32_t)buf[3];

  /* Order is not optional: pressure compensation consumes calib->t_lin, which
     the temperature call is what sets. Swap these two lines and the pressure
     silently comes out wrong. */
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

  /*
   * HAL_GetTick() is a free-running millisecond counter started by HAL_Init().
   * We work out the time by which the answer must have arrived, then poll
   * until it does or that moment passes.
   *
   * Note how the loop condition is written: (int32_t)(now - deadline) < 0,
   * not now < deadline. The counter is 32-bit and wraps back to zero after
   * about 49 days. A plain "<" comparison breaks across that wrap and would
   * either exit instantly or hang; subtracting first and interpreting the
   * difference as signed stays correct through it. This is worth copying
   * whenever you compare tick values.
   */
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
    /* The sensor accepted the command but never finished - it may have been
       reset or unplugged between the trigger and now. */
    return BMP384_ERR_TIMEOUT;
  }

  return BMP384_ReadData(handle, data);
}

BMP384_Status_t BMP384_Start(BMP384_HandleTypeDef *handle)
{
  BMP384_Status_t status;

  if (handle == NULL)
  {
    return BMP384_ERR_PARAM;
  }

  status = BMP384_TriggerMeasurement(handle);
  if (status != BMP384_OK)
  {
    handle->last_status = status;
    handle->state = BMP384_STATE_IDLE;
    return status;
  }

  handle->ready_at  = HAL_GetTick() + handle->conv_time_ms;
  handle->expire_at = handle->ready_at + BMP384_GRACE_MS;
  handle->state     = BMP384_STATE_CONVERTING;
  handle->last_status = BMP384_OK;

  return BMP384_OK;
}

BMP384_Result_t BMP384_Process(BMP384_HandleTypeDef *handle,
                               BMP384_Data_t *data)
{
  bool ready = false;

  if ((handle == NULL) || (data == NULL))
  {
    return BMP384_SAMPLE_FAILED;
  }

  if (handle->state != BMP384_STATE_CONVERTING)
  {
    return BMP384_IDLE;
  }

  /* Wraparound-safe deadline comparison - see BMP384_Measure(). */
  if ((int32_t)(HAL_GetTick() - handle->ready_at) < 0)
  {
    return BMP384_BUSY;
  }

  handle->last_status = BMP384_IsDataReady(handle, &ready);
  if (handle->last_status != BMP384_OK)
  {
    handle->state = BMP384_STATE_IDLE;
    return BMP384_SAMPLE_FAILED;
  }

  if (!ready)
  {
    /* Late. Allow the grace period, then give up rather than staying in this
       state forever and never sampling again. */
    if ((int32_t)(HAL_GetTick() - handle->expire_at) >= 0)
    {
      handle->last_status = BMP384_ERR_TIMEOUT;
      handle->state = BMP384_STATE_IDLE;
      return BMP384_SAMPLE_FAILED;
    }

    return BMP384_BUSY;
  }

  handle->last_status = BMP384_ReadData(handle, data);
  handle->state = BMP384_STATE_IDLE;

  return (handle->last_status == BMP384_OK) ? BMP384_SAMPLE_READY
                                            : BMP384_SAMPLE_FAILED;
}
