/**
  ******************************************************************************
  * @file    test_bmp384.c
  * @brief   Unit tests for the BMP384 driver.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  ******************************************************************************
  *
  * The BMP384's compensation maths is the most error-prone code in this
  * repository: fourteen trim values of three different widths and two
  * different signednesses, fourteen scaling constants, and a two-variable
  * polynomial. None of it fails loudly when it is wrong - a mistake produces a
  * number that still looks like a pressure. That is exactly the kind of code
  * that earns its unit tests.
  *
  * ABOUT THE EXPECTED VALUES
  * -------------------------
  * The temperature and pressure constants below were produced by a separate
  * implementation of the published Bosch algorithm written in Python, not by
  * running this driver and recording what it said. That matters: a golden
  * value harvested from the code under test only proves the code still does
  * what it did yesterday, whereas these also cross-check the transcription of
  * the formula and its scaling constants.
  *
  * The trim values are synthetic but were tuned so the result lands on a
  * realistic ~100 kPa at ~25 C, and they deliberately include negative 8- and
  * 16-bit entries so the signed-versus-unsigned parsing is genuinely exercised.
  ******************************************************************************
  */

#include "test_framework.h"
#include "fake_i2c.h"
#include "bmp384.h"

/* Register numbers, restated independently of the driver's private copies. */
#define REG_CHIP_ID     0x00U
#define REG_ERR         0x02U
#define REG_STATUS      0x03U
#define REG_DATA_0      0x04U
#define REG_PWR_CTRL    0x1BU
#define REG_OSR         0x1CU
#define REG_CONFIG      0x1FU
#define REG_CALIB_0     0x31U
#define REG_CMD         0x7EU

#define STATUS_CMD_RDY  0x10U
#define STATUS_DRDY_ALL 0x60U   /* pressure + temperature ready */

#define BMP384_ADDR     0x77U   /* SparkFun board: ADR jumper high */

/* Raw counts fed to the driver, and what the reference implementation says
   they compensate to. See the file header for where these came from. */
#define RAW_TEMP        8475024L
#define RAW_PRESS       6800000L
#define EXPECTED_TEMP_C 24.841258f
#define EXPECTED_PA     99981.9097f

/**
  * The 21-byte trim block as the sensor lays it out at 0x31.
  *
  * Note the entries above 0x7F: 0xCE, 0xE7, 0xF6, 0xF2 and 0xDD are negative
  * signed bytes, and 0xFC 0xD6 is a negative signed 16-bit value. If the
  * driver parses any of them as unsigned, the compensated results below move
  * far enough to fail these tests.
  */
static const uint8_t k_calib[21] = {
  0x70, 0x6B,   /* T1  = 27504 (unsigned) */
  0xBA, 0x49,   /* T2  = 18874 (unsigned) */
  0xCE,         /* T3  = -50   (signed)   */
  0xA8, 0x75,   /* P1  = 30120 (signed)   */
  0xFC, 0xD6,   /* P2  = -10500 (signed)  */
  0xE7,         /* P3  = -25   (signed)   */
  0x08,         /* P4  = 8     (signed)   */
  0xD0, 0x07,   /* P5  = 2000  (unsigned) */
  0xB8, 0x0B,   /* P6  = 3000  (unsigned) */
  0xF6,         /* P7  = -10   (signed)   */
  0xF2,         /* P8  = -14   (signed)   */
  0x98, 0x3A,   /* P9  = 15000 (signed)   */
  0x14,         /* P10 = 20    (signed)   */
  0xDD          /* P11 = -35   (signed)   */
};

/* ------------------------------------------------------------------------- */
/* Fake BMP384 behaviour                                                     */
/* ------------------------------------------------------------------------- */

/**
  * @brief  Raise the data-ready flags when the driver commands forced mode.
  */
static void bmp384_forced_hook(FakeI2CDevice *dev,
                               uint8_t reg,
                               const uint8_t *data,
                               uint16_t len)
{
  if ((reg != REG_PWR_CTRL) || (len < 1U))
  {
    return;
  }

  /* Mode is bits 5:4; 0b01 is forced. */
  if ((data[0] & 0x30U) == 0x10U)
  {
    dev->regs[REG_STATUS] |= STATUS_DRDY_ALL;
  }
}

/** @brief Write a 24-bit little-endian value, the BMP384's result format. */
static void set_raw24(FakeI2CDevice *dev, uint8_t reg, uint32_t value)
{
  dev->regs[reg]      = (uint8_t)(value & 0xFFU);
  dev->regs[reg + 1U] = (uint8_t)((value >> 8) & 0xFFU);
  dev->regs[reg + 2U] = (uint8_t)((value >> 16) & 0xFFU);
}

/** @brief Assemble a fake BMP384 ready for BMP384_Init() to bring up. */
static FakeI2CDevice *make_bmp384(uint32_t raw_press, uint32_t raw_temp)
{
  FakeI2CDevice *dev = fake_i2c_add_device(BMP384_ADDR, FAKE_I2C_STRIDE_8BIT);

  dev->regs[REG_CHIP_ID] = 0x50U;
  dev->regs[REG_ERR] = 0x00U;
  dev->regs[REG_STATUS] = STATUS_CMD_RDY;   /* Ready to accept the reset */

  for (uint8_t i = 0U; i < 21U; i++)
  {
    dev->regs[(uint8_t)(REG_CALIB_0 + i)] = k_calib[i];
  }

  set_raw24(dev, REG_DATA_0, raw_press);
  set_raw24(dev, REG_DATA_0 + 3U, raw_temp);

  dev->on_write = bmp384_forced_hook;

  return dev;
}

/** @brief Bring up a driver against a freshly built fake. */
static BMP384_Status_t setup(BMP384_HandleTypeDef *bmp, I2C_HandleTypeDef *hi2c)
{
  fake_i2c_reset();
  make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  return BMP384_Init(bmp, hi2c, BMP384_ADDR);
}

/* ------------------------------------------------------------------------- */
/* Initialisation                                                            */
/* ------------------------------------------------------------------------- */

TEST(init_succeeds_and_reads_chip_id)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));
  ASSERT_EQ_HEX(0x50U, bmp.chip_id);
}

TEST(init_rejects_wrong_chip_id)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  dev->regs[REG_CHIP_ID] = 0x60U;   /* A BMP390 would answer like this */

  ASSERT_EQ_INT(BMP384_ERR_CHIP_ID, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  /* The offending value must still be recorded, so a failure can be diagnosed
     from a debugger instead of guessed at. */
  ASSERT_EQ_HEX(0x60U, bmp.chip_id);
}

TEST(init_fails_at_wrong_address)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;

  fake_i2c_reset();
  make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);

  /* 0x76 instead of 0x77 - the exact mistake an unmodified ADR jumper causes. */
  ASSERT_EQ_INT(BMP384_ERR_I2C,
                BMP384_Init(&bmp, &hi2c, BMP384_I2C_ADDR_PRIMARY));
}

TEST(init_rejects_null_arguments)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;

  fake_i2c_reset();

  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_Init(NULL, &hi2c, BMP384_ADDR));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_Init(&bmp, NULL, BMP384_ADDR));
}

TEST(init_leaves_sensor_asleep)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  /* Mode bits 5:4 back to 00 - the chip should be idle after configuration,
     not free-running. */
  ASSERT_EQ_INT(0U, dev->regs[REG_PWR_CTRL] & 0x30U);
}

/* ------------------------------------------------------------------------- */
/* Compensation - the heart of it                                            */
/* ------------------------------------------------------------------------- */

TEST(compensates_temperature_to_reference_value)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));
  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &data));

  /* 1 milli-degree of slack, which is far tighter than the sensor's real
     accuracy but loose enough for float rounding. */
  ASSERT_NEAR(EXPECTED_TEMP_C, data.temperature_c, 0.001f);
}

TEST(compensates_pressure_to_reference_value)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));
  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &data));

  /*
   * 0.1 Pa of slack. The driver computes in double precision but stores a
   * float, and a float carries about 7 significant digits - at ~100000 Pa
   * that is a resolution of roughly 0.008 Pa, so 0.1 is comfortable while
   * still being tight enough to catch a real mistake.
   */
  ASSERT_NEAR(EXPECTED_PA, data.pressure_pa, 0.1f);
}

TEST(pressure_uses_temperature_from_the_same_sample)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t warm;
  BMP384_Data_t cold;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &warm));

  /* Same pressure count, much colder die. */
  set_raw24(dev, REG_DATA_0 + 3U, 8300000U);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &cold));

  /*
   * The compensated pressure MUST move, because the polynomial corrects the
   * pressure cell's temperature drift. If the driver ever computed pressure
   * before temperature - or cached a stale linearised temperature - these two
   * would come out identical.
   */
  ASSERT_TRUE(cold.temperature_c < warm.temperature_c);
  ASSERT_TRUE(cold.pressure_pa != warm.pressure_pa);
}

TEST(first_reading_is_already_correct)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data;

  /*
   * Guards the ordering inside a single read. The linearised temperature
   * starts at zero after init, so if pressure were compensated before
   * temperature, the very first reading would use t_lin = 0 and be wrong -
   * while every later reading would look almost right using the previous
   * sample's temperature. A bug that only affects the first sample is
   * miserable to find on hardware and trivial to catch here.
   */
  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));
  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &data));

  ASSERT_NEAR(EXPECTED_PA, data.pressure_pa, 0.1f);
}

TEST(raw_counts_are_read_little_endian)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t data;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  /*
   * The temperature bytes on the wire are 0x90, 0x51, 0x81. Little endian -
   * the BMP384's actual order - that is 0x815190 = 8475024, giving ~24.84 C.
   * Big endian, the TMP117's order, it would be 0x905181 = 9457537 and the
   * temperature would come out near 42 C. Sharing a bus with a big-endian
   * part makes this a live copy-paste hazard.
   */
  ASSERT_EQ_INT(0x90U, dev->regs[REG_DATA_0 + 3U]);
  ASSERT_EQ_INT(0x81U, dev->regs[REG_DATA_0 + 5U]);

  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &data));
  ASSERT_NEAR(EXPECTED_TEMP_C, data.temperature_c, 0.001f);
}

TEST(pressure_rises_with_raw_count)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t low;
  BMP384_Data_t high;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)(RAW_PRESS - 100000), (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));
  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &low));

  set_raw24(dev, REG_DATA_0, (uint32_t)(RAW_PRESS + 100000));
  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &high));

  /*
   * A sign error anywhere in the gain term would invert this while still
   * producing plausible-looking pressures. Cheap test, catches a whole class
   * of mistake.
   */
  ASSERT_TRUE(high.pressure_pa > low.pressure_pa);
}

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */

TEST(default_config_is_pressure_x8_temperature_x1)
{
  BMP384_Config_t config;

  BMP384_GetDefaultConfig(&config);

  ASSERT_EQ_INT(BMP384_OSR_X8, config.osr_pressure);
  ASSERT_EQ_INT(BMP384_OSR_X1, config.osr_temperature);
  ASSERT_EQ_INT(BMP384_FILTER_OFF, config.filter);
}

TEST(osr_register_packs_both_fields)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Config_t config;
  FakeI2CDevice *dev;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  config.osr_pressure = BMP384_OSR_X16;     /* 0b100 -> bits 2:0 */
  config.osr_temperature = BMP384_OSR_X2;   /* 0b001 -> bits 5:3 */
  config.filter = BMP384_FILTER_C3;         /* 0b010 -> bits 3:1 */
  ASSERT_EQ_INT(BMP384_OK, BMP384_SetConfig(&bmp, &config));

  /* 0b001_100 = 0x0C */
  ASSERT_EQ_HEX(0x0CU, dev->regs[REG_OSR]);
  /* 0b010 << 1 = 0x04 */
  ASSERT_EQ_HEX(0x04U, dev->regs[REG_CONFIG]);
}

TEST(conversion_time_grows_with_oversampling)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Config_t config;
  uint32_t fast;
  uint32_t slow;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));

  /* Defaults: 234 + 392 + 163 + 8*2020 + 1*2020 = 18969 us -> 19 ms + 5 ms. */
  ASSERT_EQ_INT(24U, BMP384_GetConversionTimeMs(&bmp));
  fast = BMP384_GetConversionTimeMs(&bmp);

  config.osr_pressure = BMP384_OSR_X32;
  config.osr_temperature = BMP384_OSR_X32;
  config.filter = BMP384_FILTER_OFF;
  ASSERT_EQ_INT(BMP384_OK, BMP384_SetConfig(&bmp, &config));

  slow = BMP384_GetConversionTimeMs(&bmp);
  ASSERT_TRUE(slow > fast);

  ASSERT_EQ_INT(0U, BMP384_GetConversionTimeMs(NULL));
}

/* ------------------------------------------------------------------------- */
/* Measurement sequencing and errors                                         */
/* ------------------------------------------------------------------------- */

TEST(measure_commands_forced_mode)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t data;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));
  ASSERT_EQ_INT(BMP384_OK, BMP384_Measure(&bmp, &data));

  /* Forced mode with both channels enabled: 0x10 | 0x02 | 0x01. */
  ASSERT_EQ_HEX(0x13U, dev->regs[REG_PWR_CTRL]);
}

TEST(measure_times_out_when_never_ready)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t data;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  dev->on_write = NULL;   /* Accepts the command, never finishes */

  ASSERT_EQ_INT(BMP384_ERR_TIMEOUT, BMP384_Measure(&bmp, &data));
}

TEST(measure_terminates_across_tick_rollover)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t data;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));
  dev->on_write = NULL;

  /* Straddle the 32-bit millisecond wrap; see the TMP117 equivalent. */
  fake_hal_set_tick(0xFFFFFFF0U);

  ASSERT_EQ_INT(BMP384_ERR_TIMEOUT, BMP384_Measure(&bmp, &data));
}

TEST(bus_failure_propagates)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));

  fake_i2c_fail_next(1);
  ASSERT_EQ_INT(BMP384_ERR_I2C, BMP384_Measure(&bmp, &data));
}

TEST(init_reports_config_error_from_sensor)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);

  /* The sensor latches "your settings are contradictory" in ERR_REG bit 2.
     The driver must notice rather than carry on regardless. */
  dev->regs[REG_ERR] = 0x04U;

  ASSERT_EQ_INT(BMP384_ERR_CONFIG, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));
}

TEST(functions_reject_null_arguments)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data;
  bool ready;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));

  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_Measure(NULL, &data));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_Measure(&bmp, NULL));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_ReadData(&bmp, NULL));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_IsDataReady(&bmp, NULL));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_IsDataReady(NULL, &ready));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_TriggerMeasurement(NULL));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_SoftReset(NULL));
  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_SetConfig(&bmp, NULL));

  /* Must tolerate NULL without dereferencing it. */
  BMP384_GetDefaultConfig(NULL);
}


/* ------------------------------------------------------------------------- */
/* Non-blocking Start()/Process()                                            */
/* ------------------------------------------------------------------------- */

TEST(process_is_idle_before_start)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data = {0};

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));
  ASSERT_EQ_INT(BMP384_IDLE, BMP384_Process(&bmp, &data));
  ASSERT_NEAR(0.0f, data.pressure_pa, 0.0001f);
}

TEST(process_reports_busy_until_conversion_time_elapses)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data = {0};

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));

  fake_hal_set_tick_per_transfer(0U);   /* Freeze simulated time */

  ASSERT_EQ_INT(BMP384_OK, BMP384_Start(&bmp));
  ASSERT_EQ_INT(BMP384_BUSY, BMP384_Process(&bmp, &data));
  ASSERT_NEAR(0.0f, data.pressure_pa, 0.0001f);
}

TEST(process_yields_the_same_values_as_blocking_measure)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data = {0};
  int guard;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));
  ASSERT_EQ_INT(BMP384_OK, BMP384_Start(&bmp));

  /* Time advanced explicitly - Process() generates no bus traffic while
     converting, so the fake clock would otherwise never move. */
  for (guard = 0; guard < 1000; guard++)
  {
    BMP384_Result_t r = BMP384_Process(&bmp, &data);
    if (r != BMP384_BUSY)
    {
      ASSERT_EQ_INT(BMP384_SAMPLE_READY, r);
      break;
    }
    fake_hal_set_tick(fake_hal_get_tick() + 1U);
  }

  ASSERT_TRUE(guard < 1000);

  /* Same reference values the blocking path is checked against - the two
     routes through the driver must not disagree. */
  ASSERT_NEAR(EXPECTED_TEMP_C, data.temperature_c, 0.001f);
  ASSERT_NEAR(EXPECTED_PA, data.pressure_pa, 0.1f);

  ASSERT_EQ_INT(BMP384_IDLE, BMP384_Process(&bmp, &data));
}

TEST(process_does_not_poll_the_bus_while_converting)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t data = {0};
  uint32_t reads_before;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  fake_hal_set_tick_per_transfer(0U);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Start(&bmp));

  reads_before = dev->read_count;

  for (int i = 0; i < 50; i++)
  {
    ASSERT_EQ_INT(BMP384_BUSY, BMP384_Process(&bmp, &data));
  }

  /* No bus traffic at all before the conversion could have finished. */
  ASSERT_EQ_INT(reads_before, dev->read_count);
}

TEST(process_times_out_when_conversion_never_completes)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  FakeI2CDevice *dev;
  BMP384_Data_t data = {0};
  int guard;

  fake_i2c_reset();
  dev = make_bmp384((uint32_t)RAW_PRESS, (uint32_t)RAW_TEMP);
  ASSERT_EQ_INT(BMP384_OK, BMP384_Init(&bmp, &hi2c, BMP384_ADDR));

  /* Cleared BEFORE Start(), so the trigger write does not arm data-ready. */
  dev->on_write = NULL;
  ASSERT_EQ_INT(BMP384_OK, BMP384_Start(&bmp));

  for (guard = 0; guard < 2000; guard++)
  {
    if (BMP384_Process(&bmp, &data) == BMP384_SAMPLE_FAILED)
    {
      break;
    }
    fake_hal_set_tick(fake_hal_get_tick() + 1U);
  }

  ASSERT_TRUE(guard < 2000);
  ASSERT_EQ_INT(BMP384_ERR_TIMEOUT, bmp.last_status);
  ASSERT_EQ_INT(BMP384_IDLE, BMP384_Process(&bmp, &data));
  ASSERT_NEAR(0.0f, data.pressure_pa, 0.0001f);
}

TEST(start_reports_bus_failure)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data = {0};

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));

  fake_i2c_fail_next(1);
  ASSERT_EQ_INT(BMP384_ERR_I2C, BMP384_Start(&bmp));

  /* Must not be left stranded in CONVERTING. */
  ASSERT_EQ_INT(BMP384_IDLE, BMP384_Process(&bmp, &data));
}

TEST(process_rejects_null_arguments)
{
  I2C_HandleTypeDef hi2c = {0};
  BMP384_HandleTypeDef bmp;
  BMP384_Data_t data;

  ASSERT_EQ_INT(BMP384_OK, setup(&bmp, &hi2c));

  ASSERT_EQ_INT(BMP384_ERR_PARAM, BMP384_Start(NULL));
  ASSERT_EQ_INT(BMP384_SAMPLE_FAILED, BMP384_Process(NULL, &data));
  ASSERT_EQ_INT(BMP384_SAMPLE_FAILED, BMP384_Process(&bmp, NULL));
}

/* ------------------------------------------------------------------------- */

int main(void)
{
  TEST_SUITE_BEGIN("BMP384 driver");

  RUN_TEST(init_succeeds_and_reads_chip_id);
  RUN_TEST(init_rejects_wrong_chip_id);
  RUN_TEST(init_fails_at_wrong_address);
  RUN_TEST(init_rejects_null_arguments);
  RUN_TEST(init_leaves_sensor_asleep);

  RUN_TEST(compensates_temperature_to_reference_value);
  RUN_TEST(compensates_pressure_to_reference_value);
  RUN_TEST(pressure_uses_temperature_from_the_same_sample);
  RUN_TEST(first_reading_is_already_correct);
  RUN_TEST(raw_counts_are_read_little_endian);
  RUN_TEST(pressure_rises_with_raw_count);

  RUN_TEST(default_config_is_pressure_x8_temperature_x1);
  RUN_TEST(osr_register_packs_both_fields);
  RUN_TEST(conversion_time_grows_with_oversampling);

  RUN_TEST(measure_commands_forced_mode);
  RUN_TEST(measure_times_out_when_never_ready);
  RUN_TEST(measure_terminates_across_tick_rollover);
  RUN_TEST(bus_failure_propagates);
  RUN_TEST(init_reports_config_error_from_sensor);
  RUN_TEST(functions_reject_null_arguments);

  RUN_TEST(process_is_idle_before_start);
  RUN_TEST(process_reports_busy_until_conversion_time_elapses);
  RUN_TEST(process_yields_the_same_values_as_blocking_measure);
  RUN_TEST(process_does_not_poll_the_bus_while_converting);
  RUN_TEST(process_times_out_when_conversion_never_completes);
  RUN_TEST(start_reports_bus_failure);
  RUN_TEST(process_rejects_null_arguments);

  return TEST_SUITE_END();
}
