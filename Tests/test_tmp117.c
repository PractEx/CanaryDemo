/**
  ******************************************************************************
  * @file    test_tmp117.c
  * @brief   Unit tests for the TMP117 driver.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  ******************************************************************************
  *
  * These run on your PC, not on the STM32. The driver is compiled against the
  * fake HAL in Tests/fakes/, so "the sensor" is a register array we control.
  * That is what makes it possible to test -40 C, a chip that never finishes
  * converting, and a bus that fails halfway through - none of which you can
  * conveniently arrange on a desk.
  *
  * Each test follows the same three beats: arrange the fake sensor, act by
  * calling the driver, assert on what came back.
  ******************************************************************************
  */

#include "test_framework.h"
#include "fake_i2c.h"
#include "tmp117.h"

/* Register numbers, repeated here on purpose. The driver has its own private
   copies; if someone changes one of them by mistake, these tests should fail
   rather than quietly follow along. A test that imports the value it is
   checking cannot detect that the value is wrong. */
#define REG_TEMP_RESULT     0x00U
#define REG_CONFIGURATION   0x01U
#define REG_DEVICE_ID       0x0FU

#define CFG_DATA_READY      0x2000U

/* ------------------------------------------------------------------------- */
/* Fake TMP117 behaviour                                                     */
/* ------------------------------------------------------------------------- */

/**
  * @brief  Make the fake device act like a real one-shot conversion.
  *
  * Watches for a write to the configuration register. If the mode field says
  * one-shot (0b11), it sets the data-ready bit so the next poll succeeds -
  * modelling a conversion that completes immediately, which is what we want
  * for every test except the timeout one.
  */
static void tmp117_oneshot_hook(FakeI2CDevice *dev,
                                uint8_t reg,
                                const uint8_t *data,
                                uint16_t len)
{
  uint16_t written;

  if ((reg != REG_CONFIGURATION) || (len < 2U))
  {
    return;
  }

  written = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);

  /* Mode lives in bits 11:10; 0b11 is one-shot. */
  if (((written >> 10) & 0x3U) == 0x3U)
  {
    fake_i2c_set_reg16(dev, REG_CONFIGURATION,
                       (uint16_t)(written | CFG_DATA_READY));
  }
}

/**
  * @brief  Build a fake TMP117 on the bus, ready for TMP117_Init() to find.
  * @param  raw_temp  What the temperature register should report.
  */
static FakeI2CDevice *make_tmp117(uint8_t addr, int16_t raw_temp)
{
  FakeI2CDevice *dev = fake_i2c_add_device(addr, FAKE_I2C_STRIDE_16BIT);

  fake_i2c_set_reg16(dev, REG_DEVICE_ID, 0x0117U);
  fake_i2c_set_reg16(dev, REG_TEMP_RESULT, (uint16_t)raw_temp);
  dev->on_write = tmp117_oneshot_hook;

  return dev;
}

/* ------------------------------------------------------------------------- */
/* Raw-to-Celsius conversion                                                 */
/*                                                                           */
/* Pure arithmetic, no bus involved, so these are the cheapest and sharpest   */
/* tests in the file. One LSB is exactly 1/128 C.                            */
/* ------------------------------------------------------------------------- */

TEST(raw_to_celsius_zero)
{
  ASSERT_NEAR(0.0f, TMP117_RawToCelsius(0), 0.0f);
}

TEST(raw_to_celsius_one_lsb)
{
  /* 1/128 = 0.0078125 exactly, so a zero tolerance is legitimate here. */
  ASSERT_NEAR(0.0078125f, TMP117_RawToCelsius(1), 0.0f);
}

TEST(raw_to_celsius_room_temperature)
{
  /* The datasheet's worked example: 3200 counts is exactly 25 C. */
  ASSERT_NEAR(25.0f, TMP117_RawToCelsius(3200), 0.0f);
}

TEST(raw_to_celsius_negative)
{
  /*
   * The bug this exists to catch. -3200 counts is -25 C; if the driver ever
   * treats the register as unsigned, this comes out around +487 C instead.
   */
  ASSERT_NEAR(-25.0f, TMP117_RawToCelsius(-3200), 0.0f);
}

TEST(raw_to_celsius_negative_one_lsb)
{
  /* Just below zero - the sign has to survive a value of magnitude 1. */
  ASSERT_NEAR(-0.0078125f, TMP117_RawToCelsius(-1), 0.0f);
}

TEST(raw_to_celsius_datasheet_limits)
{
  /* -40 C and +150 C, the ends of the specified operating range. */
  ASSERT_NEAR(-40.0f, TMP117_RawToCelsius(-5120), 0.0f);
  ASSERT_NEAR(150.0f, TMP117_RawToCelsius(19200), 0.0f);
}

TEST(raw_to_celsius_full_scale)
{
  /* The extremes of int16_t, well outside the operating range but they must
     still convert sanely rather than overflowing into nonsense. */
  ASSERT_NEAR(255.9921875f, TMP117_RawToCelsius(32767), 0.0001f);
  ASSERT_NEAR(-256.0f, TMP117_RawToCelsius(-32768), 0.0001f);
}

/* ------------------------------------------------------------------------- */
/* Initialisation                                                            */
/* ------------------------------------------------------------------------- */

TEST(init_succeeds_and_records_identity)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;

  fake_i2c_reset();
  dev = fake_i2c_add_device(TMP117_I2C_ADDR_GND, FAKE_I2C_STRIDE_16BIT);
  /* Revision 2 in the top nibble, part number 0x117 in the low 12 bits. */
  fake_i2c_set_reg16(dev, REG_DEVICE_ID, 0x2117U);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND));
  ASSERT_EQ_HEX(0x117U, tmp.device_id);

  /* The revision must be split off rather than compared - a new die stepping
     must not stop the driver working. */
  ASSERT_EQ_INT(2, tmp.revision);
}

TEST(init_rejects_wrong_device_id)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;

  fake_i2c_reset();
  dev = fake_i2c_add_device(TMP117_I2C_ADDR_GND, FAKE_I2C_STRIDE_16BIT);
  fake_i2c_set_reg16(dev, REG_DEVICE_ID, 0x0116U);   /* Nearly right */

  ASSERT_EQ_INT(TMP117_ERR_DEVICE_ID,
                TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND));
}

TEST(init_fails_when_nothing_answers)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;

  fake_i2c_reset();
  /* Sensor present, but at a different address than we look for - exactly
     what a mis-set ADD0 jumper looks like. */
  make_tmp117(TMP117_I2C_ADDR_SCL, 3200);

  ASSERT_EQ_INT(TMP117_ERR_I2C,
                TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND));
}

TEST(init_uses_correct_shifted_address)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND));

  /*
   * The fake looks devices up by un-shifting the address the driver passed.
   * If the driver forgot the << 1, no device would be found and init would
   * have failed above - so reaching here with traffic recorded proves the
   * shift happened.
   */
  ASSERT_TRUE(dev->read_count > 0U);
}

TEST(init_rejects_null_arguments)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;

  fake_i2c_reset();

  ASSERT_EQ_INT(TMP117_ERR_PARAM,
                TMP117_Init(NULL, &hi2c, TMP117_I2C_ADDR_GND));
  ASSERT_EQ_INT(TMP117_ERR_PARAM,
                TMP117_Init(&tmp, NULL, TMP117_I2C_ADDR_GND));
}

/* ------------------------------------------------------------------------- */
/* Configuration register packing                                            */
/* ------------------------------------------------------------------------- */

TEST(config_packs_averaging_and_cycle_into_right_bits)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  TMP117_Config_t config;
  FakeI2CDevice *dev;
  uint16_t written;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  config.averaging  = TMP117_AVG_32;    /* 0b10 -> bits 6:5  */
  config.conv_cycle = TMP117_CONV_500_MS; /* 0b011 -> bits 9:7 */
  ASSERT_EQ_INT(TMP117_OK, TMP117_SetConfig(&tmp, &config));

  written = fake_i2c_get_reg16(dev, REG_CONFIGURATION);

  /* Expected: mode shutdown (0b01 << 10) | conv (0b011 << 7) | avg (0b10 << 5)
     = 0x0400 | 0x0180 | 0x0040 = 0x05C0. */
  ASSERT_EQ_HEX(0x05C0U, written);
}

TEST(config_leaves_sensor_shut_down)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;
  uint16_t mode;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND));

  /* After init the chip should be idle, not free-running - otherwise it burns
     power converting results nobody collects. */
  mode = (uint16_t)((fake_i2c_get_reg16(dev, REG_CONFIGURATION) >> 10) & 0x3U);
  ASSERT_EQ_INT(TMP117_MODE_SHUTDOWN, mode);
}

TEST(conversion_time_tracks_averaging)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  TMP117_Config_t config;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  config.conv_cycle = TMP117_CONV_1_S;

  /* The datasheet one-shot times, plus the driver's fixed 10 ms margin. */
  config.averaging = TMP117_AVG_NONE;
  TMP117_SetConfig(&tmp, &config);
  ASSERT_EQ_INT(16U + 10U, TMP117_GetConversionTimeMs(&tmp));

  config.averaging = TMP117_AVG_8;
  TMP117_SetConfig(&tmp, &config);
  ASSERT_EQ_INT(125U + 10U, TMP117_GetConversionTimeMs(&tmp));

  config.averaging = TMP117_AVG_64;
  TMP117_SetConfig(&tmp, &config);
  ASSERT_EQ_INT(1000U + 10U, TMP117_GetConversionTimeMs(&tmp));
}

/* ------------------------------------------------------------------------- */
/* Measurement                                                               */
/* ------------------------------------------------------------------------- */

TEST(measure_returns_expected_temperature)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius = 0.0f;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);   /* 25.000 C */
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Measure(&tmp, &celsius));
  ASSERT_NEAR(25.0f, celsius, 0.0001f);
}

TEST(measure_handles_sub_zero_temperature)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius = 0.0f;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, -1280);  /* -10.000 C */
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Measure(&tmp, &celsius));
  ASSERT_NEAR(-10.0f, celsius, 0.0001f);
}

TEST(measure_reads_big_endian_not_little)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;
  float celsius = 0.0f;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 0);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  /*
   * Place bytes 0x0C, 0x80 on the wire in that order. Read big endian (the
   * TMP117's actual order) that is 0x0C80 = 3200 = 25 C. Read little endian -
   * the BMP384's order, and an easy copy-paste mistake between two drivers on
   * one bus - it would be 0x800C = -32756 = about -256 C.
   */
  fake_i2c_poke(dev, REG_TEMP_RESULT, 0U, 0x0CU);
  fake_i2c_poke(dev, REG_TEMP_RESULT, 1U, 0x80U);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Measure(&tmp, &celsius));
  ASSERT_NEAR(25.0f, celsius, 0.0001f);
}

TEST(measure_triggers_one_shot_mode)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;
  float celsius = 0.0f;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Measure(&tmp, &celsius));

  /* The fake only sets data-ready when it sees a one-shot command, so a
     successful measure proves the driver actually asked for one. */
  ASSERT_TRUE((fake_i2c_get_reg16(dev, REG_CONFIGURATION) & CFG_DATA_READY)
              != 0U);
}

TEST(measure_times_out_when_conversion_never_completes)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;
  float celsius = 0.0f;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  /* Remove the behaviour hook: now the chip accepts the command and simply
     never raises data-ready, like a part that has locked up. */
  dev->on_write = NULL;

  ASSERT_EQ_INT(TMP117_ERR_TIMEOUT, TMP117_Measure(&tmp, &celsius));
}

TEST(measure_terminates_across_tick_rollover)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;
  float celsius = 0.0f;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);
  dev->on_write = NULL;   /* Force the timeout path */

  /*
   * Start the clock a few ticks below the 32-bit wrap, so the deadline
   * computed inside the driver overflows to a small number. A naive
   * "now < deadline" comparison exits immediately or loops forever here; the
   * signed-difference form the driver uses handles it. If this test ever
   * hangs, that pattern has been broken.
   */
  fake_hal_set_tick(0xFFFFFFF0U);

  ASSERT_EQ_INT(TMP117_ERR_TIMEOUT, TMP117_Measure(&tmp, &celsius));
}

/* ------------------------------------------------------------------------- */
/* Error handling                                                            */
/* ------------------------------------------------------------------------- */

TEST(bus_failure_propagates_from_measure)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius = 999.0f;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  /* The cable falls out right before the next reading. */
  fake_i2c_fail_next(1);

  ASSERT_EQ_INT(TMP117_ERR_I2C, TMP117_Measure(&tmp, &celsius));

  /* And the caller's variable must be left alone rather than filled with
     something invented - stale data is recoverable, fabricated data is not. */
  ASSERT_NEAR(999.0f, celsius, 0.0001f);
}

TEST(data_ready_reports_false_on_bus_error)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  bool ready = true;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  fake_i2c_fail_next(1);

  ASSERT_EQ_INT(TMP117_ERR_I2C, TMP117_IsDataReady(&tmp, &ready));

  /* Belt and braces: a caller that ignores the return code must not be told
     data is waiting when the read failed. */
  ASSERT_FALSE(ready);
}

TEST(functions_reject_null_arguments)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius;
  bool ready;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_Measure(NULL, &celsius));
  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_Measure(&tmp, NULL));
  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_ReadTemperature(&tmp, NULL));
  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_IsDataReady(NULL, &ready));
  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_IsDataReady(&tmp, NULL));
  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_SoftReset(NULL));
  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_SetConfig(&tmp, NULL));
  ASSERT_EQ_INT(0U, TMP117_GetConversionTimeMs(NULL));
}


/* ------------------------------------------------------------------------- */
/* Non-blocking Start()/Process()                                            */
/* ------------------------------------------------------------------------- */

TEST(process_is_idle_before_start)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius = 0.0f;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  /* Nothing started, so nothing to advance - and crucially it must not
     invent a reading. */
  ASSERT_EQ_INT(TMP117_IDLE, TMP117_Process(&tmp, &celsius));
  ASSERT_NEAR(0.0f, celsius, 0.0001f);
}

TEST(process_reports_busy_until_conversion_time_elapses)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius = 0.0f;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  /* Freeze simulated time so the deadline cannot pass. */
  fake_hal_set_tick_per_transfer(0U);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Start(&tmp));
  ASSERT_EQ_INT(TMP117_BUSY, TMP117_Process(&tmp, &celsius));
  ASSERT_EQ_INT(TMP117_BUSY, TMP117_Process(&tmp, &celsius));

  /* Nothing written while busy. */
  ASSERT_NEAR(0.0f, celsius, 0.0001f);
}

TEST(process_yields_a_sample_once_the_deadline_passes)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius = 0.0f;
  int guard;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  ASSERT_EQ_INT(TMP117_OK, TMP117_Start(&tmp));

  /*
   * Time is advanced explicitly here. It has to be: Process() issues no bus
   * traffic at all while the conversion is running, and the fake clock only
   * ticks on transfers - so without this the loop would spin forever on
   * TMP117_BUSY. That models the real system correctly, where time passes
   * because the main loop keeps running, not because of I2C activity.
   */
  for (guard = 0; guard < 1000; guard++)
  {
    TMP117_Result_t r = TMP117_Process(&tmp, &celsius);
    if (r != TMP117_BUSY)
    {
      ASSERT_EQ_INT(TMP117_SAMPLE_READY, r);
      break;
    }
    fake_hal_set_tick(fake_hal_get_tick() + 1U);
  }

  ASSERT_TRUE(guard < 1000);
  ASSERT_NEAR(25.0f, celsius, 0.0001f);

  /* Back to idle, so the next Start() is what drives the next reading. */
  ASSERT_EQ_INT(TMP117_IDLE, TMP117_Process(&tmp, &celsius));
}

TEST(process_does_not_poll_the_bus_while_converting)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;
  float celsius = 0.0f;
  uint32_t reads_before;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  fake_hal_set_tick_per_transfer(0U);   /* Freeze time */
  ASSERT_EQ_INT(TMP117_OK, TMP117_Start(&tmp));

  reads_before = dev->read_count;

  /* The whole point of the refactor: spinning on Process() must NOT generate
     bus traffic before the conversion could possibly be finished. The old
     blocking Measure() issued ~275 reads across the same interval. */
  for (int i = 0; i < 50; i++)
  {
    ASSERT_EQ_INT(TMP117_BUSY, TMP117_Process(&tmp, &celsius));
  }

  ASSERT_EQ_INT(reads_before, dev->read_count);
}

TEST(process_times_out_when_conversion_never_completes)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *dev;
  float celsius = 99.0f;
  int guard;

  fake_i2c_reset();
  dev = make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  /* Cleared BEFORE Start(), so the trigger write does not arm data-ready.
     Clearing it afterwards would leave the flag already set and the
     conversion would succeed immediately. */
  dev->on_write = NULL;
  ASSERT_EQ_INT(TMP117_OK, TMP117_Start(&tmp));

  for (guard = 0; guard < 2000; guard++)
  {
    if (TMP117_Process(&tmp, &celsius) == TMP117_SAMPLE_FAILED)
    {
      break;
    }
    fake_hal_set_tick(fake_hal_get_tick() + 1U);
  }

  ASSERT_TRUE(guard < 2000);
  ASSERT_EQ_INT(TMP117_ERR_TIMEOUT, tmp.last_status);

  /* Must return to idle, or the sensor would never be read again. */
  ASSERT_EQ_INT(TMP117_IDLE, TMP117_Process(&tmp, &celsius));

  /* And a failed reading must not overwrite the caller's data. */
  ASSERT_NEAR(99.0f, celsius, 0.0001f);
}

TEST(start_reports_bus_failure)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius = 0.0f;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  fake_i2c_fail_next(1);
  ASSERT_EQ_INT(TMP117_ERR_I2C, TMP117_Start(&tmp));

  /* A failed start must leave the machine idle rather than stranded in
     CONVERTING waiting for a conversion that was never begun. */
  ASSERT_EQ_INT(TMP117_IDLE, TMP117_Process(&tmp, &celsius));
}

TEST(process_rejects_null_arguments)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  float celsius;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);
  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);

  ASSERT_EQ_INT(TMP117_ERR_PARAM, TMP117_Start(NULL));
  ASSERT_EQ_INT(TMP117_SAMPLE_FAILED, TMP117_Process(NULL, &celsius));
  ASSERT_EQ_INT(TMP117_SAMPLE_FAILED, TMP117_Process(&tmp, NULL));
}

/* ------------------------------------------------------------------------- */
/* Coexistence with the BMP384                                               */
/* ------------------------------------------------------------------------- */

TEST(shares_bus_without_disturbing_bmp384)
{
  I2C_HandleTypeDef hi2c = {0};
  TMP117_HandleTypeDef tmp;
  FakeI2CDevice *other;
  float celsius = 0.0f;

  fake_i2c_reset();
  make_tmp117(TMP117_I2C_ADDR_GND, 3200);

  /* A second device at the BMP384's address, holding a recognisable pattern. */
  other = fake_i2c_add_device(0x77U, FAKE_I2C_STRIDE_8BIT);
  other->regs[0x00] = 0x50U;
  other->regs[0x1B] = 0xA5U;

  TMP117_Init(&tmp, &hi2c, TMP117_I2C_ADDR_GND);
  ASSERT_EQ_INT(TMP117_OK, TMP117_Measure(&tmp, &celsius));
  ASSERT_NEAR(25.0f, celsius, 0.0001f);

  /* The TMP117 driver must not have written to its neighbour. The addresses
     do not overlap, but the register NUMBERS do - both use 0x00 and 0x01 -
     so an addressing bug would show up here as corruption. */
  ASSERT_EQ_INT(0U, other->write_count);
  ASSERT_EQ_HEX(0xA5U, other->regs[0x1B]);
}

/* ------------------------------------------------------------------------- */

int main(void)
{
  TEST_SUITE_BEGIN("TMP117 driver");

  RUN_TEST(raw_to_celsius_zero);
  RUN_TEST(raw_to_celsius_one_lsb);
  RUN_TEST(raw_to_celsius_room_temperature);
  RUN_TEST(raw_to_celsius_negative);
  RUN_TEST(raw_to_celsius_negative_one_lsb);
  RUN_TEST(raw_to_celsius_datasheet_limits);
  RUN_TEST(raw_to_celsius_full_scale);

  RUN_TEST(init_succeeds_and_records_identity);
  RUN_TEST(init_rejects_wrong_device_id);
  RUN_TEST(init_fails_when_nothing_answers);
  RUN_TEST(init_uses_correct_shifted_address);
  RUN_TEST(init_rejects_null_arguments);

  RUN_TEST(config_packs_averaging_and_cycle_into_right_bits);
  RUN_TEST(config_leaves_sensor_shut_down);
  RUN_TEST(conversion_time_tracks_averaging);

  RUN_TEST(measure_returns_expected_temperature);
  RUN_TEST(measure_handles_sub_zero_temperature);
  RUN_TEST(measure_reads_big_endian_not_little);
  RUN_TEST(measure_triggers_one_shot_mode);
  RUN_TEST(measure_times_out_when_conversion_never_completes);
  RUN_TEST(measure_terminates_across_tick_rollover);

  RUN_TEST(bus_failure_propagates_from_measure);
  RUN_TEST(data_ready_reports_false_on_bus_error);
  RUN_TEST(functions_reject_null_arguments);

  RUN_TEST(process_is_idle_before_start);
  RUN_TEST(process_reports_busy_until_conversion_time_elapses);
  RUN_TEST(process_yields_a_sample_once_the_deadline_passes);
  RUN_TEST(process_does_not_poll_the_bus_while_converting);
  RUN_TEST(process_times_out_when_conversion_never_completes);
  RUN_TEST(start_reports_bus_failure);
  RUN_TEST(process_rejects_null_arguments);

  RUN_TEST(shares_bus_without_disturbing_bmp384);

  return TEST_SUITE_END();
}
