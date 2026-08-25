/**
  ******************************************************************************
  * @file    fake_hal.c
  * @brief   Implementation of the fake HAL and the simulated I2C bus.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  ******************************************************************************
  */

#include "stm32h5xx_hal.h"
#include "fake_i2c.h"

#include <string.h>

/* Module state. Static, because there is exactly one simulated bus and tests
   run one at a time - fake_i2c_reset() puts it all back to a known state. */
static FakeI2CDevice s_devices[FAKE_I2C_MAX_DEVICES];
static uint32_t s_tick;
static uint32_t s_tick_per_transfer = 1U;
static uint32_t s_fail_countdown;
static uint32_t s_transfer_count;

/* --- Bus control ---------------------------------------------------------- */

void fake_i2c_reset(void)
{
  memset(s_devices, 0, sizeof(s_devices));
  s_tick = 0U;
  s_tick_per_transfer = 1U;
  s_fail_countdown = 0U;
  s_transfer_count = 0U;
}

FakeI2CDevice *fake_i2c_add_device(uint8_t addr, uint8_t reg_stride)
{
  for (int i = 0; i < FAKE_I2C_MAX_DEVICES; i++)
  {
    if (s_devices[i].addr == 0U)
    {
      memset(&s_devices[i], 0, sizeof(s_devices[i]));
      s_devices[i].addr = addr;
      s_devices[i].reg_stride =
          (reg_stride == 0U) ? FAKE_I2C_STRIDE_8BIT : reg_stride;
      return &s_devices[i];
    }
  }

  return NULL;   /* Out of slots - raise FAKE_I2C_MAX_DEVICES if you hit this */
}

/**
  * @brief  Byte offset of the @p byte_index'th byte of register @p reg.
  *
  * The single place the register-width distinction is applied. Everything that
  * touches a device's byte store goes through here, so there is one definition
  * of what a register number means rather than one per call site.
  */
static size_t reg_offset(const FakeI2CDevice *dev,
                         uint8_t reg,
                         uint16_t byte_index)
{
  size_t stride = (dev->reg_stride == 0U) ? 1U : (size_t)dev->reg_stride;

  return (((size_t)reg * stride) + (size_t)byte_index) % FAKE_I2C_REG_COUNT;
}

void fake_i2c_poke(FakeI2CDevice *dev,
                   uint8_t reg,
                   uint16_t byte_index,
                   uint8_t value)
{
  dev->regs[reg_offset(dev, reg, byte_index)] = value;
}

uint8_t fake_i2c_peek(const FakeI2CDevice *dev,
                      uint8_t reg,
                      uint16_t byte_index)
{
  return dev->regs[reg_offset(dev, reg, byte_index)];
}

FakeI2CDevice *fake_i2c_get_device(uint8_t addr)
{
  for (int i = 0; i < FAKE_I2C_MAX_DEVICES; i++)
  {
    if (s_devices[i].addr == addr)
    {
      return &s_devices[i];
    }
  }

  return NULL;
}

void fake_i2c_set_reg16(FakeI2CDevice *dev, uint8_t reg, uint16_t value)
{
  /* Big endian, matching the TMP117: high byte first within the register. */
  fake_i2c_poke(dev, reg, 0U, (uint8_t)(value >> 8));
  fake_i2c_poke(dev, reg, 1U, (uint8_t)(value & 0xFFU));
}

uint16_t fake_i2c_get_reg16(const FakeI2CDevice *dev, uint8_t reg)
{
  return (uint16_t)(((uint16_t)fake_i2c_peek(dev, reg, 0U) << 8) |
                    (uint16_t)fake_i2c_peek(dev, reg, 1U));
}

void fake_i2c_fail_next(uint32_t count)
{
  s_fail_countdown = count;
}

uint32_t fake_i2c_transfer_count(void)
{
  return s_transfer_count;
}

/* --- Simulated time ------------------------------------------------------- */

void fake_hal_set_tick_per_transfer(uint32_t ms)
{
  s_tick_per_transfer = ms;
}

uint32_t fake_hal_get_tick(void)
{
  return s_tick;
}

void fake_hal_set_tick(uint32_t ms)
{
  s_tick = ms;
}

/* --- The fake HAL itself -------------------------------------------------- */

/**
  * @brief  Shared entry logic: count the transfer, advance simulated time, and
  *         decide whether this one has been told to fail.
  */
static HAL_StatusTypeDef fake_begin_transfer(void)
{
  s_transfer_count++;
  s_tick += s_tick_per_transfer;

  if (s_fail_countdown > 0U)
  {
    s_fail_countdown--;
    return HAL_ERROR;
  }

  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c,
                                   uint16_t DevAddress,
                                   uint16_t MemAddress,
                                   uint16_t MemAddSize,
                                   uint8_t *pData,
                                   uint16_t Size,
                                   uint32_t Timeout)
{
  FakeI2CDevice *dev;
  uint8_t addr7;

  (void)hi2c;
  (void)MemAddSize;
  (void)Timeout;

  if (fake_begin_transfer() != HAL_OK)
  {
    return HAL_ERROR;
  }

  /*
   * Undo the shift the driver applied. If a driver forgets to shift, this
   * lookup finds no device and the transfer fails - which is precisely the
   * symptom you get on real hardware, so the fake reproduces the bug rather
   * than papering over it.
   */
  addr7 = (uint8_t)(DevAddress >> 1);

  dev = fake_i2c_get_device(addr7);
  if (dev == NULL)
  {
    return HAL_ERROR;   /* Nobody home: the real bus would NACK. */
  }

  if (dev->on_read != NULL)
  {
    dev->on_read(dev, (uint8_t)MemAddress, Size);
  }

  /*
   * Registers auto-increment. With an 8-bit stride that walks one register per
   * byte, and with a 16-bit stride two bytes per register - so asking for 6
   * bytes means three registers on a TMP117-style part and six on a BMP384.
   */
  for (uint16_t i = 0; i < Size; i++)
  {
    pData[i] = dev->regs[reg_offset(dev, (uint8_t)MemAddress, i)];
  }

  dev->read_count++;
  dev->last_reg_read = (uint8_t)MemAddress;

  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c,
                                    uint16_t DevAddress,
                                    uint16_t MemAddress,
                                    uint16_t MemAddSize,
                                    uint8_t *pData,
                                    uint16_t Size,
                                    uint32_t Timeout)
{
  FakeI2CDevice *dev;
  uint8_t addr7;

  (void)hi2c;
  (void)MemAddSize;
  (void)Timeout;

  if (fake_begin_transfer() != HAL_OK)
  {
    return HAL_ERROR;
  }

  addr7 = (uint8_t)(DevAddress >> 1);

  dev = fake_i2c_get_device(addr7);
  if (dev == NULL)
  {
    return HAL_ERROR;
  }

  for (uint16_t i = 0; i < Size; i++)
  {
    dev->regs[reg_offset(dev, (uint8_t)MemAddress, i)] = pData[i];
  }

  dev->write_count++;
  dev->last_reg_written = (uint8_t)MemAddress;

  /* Behaviour hook runs after the bytes land, so it can react to them. */
  if (dev->on_write != NULL)
  {
    dev->on_write(dev, (uint8_t)MemAddress, pData, Size);
  }

  return HAL_OK;
}

uint32_t HAL_GetTick(void)
{
  return s_tick;
}

void HAL_Delay(uint32_t Delay)
{
  /* No real waiting: just move the simulated clock. This is why the whole
     suite runs in milliseconds instead of the minutes it would take to
     actually sleep through every reset and conversion. */
  s_tick += Delay;
}
