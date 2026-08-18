/**
  ******************************************************************************
  * @file    fake_i2c.h
  * @brief   A simulated I2C bus with pretend sensors on it, for host tests.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  ******************************************************************************
  *
  * WHAT THIS IS FOR
  * ----------------
  * A unit test has to be able to answer "what would the driver do if the
  * sensor said X?" without owning a sensor that can be talked into saying X.
  * Freezing temperatures, a chip that never finishes converting, a bus that
  * fails on the fourth transfer - all trivial here, all painful on a bench.
  *
  * So this file models the bus. You place a device at an address, pre-load its
  * registers with whatever bytes you want the driver to see, and then let the
  * driver run. Afterwards you can inspect exactly which registers it touched.
  *
  * The model is deliberately simple - a flat register array plus a couple of
  * behaviour hooks. It is not trying to be a cycle-accurate I2C simulator; it
  * only has to be faithful enough to catch driver bugs.
  ******************************************************************************
  */

#ifndef __FAKE_I2C_H
#define __FAKE_I2C_H

#include <stdbool.h>
#include <stdint.h>

#define FAKE_I2C_MAX_DEVICES    4

/* Byte store per device. 512 rather than 256 so a 2-byte-stride device can
   still address the full 8-bit register number space without wrapping. */
#define FAKE_I2C_REG_COUNT      512

/* Values for FakeI2CDevice.reg_stride. */
#define FAKE_I2C_STRIDE_8BIT    1U   /*!< BMP384-style: register n = byte n  */
#define FAKE_I2C_STRIDE_16BIT   2U   /*!< TMP117-style: register n = 2 bytes */

/**
  * A pretend device on the bus.
  *
  * REGISTER WIDTH IS NOT COSMETIC
  * ------------------------------
  * The two sensors on this bus number their registers differently, and the
  * fake has to model that or it produces wrong answers:
  *
  *   BMP384  - registers are ONE byte. Register n is byte n, and reading 6
  *             bytes from register 0x04 walks registers 0x04 through 0x09.
  *   TMP117  - registers are TWO bytes. Register n is a whole 16-bit entity;
  *             registers 0x00 and 0x01 are adjacent registers, NOT overlapping
  *             byte pairs.
  *
  * Storing both in one flat byte array indexed by register number is wrong for
  * the TMP117: register 0x00 would occupy bytes 0 and 1 while register 0x01
  * occupied bytes 1 and 2, so writing the configuration register would corrupt
  * the low byte of the temperature register. (This is not hypothetical - the
  * first version of this file did exactly that, and the resulting 25.0 C read
  * back as 24.36 C.)
  *
  * So each device declares a stride: 1 byte per register or 2. The byte offset
  * of register n is n * stride. With stride 1 that is just n, which is why the
  * BMP384 tests can index regs[] directly and be correct.
  */
typedef struct FakeI2CDevice FakeI2CDevice;

/**
  * Hook called after the driver writes to a register. This is how a fake
  * device grows behaviour: the TMP117 fake watches for a one-shot command and
  * arms its data-ready bit, the BMP384 fake watches for forced mode.
  * Pass NULL for a purely passive register file.
  */
typedef void (*FakeI2CWriteHook)(FakeI2CDevice *dev,
                                 uint8_t reg,
                                 const uint8_t *data,
                                 uint16_t len);

/**
  * Hook called before the driver reads a register, so a fake device can make
  * a value depend on elapsed time. Pass NULL if not needed.
  */
typedef void (*FakeI2CReadHook)(FakeI2CDevice *dev, uint8_t reg, uint16_t len);

struct FakeI2CDevice
{
  uint8_t          addr;          /*!< 7-bit address, or 0 if slot unused    */
  uint8_t          reg_stride;    /*!< Bytes per register: 1 or 2            */
  uint8_t          regs[FAKE_I2C_REG_COUNT];   /*!< Byte store; see above    */
  FakeI2CWriteHook on_write;
  FakeI2CReadHook  on_read;

  /* Scratch space for the hooks to keep state in, e.g. "ready at tick N". */
  uint32_t         user_a;
  uint32_t         user_b;

  /* Observability: what did the driver actually do? */
  uint32_t         read_count;
  uint32_t         write_count;
  uint8_t          last_reg_read;
  uint8_t          last_reg_written;
};

/* --- Bus control ---------------------------------------------------------- */

/** Wipe the bus: no devices, no faults, tick back to zero. Call per test. */
void fake_i2c_reset(void);

/**
  * Place a device at @p addr and return it so you can populate its registers.
  * @param reg_stride FAKE_I2C_STRIDE_8BIT or FAKE_I2C_STRIDE_16BIT - see the
  *                   note on FakeI2CDevice; getting this wrong silently
  *                   corrupts neighbouring registers.
  */
FakeI2CDevice *fake_i2c_add_device(uint8_t addr, uint8_t reg_stride);

/** Look up a device already on the bus, or NULL. */
FakeI2CDevice *fake_i2c_get_device(uint8_t addr);

/** Store a 16-bit value big-endian at @p reg (TMP117 byte order). */
void fake_i2c_set_reg16(FakeI2CDevice *dev, uint8_t reg, uint16_t value);

/** Read back a 16-bit big-endian value, e.g. to check what a driver wrote. */
uint16_t fake_i2c_get_reg16(const FakeI2CDevice *dev, uint8_t reg);

/**
  * Set one individual byte of a register, counting from its first byte.
  *
  * Use this when a test cares about byte ORDER on the wire rather than the
  * value - for example proving a driver reads big endian and not little.
  * Going through here rather than indexing regs[] keeps the stride mapping in
  * one place.
  */
void fake_i2c_poke(FakeI2CDevice *dev,
                   uint8_t reg,
                   uint16_t byte_index,
                   uint8_t value);

/** Read one individual byte of a register. */
uint8_t fake_i2c_peek(const FakeI2CDevice *dev,
                      uint8_t reg,
                      uint16_t byte_index);

/* --- Fault injection ------------------------------------------------------ */

/**
  * Make the next @p count transfers fail with HAL_ERROR, then resume working.
  * Use this to prove a driver propagates bus errors instead of returning
  * success with garbage - the error path is the half nobody tests by hand.
  */
void fake_i2c_fail_next(uint32_t count);

/** Total transfers attempted since the last reset, failures included. */
uint32_t fake_i2c_transfer_count(void);

/* --- Simulated time ------------------------------------------------------- */

/**
  * Every simulated transfer advances the clock by this many milliseconds, so
  * that a driver polling "are you ready yet?" makes progress instead of
  * spinning forever. Set to 0 to freeze time and test a timeout.
  */
void fake_hal_set_tick_per_transfer(uint32_t ms);

/** Read or force the simulated millisecond counter. */
uint32_t fake_hal_get_tick(void);
void fake_hal_set_tick(uint32_t ms);

#endif /* __FAKE_I2C_H */
