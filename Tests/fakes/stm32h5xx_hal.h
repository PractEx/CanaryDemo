/**
  ******************************************************************************
  * @file    stm32h5xx_hal.h  (TEST FAKE - not the real ST header)
  * @brief   Minimal stand-in for the ST HAL, so the sensor drivers can be
  *          compiled and run on a normal PC.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  ******************************************************************************
  *
  * HOW THIS WORKS - AND WHY IT IS NOT A HACK
  * -----------------------------------------
  * The drivers under test start with #include "stm32h5xx_hal.h". The compiler
  * resolves that by searching the include path in order, so if the test build
  * puts THIS directory first, the drivers get this file instead of ST's. The
  * driver source is compiled completely unmodified - it just finds a different
  * definition of the world underneath it.
  *
  * That technique has a name: a "seam". It lets you swap out a dependency at
  * build time without the code under test containing any test-only branches,
  * #ifdef TESTING blocks, or injected mocks. The firmware you ship is byte for
  * byte the firmware you tested the logic of.
  *
  * What is here is only what the two drivers actually touch. It is deliberately
  * NOT a general-purpose HAL emulator - if a driver starts using a new HAL
  * call, the test build fails to link, which is exactly the reminder you want.
  *
  * The behaviour behind these declarations lives in fake_hal.c.
  ******************************************************************************
  */

#ifndef __FAKE_STM32H5XX_HAL_H
#define __FAKE_STM32H5XX_HAL_H

#include <stddef.h>
#include <stdint.h>

/** Mirrors the real HAL_StatusTypeDef, including the numeric values. */
typedef enum
{
  HAL_OK      = 0x00,
  HAL_ERROR   = 0x01,
  HAL_BUSY    = 0x02,
  HAL_TIMEOUT = 0x03
} HAL_StatusTypeDef;

/**
  * Stand-in for the I2C peripheral handle.
  *
  * The drivers only ever pass this pointer straight back to the HAL - they
  * never look inside it - so the test build does not need it to contain
  * anything real. An 'id' field is kept so a test could tell two buses apart.
  */
typedef struct
{
  int id;
} I2C_HandleTypeDef;

/* Register-address widths, same values the real HAL uses. */
#define I2C_MEMADD_SIZE_8BIT    0x00000001U
#define I2C_MEMADD_SIZE_16BIT   0x00000010U

/* The HAL entry points the drivers call. Implemented in fake_hal.c. */
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c,
                                   uint16_t DevAddress,
                                   uint16_t MemAddress,
                                   uint16_t MemAddSize,
                                   uint8_t *pData,
                                   uint16_t Size,
                                   uint32_t Timeout);

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c,
                                    uint16_t DevAddress,
                                    uint16_t MemAddress,
                                    uint16_t MemAddSize,
                                    uint8_t *pData,
                                    uint16_t Size,
                                    uint32_t Timeout);

uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t Delay);

#endif /* __FAKE_STM32H5XX_HAL_H */
