/**
  ******************************************************************************
  * @file    bmp384.h
  * @brief   Driver for the Bosch BMP384 barometric pressure / temperature
  *          sensor over I2C.
  ******************************************************************************
  *
  * WHAT THIS CHIP IS
  * -----------------
  * The BMP384 measures absolute air pressure and its own die temperature. It
  * shares its register map and maths with the BMP380 / BMP388 family, so
  * datasheets and application notes for those parts apply here too.
  *
  * The sensor does NOT hand you ready-to-use numbers. It returns two 24-bit
  * "uncompensated" (raw) counts. Every individual chip is calibrated at the
  * factory, and its personal correction coefficients are burned into an
  * on-chip ROM (Bosch calls it NVM). You must read those coefficients once at
  * start-up and then run every raw reading through a correction polynomial.
  * That is what the compensation code in bmp384.c does, and it is why a raw
  * reading on its own is meaningless.
  *
  * Note also that pressure compensation depends on temperature, so the two
  * channels are not independent: you always compensate temperature first.
  *
  * HOW WE TALK TO IT
  * -----------------
  * Over I2C. The BMP384 presents a bank of 8-bit registers; you address one by
  * number (0x00..0x7E) and then read or write bytes. Reads auto-increment, so
  * asking for 6 bytes at register 0x04 walks 0x04..0x09 in one transaction.
  *
  * SLEEP, FORCED AND NORMAL MODE
  * -----------------------------
  * The chip has three power modes:
  *   - sleep:  idle, drawing almost nothing. Configuration registers can only
  *             be written in this mode.
  *   - forced: performs exactly ONE measurement, then drops back to sleep.
  *   - normal: measures continuously at a rate set by the ODR register.
  *
  * This driver uses forced mode. When you sample slowly - here, twice a second
  * - forced mode is the right choice: the chip sleeps between readings instead
  * of burning power converting results nobody reads, and each reading is taken
  * at a moment you chose rather than whenever the internal timer happened to
  * fire.
  *
  * TYPICAL USE
  * -----------
  *   BMP384_HandleTypeDef bmp;
  *   BMP384_Init(&bmp, &hi2c4, BMP384_I2C_ADDR_SECONDARY);
  *   ...
  *   BMP384_Data_t d;
  *   BMP384_Measure(&bmp, &d);   // blocks ~20 ms, then d holds real units
  *
  * BMP384_Measure() is a blocking call: it asks for a conversion and then sits
  * in a polling loop until the answer is ready. That is fine from main() or an
  * RTOS task, but NEVER call it from an interrupt handler - an ISR that stalls
  * for 20 ms will wreck the timing of everything else in the system. If you
  * need to start a reading from an ISR, use the three-step form instead:
  * BMP384_TriggerMeasurement() in the ISR (a short register write), then
  * BMP384_IsDataReady() / BMP384_ReadData() from your main loop.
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

/**
  * 7-bit I2C addresses.
  *
  * The BMP384 can sit at one of two addresses so that you can put two of them
  * on the same bus. Which one it answers to is decided by the voltage on its
  * SDO pin: tied low gives 0x76, tied high gives 0x77.
  *
  * On a breakout board you usually cannot see that pin - the board decides for
  * you. The SparkFun Qwiic BMP384 pulls SDO high, so it answers on 0x77
  * (BMP384_I2C_ADDR_SECONDARY) unless you resolder its ADR jumper.
  *
  * These are 7-bit addresses, which is how the datasheet quotes them. ST's HAL
  * wants the address already shifted left by one; the driver does that shift
  * for you, so always pass the 7-bit value here.
  */
#define BMP384_I2C_ADDR_PRIMARY     0x76U
#define BMP384_I2C_ADDR_SECONDARY   0x77U

/**
  * Expected content of the CHIP_ID register (shared with BMP380 / BMP388).
  *
  * Reading this back at start-up is a cheap sanity check: if it matches, your
  * wiring, pull-ups, bus speed and address are all correct. If the read fails
  * outright the sensor is not answering at all; if it succeeds but returns
  * something other than 0x50, you are talking to a different chip.
  */
#define BMP384_CHIP_ID              0x50U

/* Exported types ------------------------------------------------------------*/

/**
  * Driver return codes.
  *
  * Every function that touches the bus returns one of these. Check it. A
  * sensor can be unplugged, a pull-up can be missing, a cable can be too long
  * - all of which show up here as BMP384_ERR_I2C rather than as a crash.
  */
typedef enum
{
  BMP384_OK = 0,          /*!< Operation completed successfully              */
  BMP384_ERR_I2C,         /*!< Bus transfer failed: no ACK, wrong address,
                               missing pull-ups, or bad wiring               */
  BMP384_ERR_CHIP_ID,     /*!< Something answered, but it is not a BMP384    */
  BMP384_ERR_TIMEOUT,     /*!< Conversion did not finish in the expected time*/
  BMP384_ERR_CONFIG,      /*!< Sensor rejected the settings we wrote         */
  BMP384_ERR_PARAM        /*!< A NULL pointer or bad argument was passed in  */
} BMP384_Status_t;

/**
  * Oversampling settings, chosen independently for pressure and temperature.
  *
  * Oversampling means the chip takes several internal samples and averages
  * them. Averaging N samples cuts random noise by roughly sqrt(N), so higher
  * settings give a quieter reading - but each doubling also doubles the
  * conversion time and the energy spent on it. It is a straight three-way
  * trade between noise, speed and power.
  *
  * Temperature rarely needs oversampling: it moves slowly, and it only feeds
  * the pressure correction, so x1 is normally plenty.
  */
typedef enum
{
  BMP384_OSR_X1  = 0x00U,   /*!< No averaging - fastest, noisiest            */
  BMP384_OSR_X2  = 0x01U,
  BMP384_OSR_X4  = 0x02U,
  BMP384_OSR_X8  = 0x03U,   /*!< Driver default for pressure                 */
  BMP384_OSR_X16 = 0x04U,
  BMP384_OSR_X32 = 0x05U    /*!< Quietest - but ~130 ms per conversion       */
} BMP384_Osr_t;

/**
  * IIR (infinite impulse response) filter coefficient.
  *
  * This is a low-pass filter inside the chip that smooths each new reading
  * against the previous ones, which helps against short-lived disturbances
  * like a door slamming or wind gusting past the vent hole.
  *
  * It is only useful when readings arrive close together, because it works on
  * sample history with no notion of elapsed time. Sampling in forced mode
  * every 500 ms, as we do, the "history" is half a second stale and smoothing
  * against it would just add lag - so we leave the filter off.
  */
typedef enum
{
  BMP384_FILTER_OFF   = 0x00U,  /*!< Bypassed - correct for slow forced mode */
  BMP384_FILTER_C1    = 0x01U,
  BMP384_FILTER_C3    = 0x02U,
  BMP384_FILTER_C7    = 0x03U,
  BMP384_FILTER_C15   = 0x04U,
  BMP384_FILTER_C31   = 0x05U,
  BMP384_FILTER_C63   = 0x06U,
  BMP384_FILTER_C127  = 0x07U   /*!< Heaviest smoothing, most lag            */
} BMP384_Filter_t;

/** Sensor configuration. Fill with BMP384_GetDefaultConfig() and adjust. */
typedef struct
{
  BMP384_Osr_t    osr_pressure;     /*!< Pressure oversampling               */
  BMP384_Osr_t    osr_temperature;  /*!< Temperature oversampling            */
  BMP384_Filter_t filter;           /*!< IIR filter coefficient              */
} BMP384_Config_t;

/**
  * The factory trimming parameters, converted to floating point.
  *
  * These are this individual chip's correction coefficients, read out of its
  * ROM at start-up. They are stored there as small integers with an implied
  * scale; BMP384_ReadCalibration() applies that scale once so the per-reading
  * maths stays simple. You never need to look at or interpret these yourself.
  */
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
  double t_lin;                     /*!< Linearised temperature from the most
                                         recent sample. The pressure maths
                                         needs it, so we cache it here rather
                                         than recomputing it.                */
} BMP384_Calib_t;

/** Where a measurement has got to. Internal to the driver. */
typedef enum
{
  BMP384_STATE_IDLE = 0,      /*!< Nothing in flight                         */
  BMP384_STATE_CONVERTING     /*!< Conversion started, awaiting the result   */
} BMP384_State_t;

/** What BMP384_Process() did on this call. */
typedef enum
{
  BMP384_IDLE = 0,        /*!< No measurement running; nothing to do         */
  BMP384_BUSY,            /*!< Conversion still in progress                  */
  BMP384_SAMPLE_READY,    /*!< A new reading was written to the out-param    */
  BMP384_SAMPLE_FAILED    /*!< Reading abandoned; handle->last_status says why */
} BMP384_Result_t;

/**
  * Driver handle - one per physical sensor.
  *
  * This is the "object" that represents a sensor: which bus it is on, which
  * address it answers to, and its personal calibration data. If you ever fit a
  * second BMP384, you declare a second handle and pass that instead; nothing
  * in this driver uses global state.
  *
  * Treat these fields as read-only from outside the driver.
  */
typedef struct
{
  I2C_HandleTypeDef *hi2c;          /*!< I2C bus the sensor is attached to   */
  uint8_t            addr;          /*!< 7-bit device address                */
  uint8_t            chip_id;       /*!< CHIP_ID as read back at init. Kept
                                         so a mismatch can be inspected in a
                                         debugger rather than just guessed.  */
  uint32_t           conv_time_ms;  /*!< How long a conversion takes with the
                                         settings in use, worst case         */
  BMP384_Config_t    config;        /*!< Configuration currently in effect   */
  BMP384_Calib_t     calib;         /*!< Factory trimming parameters         */

  /* Non-blocking measurement state - see BMP384_Start()/BMP384_Process(). */
  BMP384_State_t     state;
  uint32_t           ready_at;      /*!< Tick the conversion should be done  */
  uint32_t           expire_at;     /*!< Tick we stop waiting for it         */
  BMP384_Status_t    last_status;   /*!< Why the last attempt failed         */
} BMP384_HandleTypeDef;

/** One compensated measurement, in real-world units. */
typedef struct
{
  float temperature_c;              /*!< Temperature in degrees Celsius      */
  float pressure_pa;                /*!< Pressure in Pascal. Divide by 100
                                         for hPa, the unit weather reports
                                         use; sea level is around 101325 Pa. */
} BMP384_Data_t;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  Fill @p config with the driver defaults: pressure x8, temperature
  *         x1, IIR filter bypassed. Suited to low-rate forced-mode sampling.
  * @note   Start from this rather than zero-filling the struct yourself, so
  *         that fields added to BMP384_Config_t later still get sane values.
  */
void BMP384_GetDefaultConfig(BMP384_Config_t *config);

/**
  * @brief  Bring the sensor up: verify its identity, reset it, read its
  *         factory calibration and apply the default configuration.
  * @param  handle  Handle to initialise. May be uninitialised memory on entry.
  * @param  hi2c    I2C peripheral handle. MX_I2C4_Init() (or equivalent) must
  *                 already have run - this driver does not configure the bus.
  * @param  addr    7-bit device address, e.g. BMP384_I2C_ADDR_SECONDARY.
  * @retval BMP384_OK, or the first error encountered.
  * @note   Call once at start-up, before any other function in this file.
  */
BMP384_Status_t BMP384_Init(BMP384_HandleTypeDef *handle,
                            I2C_HandleTypeDef *hi2c,
                            uint8_t addr);

/**
  * @brief  Apply a new oversampling / filter configuration.
  * @note   Puts the sensor into sleep mode first, because that is the only
  *         mode in which it accepts configuration writes.
  */
BMP384_Status_t BMP384_SetConfig(BMP384_HandleTypeDef *handle,
                                 const BMP384_Config_t *config);

/**
  * @brief  Issue a soft reset, returning the sensor to its power-on state, and
  *         wait for it to come back.
  * @note   BMP384_Init() already does this. You only need it directly if you
  *         want to recover a sensor that has stopped responding sensibly.
  */
BMP384_Status_t BMP384_SoftReset(BMP384_HandleTypeDef *handle);

/**
  * @brief  Start a single conversion in forced mode.
  * @note   Returns immediately, as soon as the command byte has gone out - the
  *         result is NOT ready yet. The sensor needs roughly
  *         BMP384_GetConversionTimeMs() milliseconds. Because it returns
  *         promptly this is the one call that is safe from an ISR.
  */
BMP384_Status_t BMP384_TriggerMeasurement(BMP384_HandleTypeDef *handle);

/**
  * @brief  Ask whether the conversion has finished.
  * @param  ready  Set true only when BOTH pressure and temperature results are
  *                available. Set false on any error.
  */
BMP384_Status_t BMP384_IsDataReady(BMP384_HandleTypeDef *handle, bool *ready);

/**
  * @brief  Read the raw result registers and convert them to real units.
  * @note   Reading the data registers clears the data-ready flags, so call
  *         this once per conversion.
  */
BMP384_Status_t BMP384_ReadData(BMP384_HandleTypeDef *handle,
                                BMP384_Data_t *data);

/**
  * @brief  Trigger a conversion, wait for it, and read the result: the whole
  *         job in one call.
  * @note   BLOCKS for roughly the conversion time (~20 ms at default
  *         settings). Call from main-loop or task context, never from an ISR.
  */
BMP384_Status_t BMP384_Measure(BMP384_HandleTypeDef *handle,
                               BMP384_Data_t *data);

/**
  * @brief  Worst-case conversion time in milliseconds for the active
  *         configuration. Grows as you raise the oversampling settings.
  */
uint32_t BMP384_GetConversionTimeMs(const BMP384_HandleTypeDef *handle);

/* --- Non-blocking measurement ---------------------------------------------
 *
 * The pair below does the same job as BMP384_Measure() without ever waiting.
 * Call Start() when you want a reading, then Process() every pass of your main
 * loop until it returns something other than BMP384_BUSY:
 *
 *   if (tick_arrived) { BMP384_Start(&bmp); }
 *
 *   switch (BMP384_Process(&bmp, &data))
 *   {
 *     case BMP384_SAMPLE_READY:  use(&data);              break;
 *     case BMP384_SAMPLE_FAILED: report(bmp.last_status); break;
 *     default:                                            break;
 *   }
 *
 * Process() performs at most one short I2C transaction per call. It waits out
 * the conversion using conv_time_ms rather than polling the data-ready flag,
 * so the bus stays idle in between instead of being hammered for the whole
 * conversion the way BMP384_Measure() does.
 */

/**
  * @brief  Begin a measurement and arm its deadlines.
  * @retval BMP384_OK, or the error that stopped it starting. Calling this
  *         while a conversion is already running restarts it.
  */
BMP384_Status_t BMP384_Start(BMP384_HandleTypeDef *handle);

/**
  * @brief  Advance the measurement by one step, without blocking.
  * @param  data  Written only when BMP384_SAMPLE_READY is returned; left
  *               untouched otherwise, so a failed reading never replaces good
  *               data with invented data.
  */
BMP384_Result_t BMP384_Process(BMP384_HandleTypeDef *handle,
                               BMP384_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif /* __BMP384_H */
