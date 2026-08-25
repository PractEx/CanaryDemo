/**
  ******************************************************************************
  * @file    gnss.h
  * @brief   NMEA 0183 sentence assembly and minimal parsing, for the u-blox
  *          MAX-M10 GNSS module.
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
  *
  * The module streams NMEA sentences continuously over its UART:
  *
  *     $GNRMC,123519.00,A,4807.038,N,01131.000,E,0.0,0.0,230394,,,A*63<CR><LF>
  *     $GNGGA,123519.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,,,,*47<CR><LF>
  *
  * Feed received bytes in one at a time with GNSS_FeedByte(). It assembles
  * whole sentences and verifies the checksum, so the rest of the application
  * never sees a torn or corrupted line.
  *
  * WHY THIS MATTERS FOR THE PPS
  * ----------------------------
  * The pulse on PA0 is only as good as the module's fix. A receiver that is
  * still searching, or running on its internal oscillator after losing
  * satellites, still emits pulses - they are just no longer disciplined to
  * GNSS time. So the RMC status flag and the GGA satellite count are not
  * decoration: they are what tells you whether the last PPS edge was worth
  * anything.
  *
  * There is deliberately NO hardware dependency in this file. It takes bytes
  * and returns parsed values, which means the whole thing runs and is tested
  * on a PC - see Tests/test_gnss.c.
  ******************************************************************************
  */

#ifndef __GNSS_H
#define __GNSS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* Longest legal NMEA sentence is 82 chars including $ and CRLF. The buffer
   holds the sentence plus a terminator, with a little room to spare. */
#define GNSS_SENTENCE_MAX   96

/** What GNSS_FeedByte() concluded about the byte just given to it. */
typedef enum
{
  GNSS_NONE = 0,        /*!< Mid-sentence; nothing to do yet                 */
  GNSS_SENTENCE_READY,  /*!< A complete, checksum-valid sentence is available */
  GNSS_BAD_CHECKSUM,    /*!< Sentence completed but was corrupted in transit  */
  GNSS_OVERRUN          /*!< Sentence exceeded the buffer and was discarded   */
} GNSS_Result_t;

/** Fix quality, from the GGA sentence's field 6. */
typedef enum
{
  GNSS_FIX_NONE = 0,    /*!< No fix - PPS is NOT disciplined                 */
  GNSS_FIX_GPS  = 1,    /*!< Standard positioning                            */
  GNSS_FIX_DGPS = 2     /*!< Differential; higher values are RTK etc.        */
} GNSS_FixQuality_t;

/** Everything we currently extract from the stream. */
typedef struct
{
  bool     time_valid;      /*!< RMC status field was 'A' (not 'V')          */
  uint8_t  hours;           /*!< UTC, from RMC/GGA field 1                   */
  uint8_t  minutes;
  uint8_t  seconds;
  uint16_t milliseconds;

  uint8_t  fix_quality;     /*!< GGA field 6; see GNSS_FixQuality_t          */
  uint8_t  satellites;      /*!< GGA field 7 - satellites used in the fix    */

  uint32_t rmc_count;       /*!< RMC sentences parsed since boot             */
  uint32_t gga_count;       /*!< GGA sentences parsed since boot             */
} GNSS_Fix_t;

/** Parser state. One per module; treat the fields as read-only. */
typedef struct
{
  char     sentence[GNSS_SENTENCE_MAX];  /*!< Last complete sentence, NUL-terminated */
  char     buffer[GNSS_SENTENCE_MAX];    /*!< Sentence being assembled       */
  uint16_t length;                       /*!< Bytes in buffer                */
  bool     in_sentence;                  /*!< Seen '$', not yet seen the end */

  GNSS_Fix_t fix;                        /*!< Latest parsed values           */

  uint32_t sentences_ok;                 /*!< Checksum-valid sentences       */
  uint32_t sentences_bad;                /*!< Checksum failures + overruns   */
} GNSS_HandleTypeDef;

/**
  * @brief  Reset the parser. Call once before feeding any bytes.
  */
void GNSS_Init(GNSS_HandleTypeDef *handle);

/**
  * @brief  Feed one received byte.
  * @retval GNSS_SENTENCE_READY when handle->sentence holds a complete,
  *         checksum-verified sentence. Anything else means keep feeding.
  * @note   Safe to call from a UART interrupt: it does no I/O and no
  *         allocation, and touches only this handle.
  */
GNSS_Result_t GNSS_FeedByte(GNSS_HandleTypeDef *handle, char byte);

/**
  * @brief  Parse the sentence currently in handle->sentence into handle->fix.
  *
  * Recognises RMC and GGA and ignores everything else, so it can be handed
  * every sentence the module emits without filtering first.
  *
  * @retval true if the sentence was one we understand and fix was updated.
  */
bool GNSS_ParseSentence(GNSS_HandleTypeDef *handle);

/**
  * @brief  Compute the NMEA checksum of @p sentence: XOR of every byte
  *         between '$' and '*'.
  * @note   Exposed for testing; GNSS_FeedByte() applies it automatically.
  */
uint8_t GNSS_Checksum(const char *sentence);

/**
  * @brief  Whether the receiver currently has a fix good enough to trust the
  *         PPS edge. True means time_valid and at least one satellite used.
  */
bool GNSS_PpsIsDisciplined(const GNSS_HandleTypeDef *handle);

#ifdef __cplusplus
}
#endif

#endif /* __GNSS_H */
