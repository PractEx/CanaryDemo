/**
  ******************************************************************************
  * @file    gnss.c
  * @brief   NMEA 0183 sentence assembly and minimal parsing.
  *
  * Read the block comment in gnss.h first. No hardware dependency here by
  * design - this file is pure byte and string handling.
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
  */

#include "gnss.h"

#include <stddef.h>
#include <string.h>

/* Private helpers -----------------------------------------------------------*/

/** @brief Convert one hex digit, or 0xFF if it is not a hex digit. */
static uint8_t gnss_hex_digit(char c)
{
  if ((c >= '0') && (c <= '9')) { return (uint8_t)(c - '0'); }
  if ((c >= 'A') && (c <= 'F')) { return (uint8_t)(c - 'A' + 10); }
  if ((c >= 'a') && (c <= 'f')) { return (uint8_t)(c - 'a' + 10); }
  return 0xFFU;
}

/** @brief Parse an unsigned decimal from exactly @p digits characters. */
static uint32_t gnss_dec(const char *s, uint8_t digits)
{
  uint32_t value = 0U;

  for (uint8_t i = 0U; i < digits; i++)
  {
    if ((s[i] < '0') || (s[i] > '9'))
    {
      return 0U;
    }
    value = (value * 10U) + (uint32_t)(s[i] - '0');
  }

  return value;
}

/**
  * @brief  Point at comma-separated field @p index of @p sentence.
  *
  * Field 0 is the talker/type, field 1 the first value after it. Returns NULL
  * if the sentence has fewer fields than asked for.
  *
  * NMEA fields are frequently EMPTY - two adjacent commas is normal and means
  * "no data" - so every caller has to cope with a pointer that lands straight
  * on a comma.
  */
static const char *gnss_field(const char *sentence, uint8_t index)
{
  const char *p = sentence;
  uint8_t seen = 0U;

  if (index == 0U)
  {
    return p;
  }

  while (*p != '\0')
  {
    if (*p == ',')
    {
      seen++;
      if (seen == index)
      {
        return p + 1;
      }
    }
    else if (*p == '*')
    {
      break;   /* Checksum delimiter - no fields past here. */
    }
    else
    {
      /* ordinary character */
    }
    p++;
  }

  return NULL;
}

/** @brief True if the field at @p p is empty (immediately , or * or NUL). */
static bool gnss_field_empty(const char *p)
{
  return (p == NULL) || (*p == ',') || (*p == '*') || (*p == '\0');
}

/** @brief Parse an NMEA hhmmss.sss time field into the fix structure. */
static void gnss_parse_time(const char *p, GNSS_Fix_t *fix)
{
  if (gnss_field_empty(p))
  {
    return;
  }

  fix->hours   = (uint8_t)gnss_dec(p, 2U);
  fix->minutes = (uint8_t)gnss_dec(p + 2, 2U);
  fix->seconds = (uint8_t)gnss_dec(p + 4, 2U);

  /* Fractional seconds are optional and vary in length between receivers, so
     take at most three digits and pad if fewer are present. */
  fix->milliseconds = 0U;

  if (p[6] == '.')
  {
    uint16_t scale = 100U;

    for (uint8_t i = 7U; (i < 10U) && (p[i] >= '0') && (p[i] <= '9'); i++)
    {
      fix->milliseconds = (uint16_t)(fix->milliseconds +
                                     (uint16_t)((uint16_t)(p[i] - '0') * scale));
      scale = (uint16_t)(scale / 10U);
    }
  }
}

/* Exported functions --------------------------------------------------------*/

void GNSS_Init(GNSS_HandleTypeDef *handle)
{
  if (handle == NULL)
  {
    return;
  }

  memset(handle, 0, sizeof(*handle));
}

uint8_t GNSS_Checksum(const char *sentence)
{
  uint8_t sum = 0U;
  const char *p = sentence;

  if (p == NULL)
  {
    return 0U;
  }

  /* The checksum covers everything strictly between the start delimiter and
     the asterisk. */
  if (*p == '$')
  {
    p++;
  }

  while ((*p != '\0') && (*p != '*'))
  {
    sum ^= (uint8_t)(*p);
    p++;
  }

  return sum;
}

GNSS_Result_t GNSS_FeedByte(GNSS_HandleTypeDef *handle, char byte)
{
  char *star;
  uint8_t stated;

  if (handle == NULL)
  {
    return GNSS_NONE;
  }

  /*
   * The start delimiter always restarts the sentence, even mid-line.
   * Resynchronising on it rather than waiting for a terminator means a burst
   * of line noise costs one sentence, not every sentence after it.
   */
  if (byte == '$')
  {
    handle->length = 0U;
    handle->in_sentence = true;
    handle->buffer[handle->length] = byte;
    handle->length++;
    return GNSS_NONE;
  }

  if (!handle->in_sentence)
  {
    return GNSS_NONE;   /* Stray bytes before the first sentence. */
  }

  /* CR or LF ends the sentence. */
  if ((byte == '\r') || (byte == '\n'))
  {
    handle->in_sentence = false;

    if (handle->length == 0U)
    {
      return GNSS_NONE;
    }

    handle->buffer[handle->length] = '\0';

    /* Locate the asterisk and the two checksum digits that must follow it. */
    star = strchr(handle->buffer, '*');
    if ((star == NULL) ||
        (gnss_hex_digit(star[1]) == 0xFFU) ||
        (gnss_hex_digit(star[2]) == 0xFFU))
    {
      handle->sentences_bad++;
      handle->length = 0U;
      return GNSS_BAD_CHECKSUM;
    }

    stated = (uint8_t)((uint8_t)(gnss_hex_digit(star[1]) << 4) |
                       gnss_hex_digit(star[2]));

    if (stated != GNSS_Checksum(handle->buffer))
    {
      handle->sentences_bad++;
      handle->length = 0U;
      return GNSS_BAD_CHECKSUM;
    }

    memcpy(handle->sentence, handle->buffer, (size_t)handle->length + 1U);
    handle->sentences_ok++;
    handle->length = 0U;

    return GNSS_SENTENCE_READY;
  }

  /* Room for the byte plus a NUL terminator. */
  if (handle->length >= (uint16_t)(GNSS_SENTENCE_MAX - 1U))
  {
    handle->in_sentence = false;
    handle->length = 0U;
    handle->sentences_bad++;
    return GNSS_OVERRUN;
  }

  handle->buffer[handle->length] = byte;
  handle->length++;

  return GNSS_NONE;
}

bool GNSS_ParseSentence(GNSS_HandleTypeDef *handle)
{
  const char *type;
  const char *p;

  if (handle == NULL)
  {
    return false;
  }

  /*
   * Match on the last three characters of the type field rather than the whole
   * thing. The two-letter talker ID varies with which constellations produced
   * the fix - GP for GPS alone, GN when several are combined, GL, GA and so
   * on - so keying off "GPRMC" would silently stop working the moment the
   * receiver saw a Galileo satellite.
   */
  type = handle->sentence;
  if (strlen(type) < 6U)
  {
    return false;
  }
  type += 3;   /* Skip the delimiter and the two talker-ID characters. */

  if (strncmp(type, "RMC", 3) == 0)
  {
    /* Fields: 1 = time, 2 = status (A valid / V warning). */
    gnss_parse_time(gnss_field(handle->sentence, 1U), &handle->fix);

    p = gnss_field(handle->sentence, 2U);
    handle->fix.time_valid = (!gnss_field_empty(p)) && (*p == 'A');

    handle->fix.rmc_count++;
    return true;
  }

  if (strncmp(type, "GGA", 3) == 0)
  {
    /* Fields: 1 = time, 6 = fix quality, 7 = satellites used. */
    gnss_parse_time(gnss_field(handle->sentence, 1U), &handle->fix);

    p = gnss_field(handle->sentence, 6U);
    handle->fix.fix_quality = gnss_field_empty(p)
                                ? 0U
                                : (uint8_t)gnss_dec(p, 1U);

    p = gnss_field(handle->sentence, 7U);
    handle->fix.satellites = gnss_field_empty(p)
                               ? 0U
                               : (uint8_t)gnss_dec(p, 2U);

    handle->fix.gga_count++;
    return true;
  }

  return false;
}

bool GNSS_PpsIsDisciplined(const GNSS_HandleTypeDef *handle)
{
  if (handle == NULL)
  {
    return false;
  }

  /*
   * All three conditions matter. RMC status can stay valid briefly after the
   * receiver loses satellites, and a satellite count on its own says nothing
   * about whether a time solution was actually computed.
   */
  return handle->fix.time_valid &&
         (handle->fix.fix_quality != (uint8_t)GNSS_FIX_NONE) &&
         (handle->fix.satellites > 0U);
}
