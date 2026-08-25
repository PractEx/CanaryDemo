/**
  ******************************************************************************
  * @file    test_gnss.c
  * @brief   Unit tests for the NMEA parser.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  ******************************************************************************
  *
  * No fake HAL needed here - gnss.c has no hardware dependency at all, so
  * these link against the real driver directly.
  *
  * Sentence parsing is the kind of code that looks obviously correct and then
  * fails on real data: empty fields, varying talker IDs, truncated lines,
  * corrupted bytes. Every one of those is trivial to reproduce here and
  * miserable to reproduce with an antenna on a windowsill.
  ******************************************************************************
  */

#include "test_framework.h"
#include "gnss.h"

#include <string.h>

/** @brief Push a whole string through the parser, byte by byte. */
static GNSS_Result_t feed(GNSS_HandleTypeDef *h, const char *text)
{
  GNSS_Result_t result = GNSS_NONE;

  for (const char *p = text; *p != '\0'; p++)
  {
    GNSS_Result_t r = GNSS_FeedByte(h, *p);
    if (r != GNSS_NONE)
    {
      result = r;
    }
  }

  return result;
}

/* Real sentences, with checksums that are actually correct. */
#define RMC_VALID \
  "$GNRMC,123519.00,A,4807.038,N,01131.000,E,0.0,0.0,230394,,,A*40\r\n"
#define GGA_VALID \
  "$GNGGA,123519.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*77\r\n"

/* ------------------------------------------------------------------------- */
/* Checksum                                                                  */
/* ------------------------------------------------------------------------- */

TEST(checksum_is_xor_between_delimiters)
{
  /* XOR of "A" is 0x41; the delimiters themselves are excluded. */
  ASSERT_EQ_HEX(0x41U, GNSS_Checksum("$A*00"));

  /* 'A' ^ 'B' = 0x41 ^ 0x42 = 0x03 */
  ASSERT_EQ_HEX(0x03U, GNSS_Checksum("$AB*00"));
}

TEST(checksum_tolerates_missing_delimiters)
{
  ASSERT_EQ_HEX(0x41U, GNSS_Checksum("A"));
  ASSERT_EQ_HEX(0U, GNSS_Checksum(NULL));
}

/* ------------------------------------------------------------------------- */
/* Sentence assembly                                                         */
/* ------------------------------------------------------------------------- */

TEST(assembles_a_complete_sentence)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);
  ASSERT_EQ_INT(GNSS_SENTENCE_READY, feed(&g, RMC_VALID));

  /* The stored sentence excludes the CR/LF but keeps everything else. */
  ASSERT_TRUE(strncmp(g.sentence, "$GNRMC,123519.00,A", 18) == 0);
  ASSERT_EQ_INT(1U, g.sentences_ok);
  ASSERT_EQ_INT(0U, g.sentences_bad);
}

TEST(rejects_a_corrupted_sentence)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);

  /* One character changed - the stated checksum no longer matches. */
  ASSERT_EQ_INT(GNSS_BAD_CHECKSUM, feed(&g,
    "$GNRMC,123519.00,A,4807.038,N,01131.000,E,0.0,0.0,230395,,,A*40\r\n"));

  ASSERT_EQ_INT(0U, g.sentences_ok);
  ASSERT_EQ_INT(1U, g.sentences_bad);
}

TEST(rejects_a_sentence_with_no_checksum)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);
  ASSERT_EQ_INT(GNSS_BAD_CHECKSUM, feed(&g, "$GNRMC,123519.00,A\r\n"));
}

TEST(resynchronises_after_line_noise)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);

  /*
   * A burst of garbage followed immediately by a good sentence, with no
   * terminator in between. Because the start delimiter restarts assembly,
   * the good sentence still arrives intact - the noise costs one sentence,
   * not the whole stream.
   */
  ASSERT_EQ_INT(GNSS_SENTENCE_READY,
                feed(&g, "~garbage$GNRM" RMC_VALID));
  ASSERT_TRUE(strncmp(g.sentence, "$GNRMC", 6) == 0);
}

TEST(discards_an_oversized_sentence)
{
  GNSS_HandleTypeDef g;
  char monster[GNSS_SENTENCE_MAX + 32];

  GNSS_Init(&g);

  memset(monster, 'A', sizeof(monster) - 1);
  monster[0] = '$';
  monster[sizeof(monster) - 1] = '\0';

  ASSERT_EQ_INT(GNSS_OVERRUN, feed(&g, monster));
  ASSERT_EQ_INT(1U, g.sentences_bad);

  /* And the parser must still work afterwards rather than staying jammed. */
  ASSERT_EQ_INT(GNSS_SENTENCE_READY, feed(&g, RMC_VALID));
}

TEST(ignores_bytes_before_the_first_sentence)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);

  /* Powering up mid-stream lands you in the middle of a sentence. */
  ASSERT_EQ_INT(GNSS_NONE, feed(&g, "038,N,01131.000,E*7C\r\n"));
  ASSERT_EQ_INT(0U, g.sentences_bad);
}

/* ------------------------------------------------------------------------- */
/* Field parsing                                                             */
/* ------------------------------------------------------------------------- */

TEST(parses_time_and_status_from_rmc)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);
  feed(&g, RMC_VALID);
  ASSERT_TRUE(GNSS_ParseSentence(&g));

  ASSERT_EQ_INT(12, g.fix.hours);
  ASSERT_EQ_INT(35, g.fix.minutes);
  ASSERT_EQ_INT(19, g.fix.seconds);
  ASSERT_EQ_INT(0, g.fix.milliseconds);
  ASSERT_TRUE(g.fix.time_valid);
  ASSERT_EQ_INT(1U, g.fix.rmc_count);
}

TEST(parses_quality_and_satellites_from_gga)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);
  feed(&g, GGA_VALID);
  ASSERT_TRUE(GNSS_ParseSentence(&g));

  ASSERT_EQ_INT(1, g.fix.fix_quality);
  ASSERT_EQ_INT(8, g.fix.satellites);
  ASSERT_EQ_INT(1U, g.fix.gga_count);
}

TEST(parses_fractional_seconds)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);
  feed(&g, "$GNRMC,123519.25,A,,,,,,,230394,,,A*7E\r\n");
  ASSERT_TRUE(GNSS_ParseSentence(&g));

  /* ".25" is 250 ms, not 25 - the field is left-aligned tenths, not a
     two-digit count of milliseconds. */
  ASSERT_EQ_INT(250, g.fix.milliseconds);
}

TEST(accepts_any_talker_id)
{
  GNSS_HandleTypeDef g;

  /*
   * The talker ID changes with which constellations contributed - GP for GPS
   * alone, GN for a combined solution, GL, GA and so on. A parser keyed to
   * "$GPRMC" works on the bench and then quietly stops the first time the
   * receiver sees Galileo.
   */
  GNSS_Init(&g);
  feed(&g, "$GPRMC,010203.00,A,,,,,,,230394,,,A*6A\r\n");
  ASSERT_TRUE(GNSS_ParseSentence(&g));
  ASSERT_EQ_INT(1, g.fix.hours);

  GNSS_Init(&g);
  feed(&g, "$GLRMC,040506.00,A,,,,,,,230394,,,A*71\r\n");
  ASSERT_TRUE(GNSS_ParseSentence(&g));
  ASSERT_EQ_INT(4, g.fix.hours);
}

TEST(handles_empty_fields)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);

  /* No fix yet: time and status present, everything else empty. This is what
     the module actually emits while it is still searching. */
  feed(&g, "$GNGGA,,,,,,0,00,99.99,,,,,,*56\r\n");
  ASSERT_TRUE(GNSS_ParseSentence(&g));

  ASSERT_EQ_INT(0, g.fix.fix_quality);
  ASSERT_EQ_INT(0, g.fix.satellites);
}

TEST(ignores_sentences_it_does_not_understand)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);
  feed(&g, "$GNGSV,3,1,11,01,05,040,20,03,25,120,30*63\r\n");

  /* Returns false, and must not corrupt anything it did understand earlier. */
  ASSERT_FALSE(GNSS_ParseSentence(&g));
  ASSERT_EQ_INT(0U, g.fix.rmc_count);
  ASSERT_EQ_INT(0U, g.fix.gga_count);
}

/* ------------------------------------------------------------------------- */
/* PPS trustworthiness                                                       */
/* ------------------------------------------------------------------------- */

TEST(pps_is_not_disciplined_without_a_fix)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);
  ASSERT_FALSE(GNSS_PpsIsDisciplined(&g));

  /* Status 'V' - receiver is emitting pulses but has no valid solution, so
     the edges are not traceable to GNSS time. */
  feed(&g, "$GNRMC,123519.00,V,,,,,,,230394,,,N*61\r\n");
  GNSS_ParseSentence(&g);
  ASSERT_FALSE(GNSS_PpsIsDisciplined(&g));
}

TEST(pps_is_disciplined_with_a_full_fix)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);

  feed(&g, RMC_VALID);
  GNSS_ParseSentence(&g);
  feed(&g, GGA_VALID);
  GNSS_ParseSentence(&g);

  ASSERT_TRUE(GNSS_PpsIsDisciplined(&g));
}

TEST(pps_requires_satellites_not_just_a_valid_flag)
{
  GNSS_HandleTypeDef g;

  GNSS_Init(&g);

  /* RMC says valid, but GGA reports no satellites used. RMC status can lag
     reality briefly after the receiver loses lock, so both are required. */
  feed(&g, RMC_VALID);
  GNSS_ParseSentence(&g);
  feed(&g, "$GNGGA,123519.00,,,,,0,00,99.99,,,,,,*75\r\n");
  GNSS_ParseSentence(&g);

  ASSERT_FALSE(GNSS_PpsIsDisciplined(&g));
}

TEST(functions_reject_null_arguments)
{
  ASSERT_EQ_INT(GNSS_NONE, GNSS_FeedByte(NULL, 'A'));
  ASSERT_FALSE(GNSS_ParseSentence(NULL));
  ASSERT_FALSE(GNSS_PpsIsDisciplined(NULL));
  GNSS_Init(NULL);   /* Must not dereference it. */
}

/* ------------------------------------------------------------------------- */

int main(void)
{
  TEST_SUITE_BEGIN("GNSS NMEA parser");

  RUN_TEST(checksum_is_xor_between_delimiters);
  RUN_TEST(checksum_tolerates_missing_delimiters);

  RUN_TEST(assembles_a_complete_sentence);
  RUN_TEST(rejects_a_corrupted_sentence);
  RUN_TEST(rejects_a_sentence_with_no_checksum);
  RUN_TEST(resynchronises_after_line_noise);
  RUN_TEST(discards_an_oversized_sentence);
  RUN_TEST(ignores_bytes_before_the_first_sentence);

  RUN_TEST(parses_time_and_status_from_rmc);
  RUN_TEST(parses_quality_and_satellites_from_gga);
  RUN_TEST(parses_fractional_seconds);
  RUN_TEST(accepts_any_talker_id);
  RUN_TEST(handles_empty_fields);
  RUN_TEST(ignores_sentences_it_does_not_understand);

  RUN_TEST(pps_is_not_disciplined_without_a_fix);
  RUN_TEST(pps_is_disciplined_with_a_full_fix);
  RUN_TEST(pps_requires_satellites_not_just_a_valid_flag);
  RUN_TEST(functions_reject_null_arguments);

  return TEST_SUITE_END();
}
