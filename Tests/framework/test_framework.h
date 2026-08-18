/**
  ******************************************************************************
  * @file    test_framework.h
  * @brief   A very small unit-test framework: assertions plus a runner.
  ******************************************************************************
  *
  * SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
  * SPDX-License-Identifier: Apache-2.0
  *
  ******************************************************************************
  *
  * WHY HAND-ROLLED RATHER THAN UNITY / CMOCKA / GOOGLETEST
  * -------------------------------------------------------
  * Because at this size the whole framework is the eighty lines below, and
  * that is cheaper than a vendored dependency: nothing to download, nothing to
  * keep updated, nothing to add to NOTICE, and no build-system negotiation.
  * If the suite ever outgrows this - parameterised tests, fixtures, mocking a
  * function's call order - swap in Unity and delete this file. Until then, the
  * dependency would cost more than it pays for.
  *
  * HOW TO USE IT
  * -------------
  *   TEST(my_thing_works)
  *   {
  *     ASSERT_EQ_INT(4, 2 + 2);
  *   }
  *
  *   int main(void)
  *   {
  *     TEST_SUITE_BEGIN("my suite");
  *     RUN_TEST(my_thing_works);
  *     return TEST_SUITE_END();
  *   }
  *
  * A failing assertion prints the file, line, expected and actual values, then
  * abandons that test and moves on to the next - so one broken thing does not
  * hide the results of everything after it. The process exit code is 0 only if
  * every test passed, which is what makes it usable from a script or CI.
  ******************************************************************************
  */

#ifndef __TEST_FRAMEWORK_H
#define __TEST_FRAMEWORK_H

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Suite-wide counters. 'static' in a header is fine here because exactly one
   translation unit per test binary includes it. */
static int  tf_tests_run;
static int  tf_tests_failed;
static int  tf_current_failed;
static const char *tf_suite_name;

#define TEST(name) static void name(void)

#define TEST_SUITE_BEGIN(name)                                                 \
  do {                                                                         \
    tf_suite_name = (name);                                                     \
    tf_tests_run = 0;                                                           \
    tf_tests_failed = 0;                                                        \
    printf("\n=== %s ===\n", tf_suite_name);                                    \
  } while (0)

/**
  * Run one test. tf_current_failed is reset first so each test is judged on
  * its own assertions, then checked afterwards to tally the result.
  */
#define RUN_TEST(fn)                                                           \
  do {                                                                         \
    tf_current_failed = 0;                                                      \
    tf_tests_run++;                                                             \
    fn();                                                                       \
    if (tf_current_failed == 0) {                                               \
      printf("  PASS  %s\n", #fn);                                              \
    } else {                                                                    \
      tf_tests_failed++;                                                        \
      printf("  FAIL  %s\n", #fn);                                              \
    }                                                                           \
  } while (0)

/** Print the summary and produce the process exit code. */
#define TEST_SUITE_END()                                                       \
  (printf("--- %s: %d run, %d failed ---\n",                                    \
          tf_suite_name, tf_tests_run, tf_tests_failed),                        \
   (tf_tests_failed == 0) ? 0 : 1)

/*
 * The assertions.
 *
 * Each one uses 'return' on failure, which is why they only work directly
 * inside a TEST() function - that is the trade for keeping this so small.
 */

#define ASSERT_TRUE(cond)                                                      \
  do {                                                                         \
    if (!(cond)) {                                                              \
      printf("    %s:%d: expected true: %s\n", __FILE__, __LINE__, #cond);      \
      tf_current_failed++;                                                      \
      return;                                                                   \
    }                                                                           \
  } while (0)

#define ASSERT_FALSE(cond)                                                     \
  do {                                                                         \
    if ((cond)) {                                                               \
      printf("    %s:%d: expected false: %s\n", __FILE__, __LINE__, #cond);     \
      tf_current_failed++;                                                      \
      return;                                                                   \
    }                                                                           \
  } while (0)

#define ASSERT_EQ_INT(expected, actual)                                        \
  do {                                                                         \
    long _e = (long)(expected);                                                 \
    long _a = (long)(actual);                                                   \
    if (_e != _a) {                                                             \
      printf("    %s:%d: %s\n      expected: %ld\n      actual:   %ld\n",       \
             __FILE__, __LINE__, #actual, _e, _a);                              \
      tf_current_failed++;                                                      \
      return;                                                                   \
    }                                                                           \
  } while (0)

/** Same as ASSERT_EQ_INT but prints in hex - easier to read for registers. */
#define ASSERT_EQ_HEX(expected, actual)                                        \
  do {                                                                         \
    unsigned long _e = (unsigned long)(expected);                               \
    unsigned long _a = (unsigned long)(actual);                                 \
    if (_e != _a) {                                                             \
      printf("    %s:%d: %s\n      expected: 0x%04lX\n      actual:   0x%04lX\n",\
             __FILE__, __LINE__, #actual, _e, _a);                              \
      tf_current_failed++;                                                      \
      return;                                                                   \
    }                                                                           \
  } while (0)

/**
  * Floating-point comparison with an explicit tolerance.
  *
  * Never compare floats with ==. Almost no decimal value is exactly
  * representable in binary, so results that are mathematically equal routinely
  * differ in the last bit. Always ask "close enough?" and say how close.
  */
#define ASSERT_NEAR(expected, actual, tolerance)                               \
  do {                                                                         \
    double _e = (double)(expected);                                             \
    double _a = (double)(actual);                                               \
    double _t = (double)(tolerance);                                            \
    if (fabs(_e - _a) > _t) {                                                   \
      printf("    %s:%d: %s\n      expected: %.6f (+/- %.6f)\n"                 \
             "      actual:   %.6f\n",                                          \
             __FILE__, __LINE__, #actual, _e, _t, _a);                          \
      tf_current_failed++;                                                      \
      return;                                                                   \
    }                                                                           \
  } while (0)

#endif /* __TEST_FRAMEWORK_H */
