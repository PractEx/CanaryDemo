# ==============================================================================
# Host unit tests for the CanaryDemo sensor drivers.
#
# SPDX-FileCopyrightText: Copyright (c) 2026 Rick LaFay
# SPDX-License-Identifier: Apache-2.0
# ==============================================================================
#
# These tests build with the HOST compiler and run on your PC - they never go
# near the STM32. That is the point: a test you can run in half a second,
# hundreds of times a day, catches logic mistakes long before a board and a
# debugger get involved.
#
#   make          build the test binaries
#   make test     build and run them all (this is the one you want)
#   make clean    remove build output
#
# On Windows, run this from WSL, where gcc and make are available:
#
#   wsl make -C Tests test
#
# The trick that makes it work is the include order in CFLAGS below: fakes/
# comes first, so #include "stm32h5xx_hal.h" in a driver resolves to our stub
# instead of ST's real header. The driver sources are compiled unmodified.
# ==============================================================================

CC      ?= cc
CFLAGS  := -std=c11 -Wall -Wextra -Werror -g -O1

# Treat float truncation and sign mistakes as errors. These are precisely the
# categories of bug the drivers are most exposed to, so the compiler is asked
# to be as unforgiving as the tests are.
CFLAGS  += -Wconversion -Wsign-conversion -Wshadow -Wpointer-arith

# Include order matters - see the note above.
CFLAGS  += -Ifakes -Iframework
CFLAGS  += -I../Drivers/BMP384/Inc -I../Drivers/TMP117/Inc -I../Drivers/GNSS/Inc

LDLIBS  := -lm

BUILD   := build

# Sources shared by every test binary.
COMMON  := fakes/fake_hal.c

TESTS   := $(BUILD)/test_bmp384 $(BUILD)/test_tmp117 $(BUILD)/test_gnss

.PHONY: all test clean
all: $(TESTS)

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_bmp384: test_bmp384.c $(COMMON) ../Drivers/BMP384/Src/bmp384.c | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

$(BUILD)/test_tmp117: test_tmp117.c $(COMMON) ../Drivers/TMP117/Src/tmp117.c | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

# No fake HAL needed - gnss.c has no hardware dependency at all.
$(BUILD)/test_gnss: test_gnss.c ../Drivers/GNSS/Src/gnss.c | $(BUILD)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

# Run every suite. The '|| exit 1' matters: without it make would report
# success even though a suite failed, and a test suite that cannot fail the
# build is decoration rather than a safety net.
test: $(TESTS)
	@fail=0; \
	for t in $(TESTS); do \
	  ./$$t || fail=1; \
	done; \
	echo; \
	if [ $$fail -eq 0 ]; then \
	  echo "ALL SUITES PASSED"; \
	else \
	  echo "SUITE FAILURES"; \
	fi; \
	exit $$fail

clean:
	rm -rf $(BUILD)
