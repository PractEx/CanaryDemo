# Host unit tests

Tests for the sensor drivers in [`Drivers/`](../Drivers). They build with a
**host** compiler and run on your PC — no board, no debugger, no sensors.

## Running them

The Windows toolchain here (STM32CubeCLT) ships an ARM cross-compiler but no
host compiler, so run these from WSL, which has `gcc` and `make`:

```sh
wsl make -C Tests test
```

Or from inside a WSL shell:

```sh
cd /mnt/c/Src/CanaryDemo/Tests
make test
```

Expected output ends with `ALL SUITES PASSED`. The exit code is non-zero if any
test fails, so this drops straight into a git hook or CI job.

`make clean` removes `Tests/build/`.

## How it works

The drivers `#include "stm32h5xx_hal.h"`. The test build puts
[`fakes/`](fakes/) first on the include path, so they get
[a stub header](fakes/stm32h5xx_hal.h) instead of ST's — and behind it, a
[simulated I2C bus](fakes/fake_i2c.h) whose "sensors" are register arrays the
tests fill in.

The driver sources are compiled **unmodified**. There are no `#ifdef TESTING`
branches and no test-only code paths in the firmware; the technique is a
build-time seam, not an intrusion into the driver. The one thing to keep in
mind is that a driver using a new HAL function will fail to link until that
function is added to the fake — which is the reminder you want, not an
obstacle.

Simulated time is part of the fake too: `HAL_Delay()` just advances a counter,
so a suite that exercises resets, 125 ms conversions and timeouts still
finishes in milliseconds.

## What is covered

| Area | Why it is tested |
|---|---|
| BMP384 compensation maths | 14 trim values, 14 scaling constants, a two-variable polynomial — and it fails silently, producing wrong numbers that still look like pressures |
| Trim-value signedness | Parsing a negative `int8_t` as unsigned corrupts results subtly rather than obviously |
| Byte order, both drivers | BMP384 is little endian, TMP117 is big endian, on the same bus — a live copy-paste hazard |
| TMP117 negative temperatures | Reading the result as unsigned turns −5 °C into +506 °C |
| Compensation ordering | Pressure depends on the same sample's temperature; swapping the order breaks only the first reading |
| Register bit packing | Oversampling, averaging and mode fields share bytes with each other |
| Timeouts and tick rollover | The `HAL_GetTick()` wrap at ~49 days is untestable on hardware in any practical sense |
| Bus errors and NULL arguments | The error paths nobody exercises by hand |

The BMP384 expected values come from an independent Python implementation of
the published Bosch algorithm rather than from this driver's own output, so
they cross-check the transcription of the formula and not merely yesterday's
behaviour.

## Adding a test

Add it to the relevant `test_*.c`, then register it with `RUN_TEST()` in that
file's `main()` — the framework has no auto-discovery. For a new driver, add a
target in the [`Makefile`](Makefile) following the existing two.

The framework itself is [`framework/test_framework.h`](framework/test_framework.h),
about eighty lines, no dependencies. If the suite ever needs fixtures or call-order
mocking, swap in Unity and delete it.
