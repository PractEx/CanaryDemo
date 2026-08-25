# Live Watch reference

Every variable this firmware exposes for the STM32Cube **Live Watch** view, what
it should read, and what it means when it doesn't.

Live Watch polls memory over SWD **while the target keeps running** — no
breakpoint, no halt. That matters here: this firmware is a timing project, and a
breakpoint in a 1 Hz sampling loop changes the very thing you are trying to
measure.

Open it with **View → Open View… → "Live Watch"**, then add expressions with the
**+** button. It is enabled in [`.vscode/launch.json`](../.vscode/launch.json) at
4 samples/second.

---

## Start here

Six expressions that tell you whether the system is alive. Anything stuck at
zero points straight at which subsystem to investigate.

| Expression | Healthy | Meaning |
|---|---|---|
| `gnss_pps_count` | +1/s | PPS reaching PA0, capture running |
| `gnss_sentences_ok` | climbing | UART decoding NMEA |
| `gnss_satellites` | 6–12 | Reception quality |
| `gnss_pps_avg_error_ns` | stable | **The clock-discipline measurement** |
| `tmp117_sample_count` | +1/s | TMP117 sampling (TIM6) |
| `bmp384_sample_count` | +1/s | BMP384 sampling (TIM7) |

---

## Sensors

Both sensors share I²C4 on PB8/PB9 — BMP384 at 0x77, TMP117 at 0x48. Each is
paced by its own basic timer at 1 Hz and runs an independent non-blocking state
machine, so their conversions overlap.

### Readings

| Expression | Unit | Notes |
|---|---|---|
| `tmp117_last_sample` | °C | ±0.1 °C part |
| `bmp384_last_sample.temperature_c` | °C | Supports the pressure compensation; less accurate than the TMP117 |
| `bmp384_last_sample.pressure_pa` | Pa | Divide by 100 for hPa. Sea level ≈ 101325 |

A 0.5–1 °C spread between the two chips is normal — they self-heat differently
and the BMP384's temperature channel is not a precision thermometer.

### Liveness and health

| Expression | Expected | Meaning |
|---|---|---|
| `tmp117_sample_count` | +1/s | Successful readings since boot |
| `bmp384_sample_count` | +1/s | Successful readings since boot |
| `tmp117_overrun_count` | **0** | Timer fired while the previous reading was still running |
| `bmp384_overrun_count` | **0** | As above |

A non-zero overrun count means the sample rate is outrunning the sensor. At 1 Hz
against a ~135 ms TMP117 conversion there is huge margin, so anything here is a
real finding — most likely the main loop being blocked by something else.

### Status codes

`0` is success for both. Values are from
[`bmp384.h`](../Drivers/BMP384/Inc/bmp384.h) and
[`tmp117.h`](../Drivers/TMP117/Inc/tmp117.h):

| Value | BMP384 | TMP117 |
|---|---|---|
| 0 | `OK` | `OK` |
| 1 | `ERR_I2C` | `ERR_I2C` |
| 2 | `ERR_CHIP_ID` | `ERR_DEVICE_ID` |
| 3 | `ERR_TIMEOUT` | `ERR_TIMEOUT` |
| 4 | `ERR_CONFIG` | `ERR_PARAM` |
| 5 | `ERR_PARAM` | — |

- `bmp384_init_status`, `tmp117_init_status` — result of start-up. Non-zero here
  means that sensor never came up and its sample loop is disabled entirely.
- `bmp384_sample_status`, `tmp117_sample_status` — result of the most recent
  reading.

`1` (`ERR_I2C`) is the one you will see most: nothing acknowledged on the bus —
wrong address, sensor unpowered, or missing pull-ups.

### Bus scan

Run once at start-up, before either driver is touched.

| Expression | Expected |
|---|---|
| `i2c_scan_count` | `2` |
| `i2c_scan_found` | `[0] = 0x48`, `[1] = 0x77` |

This separates *"the device is not on the bus"* from *"the device is there but
the driver is unhappy with it"* — two problems with completely different fixes.
If a GNSS module appears here at **0x42**, it is talking I²C over Qwiic rather
than UART.

---

## GNSS — PPS timing

The pulse-per-second from the module arrives on **PA0**, captured by **TIM2
channel 1**. Input capture is used rather than an EXTI because the timer latches
its counter *in hardware* at the edge — an interrupt would only tell you the
edge happened and leave you reading the counter afterwards, folding ISR entry
jitter into every measurement.

TIM2 runs from APB1 at 250 MHz with no prescaler, so **one count is 4 ns** and a
correct 1 Hz pulse is 250,000,000 counts apart.

### Per-second

| Expression | Expected | Meaning |
|---|---|---|
| `gnss_pps_count` | +1/s | Edges captured since boot |
| `gnss_pps_interval` | ≈ 250,000,000 | Counts between the last two edges |
| `gnss_pps_error_ns` | noisy | `(interval − nominal) × 4`; ns/s, same as ppb |
| `gnss_pps_last_capture` | changes each second | Raw CCR1 as latched at the edge |
| `gnss_pps_slips` | **0** | Intervals more than 1 ms from nominal |

`gnss_pps_error_ns` is a single-sample measurement and is dominated by PPS
jitter (tens of ns). Use it to confirm the mechanism works; use the averaged
figure below for anything quantitative.

A slip is a missed or spurious edge, not a drift measurement — slipped intervals
are excluded from the average rather than polluting it.

### Averaged over 100 seconds

| Expression | Meaning |
|---|---|
| `gnss_pps_avg_samples` | Only trust the average once this reaches **100** |
| `gnss_pps_avg_error_ns` | ns/s (= ppb). **Positive means the local clock runs fast** |
| `gnss_pps_excess_counts` | Total excess TIM2 counts over the whole window |

This is the number the project exists to produce: a GNSS-traceable measurement
of the STM32's own oscillator error.

The long window buys more than the usual √N. Consecutive intervals share their
endpoints — interval 1 is `t1−t0`, interval 2 is `t2−t1` — so summing them
telescopes to `t100−t0`. Every intermediate capture's jitter cancels exactly and
only the first and last edge contribute, so resolution improves by **N, not √N**:
~20 ppb over 1 s becomes ~0.2 ppb over 100 s.

**`gnss_pps_excess_counts` is the higher-resolution value.** One count is 4 ns
spread over 100 s = 0.04 ppb, whereas `gnss_pps_avg_error_ns` is whole ns/s after
an integer divide = 1 ppb. For computing a correction, work from the raw counts:

```
error_fraction = gnss_pps_excess_counts / 25e9
addend         = 858993459 × (1 − error_fraction)
```

As a sanity anchor: 35 ppm ≈ 3 seconds gained per day.

> **Only meaningful once `gnss_pps_avg_samples == 100`.** Before the window
> fills, the sum covers fewer intervals while the subtraction still assumes 100,
> so the value reads hugely negative.

> **Only attributable to your oscillator once `gnss_time_valid == 1`.** An
> unlocked receiver still emits pulses — they are just running on its internal
> oscillator rather than GNSS time.

---

## GNSS — fix state

Parsed from the NMEA stream. See [`gnss.h`](../Drivers/GNSS/Inc/gnss.h).

| Expression | Meaning |
|---|---|
| `gnss_time_valid` | `1` when the RMC status field is `A`. `0` = `V` (no valid fix) |
| `gnss_satellites` | Satellites used in the fix, from GGA |
| `gnss_fix_quality` | `0` none, `1` GPS, `2` DGPS, higher = RTK |

Live Watch shows the `uint8_t` values with a character annotation
(`7 '\a'`) — read the number, ignore the character.

**These need sky view, and are independent of whether your UART works.**
`gnss_sentences_ok` climbing while `gnss_satellites` stays 0 means the firmware
is fine and the antenna needs a better position.

---

## GNSS — UART receive

NMEA arrives on **USART2**: module TX → **PD6**, module RX → PD5. Received one
byte per interrupt, with the RX FIFO providing 8 bytes of slack.

Measure the module's actual baud rate rather than trusting a datasheet or
hookup-guide figure — both were wrong for this board.

| Expression | Expected | Meaning |
|---|---|---|
| `gnss_rx_bytes` | climbing | Raw bytes received |
| `gnss_sentences_ok` | climbing | Complete, checksum-valid sentences |
| `gnss_sentences_bad` | **0** | Checksum failures and oversized sentences |
| `gnss_uart_errors` | 0–1 | Framing/overrun errors recovered |
| `gnss_uart_last_error` | — | `huart2.ErrorCode`: 1 parity, 2 noise, 4 frame, 8 overrun |
| `gnss_rx_rearm_status` | `0` | HAL status of the last restart; `2` = `HAL_BUSY` = refused |
| `gnss_rx_restarts` | **0** | Times the 2 s watchdog revived a stalled stream |
| `gnss_rx_tail` | ASCII | Last 32 bytes as received — expand and read as characters |

### Diagnosing "no data"

`gnss_rx_bytes` is the variable that splits the problem in two:

| `rx_bytes` | `rx_tail` | Diagnosis |
|---|---|---|
| **0** | empty | Nothing arriving — wiring, or TX not connected to PD6 |
| climbing | readable `$GNRMC,…` | UART fine; look further up |
| climbing | consistent garbage | Baud mismatch |
| stuck after a few | — | Receive chain died; check `gnss_uart_last_error` |

A **framing error (4)** with *zero* bytes means the line is quiet — a floating
RX pin faking the occasional start bit. A genuine baud mismatch produces a
*storm* of errors and garbage bytes, not silence. That distinction saves a lot
of time.

If the signal looks perfect on a logic analyser but the MCU sees nothing, check
the **voltage**, not the timing: an analyser thresholds around 1.4 V, but the
STM32 needs ≥ 0.7 × VDD = 2.31 V to read a logic high.

---

## Caveats

**Torn reads.** Live Watch reads memory without halting the CPU, so a multi-word
variable can be caught mid-update. `bmp384_last_sample` is two floats written
back to back — an occasional implausible pairing is the tool, not your code. The
`uint32_t` counters are single aligned words and never tear, which is why the
*counts* are the reliable liveness indicators rather than the values.

**Never watch `htim2.Instance->CCR1`.** Reading `CCR1` is what clears the capture
flag. If Live Watch polls it in the gap between a PPS edge and the ISR running,
the handler finds no flag set and the capture is silently lost. Watch
`gnss_pps_last_capture` instead — the ISR mirrors it after the flag has already
been consumed.

Safe TIM2 expressions, if you need them:

```
htim2.Instance->CNT     /* live counter — no side effects */
htim2.Instance->PSC     /* 0 */
htim2.Instance->ARR     /* 4294967295 */
htim2.Instance->CR1     /* bit 0 set = counter enabled */
```

`CNT` at 4 Hz polling looks like random numbers — it advances 250 million times
a second and wraps every 17.2 s. It is only useful as a "not stuck at zero"
check.

**File-scope statics** need qualifying if the bare name does not resolve. Try
the plain name first:

```
'main.c'::hgnss.sentence     /* last complete NMEA sentence */
'main.c'::hgnss.buffer       /* sentence currently being assembled */
'main.c'::hbmp384.chip_id    /* 0x50 */
htmp117.conv_time_ms         /* 135 */
```

`hgnss.sentence` is worth knowing about — when something decodes oddly, it shows
you the exact line the parser last accepted.

**Release builds.** `CMAKE_C_FLAGS_RELEASE` is `-Os -g0`, so there is no debug
information for expressions to resolve against and `-Os` will have optimised
much away. Live Watch is a Debug-build tool here. Change `-g0` to `-g3` if you
need it on Release — debug info costs ELF size but nothing in flash.

---

## Related

- [`Tests/README.md`](../Tests/README.md) — host unit tests for the drivers
- [`Drivers/GNSS/Inc/gnss.h`](../Drivers/GNSS/Inc/gnss.h) — NMEA parser API
- [`Drivers/BMP384/Inc/bmp384.h`](../Drivers/BMP384/Inc/bmp384.h)
- [`Drivers/TMP117/Inc/tmp117.h`](../Drivers/TMP117/Inc/tmp117.h)
