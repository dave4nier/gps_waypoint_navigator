# Firmware performance and memory review

## Changes made

1. **Enabled link-time optimization for Release builds.** Release already used
   `-Oz`, function/data sections, and linker garbage collection. Adding `-flto`
   to compilation and linking lets the optimizer remove unused code and
   optimize across source-file boundaries. Debug builds remain unmodified.
2. **Reduced range-sensor readiness polling from 20 ms to 30 ms.** The VL53L1X
   is configured for a 60 ms measurement period, so checking readiness every
   20 ms caused extra I2C transactions between measurements. A 30 ms interval
   reduces readiness polling by about one third (approximately 50 to 33
   checks/second) while checking twice per nominal measurement period. This
   can add up to 10 ms to the typical time to notice a ready measurement; the
   existing 500 ms range-freshness limit and immediate stop after detecting
   invalid range data are unchanged.

## Build measurements

Measurements below are from the configured STM32Cube ST Arm Clang `Release`
build for the STM32F439ZI. The pre-change Release build used `-Oz` and section
garbage collection without LTO. The updated build includes the 30 ms range
poll interval and LTO.

| Metric | Before | After | Change |
| --- | ---: | ---: | ---: |
| Flash image | 53,460 bytes | 45,736 bytes | -7,724 bytes (-14.5%) |
| RAM reported by linker | 3,576 bytes | 3,512 bytes | -64 bytes (-1.8%) |
| Flash region usage | 2.55% | 2.18% | -0.37 percentage points |
| RAM region usage | 1.82% | 1.79% | -0.03 percentage points |

The RAM report is static linker usage; it does not measure runtime stack high
watermark. The project has no application-level dynamic allocation. Its current
static RAM use is small relative to the 192 KB RAM region, so shrinking buffers
would offer little benefit and could reduce UART/GPS resilience.

## Existing optimizations and limits

- Release uses `-Oz`, `-ffunction-sections`, `-fdata-sections`, and
  `--gc-sections`; LTO now complements these settings.
- Debug retains `-O0` and debug symbols for diagnostics.
- Sensor I2C transactions and UART transmission are synchronous and use bounded
  polling. These are potential sources of main-loop latency, but replacing them
  with asynchronous DMA/interrupt-driven I/O would be a larger architectural
  change with additional concurrency and recovery risk. No such behavior
  change was made as part of this size-focused review.
- Runtime CPU load and worst-case stack use have not been measured on hardware.
  Validate the Release image, sensor timing, and navigation under load on the
  target board before treating these build-size results as runtime benchmarks.
