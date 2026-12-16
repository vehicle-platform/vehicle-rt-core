# Vibration and spark task: bring-up (D-156, `RTCORE_VIB`)

First run of the ADXL345 SPI1 port and the vibration task on the NUCLEO-H743ZI. Nothing here touches a vehicle bus. The spark capture is a stub in this image (SPARK_STATE stays UNAVAILABLE); its bench steps are at the end, for the CubeMX step that replaces the stub.

## Wiring

Two ADXL345 breakouts for **3.3 V** (the 5 V boards with a regulator and level shifters also work; do not feed the I/O pins 5 V). Both share SPI1, each has its own chip select (the pins are in `rt-core.ioc`):

| ADXL345 | Nucleo pin | Note |
|---|---|---|
| SCL/SCLK (both) | PA5 | SB119 must be OFF (LD1 shares PA5) |
| SDO/MISO (both) | PA6 | |
| SDA/SDI/MOSI (both) | PD7 | |
| CS, engine sensor | PD4 | breakout CS to PD4; the pull-up to 3.3 V must stay |
| CS, swingarm sensor | PD3 | |
| VCC, GND | 3V3, GND | |
| INT1 | not wired | PF9/PF10 are PROVISIONAL and not in the `.ioc`; the port polls |

Keep the SPI wires below about 10 cm. A single sensor on the bench is enough: the other one reports FAULT.

## Build and flash

```sh
cd cubemx
cmake --preset Debug -B build/Vib -DRTCORE_VIB=ON
cmake --build build/Vib
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
  -c "program build/Vib/rt-core.elf verify reset exit"
```

Then power-cycle or press NRST: after a debugger reset the boot counts as unplanned and leaves `vibTask` out (D-155, `rt_stats_collect()` shows `reset_loop_count` above 0).

## What to check

Read with a debugger: `print vib_slots`, `print vib_counters`, `print vib_sensors` (file-local statics of `vib_task.c`; the newest published record is the slot with the highest `seq`).

| # | Step | Expected |
|---|---|---|
| 1 | Boot with both sensors wired, wait 2 s | `vib_sensors[0].state` and `[1].state` = `SENSOR_OK` (1); `vib_counters.sensor_faults` = {0, 0}; the self-test ran (about 0.1 s each); no reset |
| 2 | Sensor flat on the desk, wait 1 s | `engine.state` = `VIB_STATE_VALID`; `rms_g` of the three axes below 0.05 g (the mean is removed, so gravity does not show); the 1 g of gravity is the mean, not a feature |
| 3 | Tap the table with a finger every second | `crest` rises well above 3, the bands move, `state` stays VALID, `saturated` never |
| 4 | Hold the sensor and shake it by hand at a steady 3-8 Hz, hard | `peak_freq_hz` stays at the 10 Hz floor bin or above (bins below 10 Hz are excluded); the amplitude changes with the shaking |
| 5 | Press the sensor against a running phone (vibration motor) or an electric toothbrush | `peak_freq_hz` jumps to the device's frequency (a toothbrush is 200-300 Hz); `band_mid_g` or `band_low_g` leads accordingly |
| 6 | Unplug MISO (or CS) of one sensor | That sensor's state turns FAULT within 100 ms, `sensor_faults` counts up; after plugging it back it recovers within about 1.5 s (a retry every second, then the 0.32 s window) |
| 7 | Wrong part: another SPI chip on that CS | FAULT with `VIB_IO_FAULT_ID` (init fails at the DEVID read) |
| 8 | `overruns` after 5 minutes | 0. A non-zero count means the drain missed the 20 ms FIFO deadline: note which task ran long (`rt_stats_collect()` stack and run-time marks) |
| 9 | `rt_stats_collect()`, `probe[RT_PROBE_VIB]` | Max step well below the 5000 us budget (`overruns` of the probe 0). Record the maximum: it replaces the PROVISIONAL budget by a recorded decision |
| 10 | Stack high-water mark of `vibTask` | At least 25 % of the 1024 words free |
| 11 | Other tasks | `commsTask` and `ekfTask` probes and 0x081 cycle unchanged against a build without the option (0x081 every 100 ms, no WCET overrun) |
| 12 | `vib_slots[...].spark.state` | UNAVAILABLE (0) and `spark_configured` false: the capture is a stub |

Self-test limits (`ADXL345_ST_*_G` in `src/hal/adxl345_core.h`) are PROVISIONAL, taken from the datasheet figures widened for the supply range. If step 1 reports `HAL_ADXL_SELFTEST_FAIL` on a working part, read the three self-test deltas with the debugger (`mean_g()` in `adxl345_core.c`), record them with the supply voltage and change the limits in a reviewed commit; do not turn the self-test off (`VIB_SELF_TEST` in `rt_tasks.c`) to get past it.

## Spark capture (after the CubeMX step)

Needs the steps in the header of `User/spark_capture_tim.c` first (TIM4 prescaler for a 1 MHz tick, TIM4 interrupt, CH1 input filter). Then, with a function generator on PD12 (3.3 V logic, never the bike's wiring):

| # | Step | Expected |
|---|---|---|
| 1 | 50 Hz square wave | `spark.state` VALID, `rpm` = 3000 / `SPARK_PULSES_PER_REV`, `interval_cv_pct` below 1 |
| 2 | Drop every 20th pulse (burst mode) | `missed_last_second` and `missed_total` count the gaps |
| 3 | Remove the signal | STOPPED within 0.5 s |
| 4 | 20 kHz | the capture ISR masks CC1 above its bound; no reset, 0x081 unchanged |
| 5 | Engine sensor shaken at 50 Hz | `orders_state` VALID, `order_first_g` follows the amplitude |

The pulses per revolution of the CL250 (`SPARK_PULSES_PER_REV`, build parameter) are CONFIRM on the bike (D-156 item 4).

## Record

Sensor boards, supply voltage, the self-test deltas, the maximum step time, the stack mark and any overrun go into the pull request that turns the option on.

## Checks from the safety review (rt-core#119)

1. **SPI1 mode 3, first transfer:** scope CS and SCK on the first transfer after start-up. SCK must already sit high before CS falls (`MasterKeepIOState` is enabled in `spi_setup()`); an SCK edge while CS is low before the first clock means a possible bit slip.
2. **Interference:** compare the maxima of `RT_PROBE_EKF` and `RT_PROBE_COMMS` with `RTCORE_VIB` ON and OFF, and the cycle jitter of 0x020 and 0x081 on the platform bus.
3. **Faults:** unplug one sensor and hold MISO stuck during a run: the sensor goes to FAULT, then recovers within about 1 s after reconnection.
4. **D-155:** after an unplanned reset (for example a forced watchdog reset), confirm that vibTask is not created.
5. **Shared bus (later):** with a second ADXL345 and the MAX31856 on SPI1, check the ADXL345 datasheet note on shared buses (a part with CS high is in I2C mode) before the EGT is wired; fix SPI1 in the `.ioc` (8-bit, mode 3, keep IO state) instead of the run-time patch.
