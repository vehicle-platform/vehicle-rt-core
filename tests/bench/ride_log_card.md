# Ride log on the microSD card: bring-up (D-154, `RTCORE_LOG_CARD`)

First run of the SDMMC1 driver, the log task and FatFs on the NUCLEO-H743ZI. Nothing here touches a vehicle bus.

## Wiring

A microSD breakout for **3.3 V with all four data lines** (an SPI-only module with level shifters does not work): PC8 D0, PC9 D1, PC10 D2, PC11 D3, PC12 CK, PD2 CMD, 3V3, GND. The pins have no internal pull-up in this image: CMD and D0-D3 need 10-50 kOhm to 3.3 V, on the breakout or external. Keep the wires below about 10 cm.

Card: 8-32 GB, formatted FAT32 on a PC (cards above 32 GB come as exFAT, which is refused). Use an empty one.

## Build and flash

```sh
cd cubemx
cmake --preset Debug -B build/LogCard -DRTCORE_LOG_CARD=ON
cmake --build build/LogCard
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
  -c "program build/LogCard/rt-core.elf verify reset exit"
```

Then power-cycle or press NRST: after a debugger reset the boot counts as unplanned and leaves the log task out (D-155).

## What to check

| # | Step | Expected |
|---|---|---|
| 1 | Boot without a card, 60 s | LEDs and CAN behaviour as without the option, no reset; `sd_stats.inits_failed` is 1 (one block to write, one attempt) |
| 2 | Insert the card, wait 10 s, press NRST, wait 5 s | `sd_stats.sectors` = card size / 512, `writes_failed` 0 |
| 3 | Read the card on a PC | `R0000001.RLG`, 100 MiB (never closed: the image has no key-off input yet). `tools/ride_log_dump.py R0000001.RLG` prints 1 block, 0 bad: a `meta` record with the firmware version, an `epoch` record and the first status of the derived signals |
| 4 | Repeat step 2 three times | A new file each time, the old ones unchanged |
| 5 | Boot without a card, insert it, set a breakpoint on the `osDelay` in `log_task` and, once it stops there, `call hal_sd_init(&n)` (the call then runs on `logTask`'s 4 KiB stack; halted anywhere else it would use the idle task's 512 B stack, and the driver's waits block) | Returns true, `n` = card size / 512: the driver recovers without a reset |
| 6 | Pull the card while running (electrical check only: no card access happens then) | No reset, 0x081 keeps its cycle |

This image has no vehicle data, so a session is one block. Write latency under load (`sd_stats.write_ms_max`), a long session, a pulled card in mid-ride and real power cuts need the tester slice or a data generator, and are open.

Read the statistics with a debugger: `print sd_stats`. For the stack high-water mark of `logTask`, `call rt_stats_collect()` and read the snapshot: nothing in the image calls it on its own.

## Record

Card model and size, the values of `sd_stats`, the files, and the stack mark go into the pull request that turns the option on.
