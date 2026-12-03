# FDCAN2 internal-loopback bring-up on the bare Nucleo (T13b)

Checks the FDCAN port (`cubemx/User/can_port_fdcan.c`) on the NUCLEO-H743ZI (MB1137) without a CAN transceiver (T90: only one SN65HVD230 is on hand). The controller runs in internal loopback: TX is looped back inside the peripheral and the TX pin stays recessive, so nothing reaches a bus. Nothing here sends a frame on a vehicle bus.

The test drives the real port API (`can_port_write`, `can_port_read`, `can_port_set_filters`, `can_port_set_tx_dedicated`) with generated platform IDs, so it also exercises the TX policy and the RX filter plan on silicon.

## Build

```sh
cd cubemx
cmake -S . -B build/Loopback -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
  -DCMAKE_BUILD_TYPE=Debug -DRTCORE_FDCAN_LOOPBACK_TEST=ON
cmake --build build/Loopback
```

The default presets leave the option off; the test is not in a normal image.

## Flash (user runs this, openocd 0.12)

Check the ST-LINK sticker first (the board reported NUCLEO-H743ZI V2-1; confirm MB1137 before flashing).

```sh
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
  -c "program build/Loopback/rt-core.elf verify reset exit"
```

## Vehicle bus must stay silent (before the read back)

Scope or logic-analyse FDCAN1 TX (PD1) and, if a transceiver is fitted, CANH/CANL, from power-on through the end of the self-test and for a few seconds after: the line must stay recessive the whole time (no dominant bit, no ACK). FDCAN1 is in bus monitoring and has no TX buffer; any dominant bit on it is a failure (invariant 1). Also confirm with the debugger that `FDCAN1->CCCR` reads MON set (bit 5) once started.

## Read back

The test runs once in `main()` before the kernel starts (about 50 ms) and leaves a RAM struct `can_selftest_result`. Find its address and read it with a second openocd session (the image keeps running, IWDG1 is refreshed by the default task):

```sh
ADDR=$(arm-none-eabi-nm build/Loopback/rt-core.elf | awk '/ can_selftest_result$/ {print "0x"$1}')
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
  -c "init" -c "mdw $ADDR 11" -c "exit"
```

Eleven words, in order: `magic`, `state`, `passed`, `tx_done`, `tx_replaced`, `tx_full_rejected`, `rx_fifo0`, `rx_fifo1`, `rx_lost`, `bus_off_events`, `max_write_cycles` (`User/can_selftest.h`).

## Expected result

| Word | Pass value |
|---|---|
| `magic` | `0xfdca0001` |
| `state` | `0xfdca00d1` (run finished) |
| `passed` | `0x0000007f` (all seven steps) |
| `tx_done` | 5 or more (dedicated frame, the replace frame, the FIFO frame, the busy-test frame, the unfiltered frame) |
| `tx_replaced` | 1 |
| `tx_full_rejected` | 1 |
| `rx_fifo0`, `rx_fifo1` | 1 or 2 and 1 or 2 (a frame already in arbitration when it was cancelled may still arrive) |
| `rx_lost`, `bus_off_events` | 0 |
| `max_write_cycles` | Worst `can_port_write()` in DWT CYCCNT cycles (core at 400 MHz: 400 cycles = 1 us). Interrupts are masked for that long. Record it against the T89 interrupt-latency budget (the IMU ISR sits below the FDCAN interrupts). A pass needs a value, not a bound, until T89 sets one |

The first zero bit of `passed` is the failed step: 0 start (bind, loopback, dedicated list, filters, `boot_fdcan_start` incl. the kernel-clock and NBTP check; a failed check ends in the safe state and a reset loop, so `magic` never appears), 1 dedicated frame sent and received through FIFO0, 2 replace-on-new, 3 Tx FIFO frame received through FIFO1, 4 FIFO busy rejection, 5 acceptance filter drop, 6 counters.

Report the eleven words with the commit hash; do not edit them.

## Vehicle-bus read-only check (HIL, user)

Build once with FDCAN1 `Init.Mode` forced to `FDCAN_MODE_NORMAL` (temporary local edit of `MX_FDCAN1_Init`, never committed) and `-DRTCORE_BOOT_START_FDCAN=ON`. The image must end in the safe state (reset loop, `boot_fdcan_start()` refuses before `HAL_FDCAN_Start`) and PD1 must stay recessive throughout. Revert the edit afterwards.

## Not covered

Electrical behaviour, bus-off recovery, ACK-less retransmission, arbitration between buffers and real-bus timing need a second node or the analyser and are HIL items (`src/hal/README.md`). FDCAN1 (vehicle bus) is not exercised: it stays in bus monitoring.
