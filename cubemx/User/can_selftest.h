/*
 * FDCAN internal-loopback bring-up test (T13b), built only with RTCORE_FDCAN_LOOPBACK_TEST.
 * It drives FDCAN2 through hal/can_port.h in controller internal loopback: the TX pin stays
 * recessive, so a bare NUCLEO-H743ZI needs no transceiver (T90). The IDs are the generated
 * platform IDs (never literals). The verdict is a RAM struct read back with openocd; see
 * tests/bench/fdcan_loopback.md.
 */
#ifndef CAN_SELFTEST_H
#define CAN_SELFTEST_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_SELFTEST_MAGIC 0xFDCA0001u /* word 0: written when the run starts */
#define CAN_SELFTEST_DONE 0xFDCA00D1u  /* `state` once the run finished (pass or fail) */

/* Step bits of `passed`, set in order; the first missing bit is the failed step. */
#define CAN_SELFTEST_STEP_START (1u << 0)     /* port bound, loopback set, filters applied, started */
#define CAN_SELFTEST_STEP_DEDICATED (1u << 1) /* dedicated frame sent and received in FIFO0 */
#define CAN_SELFTEST_STEP_REPLACE (1u << 2)   /* second immediate write: TX_FULL + replace counted */
#define CAN_SELFTEST_STEP_FIFO (1u << 3)      /* Tx FIFO frame sent and received in FIFO1 */
#define CAN_SELFTEST_STEP_FIFO_BUSY (1u << 4) /* second FIFO write while pending: TX_FULL counted */
#define CAN_SELFTEST_STEP_FILTER (1u << 5)    /* unfiltered ID transmitted, never received */
#define CAN_SELFTEST_STEP_COUNTERS (1u << 6)  /* tx_done, bus-off and lost counters as expected */
#define CAN_SELFTEST_ALL 0x7Fu

typedef struct {
    uint32_t magic;
    uint32_t state;  /* CAN_SELFTEST_DONE when finished */
    uint32_t passed; /* step bits */
    uint32_t tx_done;
    uint32_t tx_replaced;
    uint32_t tx_full_rejected;
    uint32_t rx_fifo0;
    uint32_t rx_fifo1;
    uint32_t rx_lost;
    uint32_t bus_off_events;
    uint32_t max_write_cycles; /* worst can_port_write() in DWT cycles (interrupts masked inside) */
} can_selftest_result_t;

extern volatile can_selftest_result_t can_selftest_result;

/* Runs the test (polling, bounded, about 50 ms). Returns true when every step passed. Call
 * after MX_FDCAN2_Init, before the kernel starts. */
bool can_selftest_loopback_run(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_SELFTEST_H */
