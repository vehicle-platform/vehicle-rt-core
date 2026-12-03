/*
 * FDCAN implementation of hal/can_port.h for the CubeMX image (T13b). Not generated: this
 * file and can_port_fdcan.c are ours and survive a CubeMX regeneration. Only services/ and
 * the platform setup call the hal/can_port.h functions; this header adds the setup calls that
 * are specific to the controller. Red-zone, invariant-8 code (CAN path of the safety frames).
 *
 * Ports: CAN_PORT_VEHICLE = FDCAN1 (bus monitoring: receive only, TX refused with
 * CAN_PORT_ERR_CLOSED until the tester slice, D-021 / D-037), CAN_PORT_PLATFORM = FDCAN2
 * (normal mode, dedicated TX buffers + one-element Tx FIFO, src/hal/can_tx_policy.h).
 *
 * Message RAM and queue sizes come from the generated MX_FDCANx_Init (cubemx/rt-core.ioc):
 * FDCAN2 has 8 dedicated TX buffers (CAN_PORT_MAX_TX_DEDICATED, laid out at the maximum so
 * registering IDs never moves the FIFO), 16 Tx FIFO elements (one used at a time), RX FIFO0
 * 32 and RX FIFO1 8 elements; FDCAN1 has 28 standard + 8 extended filter elements and RX FIFO0
 * 64 elements (the CL250 tester IDs are 29-bit).
 */
#ifndef CAN_PORT_FDCAN_H
#define CAN_PORT_FDCAN_H

#include "main.h"

#include "hal/can_port.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A frame pending in a DEDICATED buffer for longer than this is cancelled (stale-frame rule,
 * can_tx_policy.h); a dedicated frame is also replaced on every new write. Tx FIFO frames are
 * bounded by services/can_sm (N_As, D-054 item 5) and never swept here. */
#define CAN_PORT_FDCAN_STALE_MS 1000u

/* Run-time counters of one port (read by tests and the bench procedure, never by features). */
typedef struct {
    uint32_t rx_lost;            /* RX FIFO loss events seen (IR.RF0L / RF1L); each is at least one frame */
    uint32_t rx_fifo0;           /* frames read from RX FIFO0 */
    uint32_t rx_fifo1;           /* frames read from RX FIFO1 */
    uint32_t tx_full_rejected;   /* writes refused with TX_FULL (FIFO busy) */
    uint32_t tx_replaced;        /* dedicated replace-on-new cancellations */
    uint32_t tx_stale_cancelled; /* stale frames cancelled */
    uint32_t tx_accepted;        /* frames written into a TX buffer */
    uint32_t tx_completed;       /* frames sent (TXBTO) */
    uint32_t bus_off_events;     /* bus-off entries */
} can_port_fdcan_stats_t;

/* Binds a logical port to its generated handle (after MX_FDCANx_Init) and resets the port's
 * state. False for an unknown port, a NULL handle, the wrong controller, a port that is already
 * started, or a layout the policy was not written for (hal/can_port_layout.h: platform 8
 * dedicated buffers + Tx FIFO mode + 8-byte elements; vehicle bus monitoring, no TX elements). Nothing is
 * started and no frame is sent. */
bool can_port_fdcan_bind(can_port_id_t port, FDCAN_HandleTypeDef *hfdcan);

#if defined(RTCORE_FDCAN_LOOPBACK_TEST)
/* Bring-up test mode (build flag RTCORE_FDCAN_LOOPBACK_TEST only): switches the bound platform
 * port to FDCAN internal loopback before it is started. The TX pin stays recessive, so a
 * bare Nucleo needs no transceiver (T90). Refused on the vehicle port and after the start. */
bool can_port_fdcan_use_loopback(can_port_id_t port);
#endif

/* Enables the port's interrupts and starts the controller through boot_fdcan_start() (run-time
 * clock and NBTP check, safe state on a mismatch). Call after the filters were applied. */
bool can_port_fdcan_start(can_port_id_t port, uint32_t expected_bps);

/* Counters of a bound port; false for an unbound port or NULL. */
bool can_port_fdcan_stats(can_port_id_t port, can_port_fdcan_stats_t *stats);

/* Cancels dedicated-buffer frames pending for longer than CAN_PORT_FDCAN_STALE_MS. Also run by
 * every can_port_write() (not by a state read). Returns the number cancelled. */
uint32_t can_port_fdcan_sweep_stale(can_port_id_t port);

#ifdef __cplusplus
}
#endif

#endif /* CAN_PORT_FDCAN_H */
