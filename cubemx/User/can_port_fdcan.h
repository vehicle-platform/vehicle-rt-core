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

/* Pending TX frames older than this are cancelled (stale-frame rule, can_tx_policy.h). It
 * matches the 1 s N_As bound of services/can_sm for FIFO traffic; the dedicated buffers are
 * replaced on every new write anyway. */
#define CAN_PORT_FDCAN_STALE_MS 1000u

/* Run-time counters of one port (read by tests and the bench procedure, never by features). */
typedef struct {
    uint32_t rx_lost;            /* RX FIFO lost-message events seen (IR.RF0L / RF1L) */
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
 * state. False for an unknown port, a NULL handle or the wrong controller. Nothing is
 * started and no frame is sent. */
bool can_port_fdcan_bind(can_port_id_t port, FDCAN_HandleTypeDef *hfdcan);

/* Bring-up test mode (build flag RTCORE_FDCAN_LOOPBACK_TEST): switches the bound platform
 * port to FDCAN internal loopback before it is started. The TX pin stays recessive, so a
 * bare Nucleo needs no transceiver (T90). Refused on the vehicle port and after the start. */
bool can_port_fdcan_use_loopback(can_port_id_t port);

/* Enables the port's interrupts and starts the controller through boot_fdcan_start() (run-time
 * clock and NBTP check, safe state on a mismatch). Call after the filters were applied. */
bool can_port_fdcan_start(can_port_id_t port, uint32_t expected_bps);

/* Counters of a bound port; false for an unbound port or NULL. */
bool can_port_fdcan_stats(can_port_id_t port, can_port_fdcan_stats_t *stats);

/* Cancels frames pending for longer than CAN_PORT_FDCAN_STALE_MS. Also run by every write
 * and state read, so the comms pass needs no extra call. Returns the number cancelled. */
uint32_t can_port_fdcan_sweep_stale(can_port_id_t port);

#ifdef __cplusplus
}
#endif

#endif /* CAN_PORT_FDCAN_H */
