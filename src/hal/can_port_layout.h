#ifndef HAL_CAN_PORT_LAYOUT_H
#define HAL_CAN_PORT_LAYOUT_H

/*
 * Layout check of a CAN port's generated controller configuration (pure, HAL-free; T13b).
 * The FDCAN port's TX policy and the vehicle-bus read-only rule (invariant 1) depend on how
 * MX_FDCANx_Init laid out the message RAM; the port refuses to bind to anything else, so a
 * CubeMX regeneration that changes it fails at boot instead of misbehaving on the bus.
 */

#include "hal/can_types.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t tx_buffers;       /* dedicated TX buffers (Init.TxBuffersNbr) */
    uint32_t tx_fifo_elements; /* Tx FIFO / queue elements (Init.TxFifoQueueElmtsNbr) */
    bool tx_fifo_operation;    /* Tx FIFO mode (not queue mode) */
    bool tx_elmt_8_bytes;      /* 8-byte TX elements */
    bool bus_monitoring;       /* controller mode is bus monitoring */
} can_port_layout_t;

/* Platform port: exactly CAN_PORT_MAX_TX_DEDICATED dedicated buffers, 1..24 Tx FIFO elements in
 * FIFO mode with 8-byte elements, not bus monitoring. Vehicle port: bus monitoring and no TX
 * buffer or FIFO element at all (receive only until the tester slice, D-021 / D-037). */
bool can_port_layout_ok(can_port_id_t port, const can_port_layout_t* layout);

/* FDCAN_CCCR bit 5, MON (bus monitoring); static-asserted against the CMSIS value in the port. */
#define CAN_PORT_LAYOUT_CCCR_MON 0x20u

/* True if the controller's CCCR value is acceptable for the port: the vehicle port needs MON set
 * (invariant 1: it never drives the bus), the platform port has no MON requirement. */
bool can_port_layout_mon_ok(can_port_id_t port, uint32_t cccr);

#ifdef __cplusplus
}
#endif

#endif /* HAL_CAN_PORT_LAYOUT_H */
