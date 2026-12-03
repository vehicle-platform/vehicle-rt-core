#ifndef HAL_CAN_TX_POLICY_H
#define HAL_CAN_TX_POLICY_H

/*
 * CAN TX policy of one port (pure, HAL-free, no heap; T13b). The FDCAN port
 * (cubemx/User/can_port_fdcan.c) reads TXBRP / TXBTO, asks this module what to do, and does
 * exactly that; the decisions are host-tested here. The rules are the ones recorded in
 * src/hal/can_port.h and src/hal/README.md (D-054 item 6, D-056):
 *
 *  - TX buffer layout: buffers 0 .. CAN_TX_POLICY_DEDICATED_MAX-1 are the dedicated
 *    buffers (one per registered ID, slot order = registration order); the Tx FIFO area
 *    follows (buffers CAN_TX_POLICY_DEDICATED_MAX ..). The dedicated area is always laid
 *    out at its maximum, so registering IDs never moves the FIFO.
 *  - Dedicated ID, buffer empty: write it. Buffer still pending: request its cancellation
 *    and report TX_FULL; the new frame is NOT written (replace-on-new: an unsent frame is
 *    never older than one write of its sender). No wait loop.
 *  - Any other ID: Tx FIFO, with at most ONE FIFO element pending (M_CAN erratum "Tx FIFO
 *    message sequence inversion"). A write while one is pending is REJECTED with TX_FULL,
 *    the frame is dropped by the caller (reject, not drop-oldest: a queued FIFO frame may be
 *    an ISO-TP consecutive frame or an E2E counter value, so it is never discarded or
 *    overtaken; the sender retries on its next pass).
 *  - Stale frames: a DEDICATED-buffer frame still pending after stale_after_ms is cancelled
 *    (TXBCR) by can_tx_policy_stale_mask(), so it is never sent late. 0 disables the rule.
 *    Tx FIFO frames are NOT swept here: their bound is N_As in services/can_sm (D-054 item
 *    5), which also moves the abort sequence the ISO-TP links wait on.
 *  - Counters for every outcome (accepted, rejected, replaced, stale-cancelled), and a
 *    completion counter fed from TXBTO that never counts a cancelled frame.
 *
 * Not thread-safe: the caller wraps decide + the hardware request + note_queued in one
 * critical section and calls can_tx_policy_complete() from the same context (ISR with the
 * write path masked, as in the port).
 */

#include "hal/can_types.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Dedicated buffers per port (= can_types.h CAN_PORT_MAX_TX_DEDICATED) and the TX buffers
 * the policy can track (FDCAN: 32). */
#define CAN_TX_POLICY_DEDICATED_MAX CAN_PORT_MAX_TX_DEDICATED
#define CAN_TX_POLICY_BUFFERS 32u

typedef enum {
    CAN_TX_ACT_WRITE_DEDICATED = 0, /* write into buffer `buffer`, then request it */
    CAN_TX_ACT_WRITE_FIFO,          /* write into the Tx FIFO (hardware picks the buffer) */
    CAN_TX_ACT_REJECT_FIFO_BUSY,    /* a FIFO element is pending: TX_FULL, nothing written */
    CAN_TX_ACT_REPLACE_CANCEL       /* cancel buffer `buffer`: TX_FULL, nothing written */
} can_tx_action_t;

typedef struct {
    can_tx_action_t action;
    uint32_t buffer; /* dedicated buffer index (WRITE_DEDICATED, REPLACE_CANCEL) */
} can_tx_decision_t;

typedef struct {
    uint32_t accepted_dedicated; /* frames written into a dedicated buffer */
    uint32_t accepted_fifo;      /* frames written into the Tx FIFO */
    uint32_t rejected_fifo_busy; /* FIFO writes refused: one element already pending */
    uint32_t replaced;           /* replace-on-new cancellations requested */
    uint32_t stale_cancelled;    /* pending frames cancelled for exceeding stale_after_ms */
    uint32_t completed;          /* frames sent (new TXBTO bits), never a cancelled one */
} can_tx_counters_t;

typedef struct {
    can_port_tx_id_t ids[CAN_TX_POLICY_DEDICATED_MAX];
    uint32_t dedicated_count;
    uint32_t fifo_elements;   /* Tx FIFO elements in the message RAM (1..24) */
    uint32_t fifo_mask;       /* TX buffers of the Tx FIFO area, computed at init */
    uint32_t stale_after_ms;  /* 0: stale rule off */
    uint32_t queued_ms[CAN_TX_POLICY_BUFFERS]; /* time each buffer was last requested */
    uint32_t seen_txbto;      /* TXBTO bits already counted as completed */
    can_tx_counters_t counters;
} can_tx_policy_t;

/* Resets the policy. fifo_elements 1..(32 - dedicated max); false otherwise. */
bool can_tx_policy_init(can_tx_policy_t* p, uint32_t fifo_elements, uint32_t stale_after_ms);

/* Replaces the dedicated ID list (count <= CAN_TX_POLICY_DEDICATED_MAX, valid IDs, no
 * duplicates). CAN_PORT_ERR_ARG otherwise, leaving the old list in place. */
can_port_status_t can_tx_policy_set_dedicated(can_tx_policy_t* p, const can_port_tx_id_t* ids,
                                              uint32_t count);

/* Single-bit mask of TX buffer n (0 for n >= 32); a table, so no variable shift (MISRA 12.2). */
uint32_t can_tx_policy_buffer_mask(uint32_t n);

/* Mask of the TX buffers that can_tx_policy_decide() treats as the Tx FIFO area. */
uint32_t can_tx_policy_fifo_mask(const can_tx_policy_t* p);

/* What to do with a write of (id, extended) while the hardware shows `txbrp` pending. Counts
 * the rejected and replaced outcomes; accepted ones are counted by can_tx_policy_queued(). */
can_tx_decision_t can_tx_policy_decide(can_tx_policy_t* p, uint32_t id, bool extended,
                                       uint32_t txbrp);

/* The write was done and the buffer requested: stamps it for the stale rule, forgets its
 * old completion bit and counts the acceptance. `fifo` is true for a Tx FIFO element. */
void can_tx_policy_queued(can_tx_policy_t* p, uint32_t buffer, bool fifo, uint32_t now_ms);

/* Dedicated buffers still pending after stale_after_ms (wrap-safe), to cancel; never a Tx FIFO
 * buffer. A buffer is restamped when returned, so a slow cancellation is counted once per
 * stale period. */
uint32_t can_tx_policy_stale_mask(can_tx_policy_t* p, uint32_t txbrp, uint32_t now_ms);

/* Completion accounting from a TXBTO snapshot: returns the frames newly sent since the last
 * call and adds them to counters.completed. */
uint32_t can_tx_policy_complete(can_tx_policy_t* p, uint32_t txbto);

#ifdef __cplusplus
}
#endif

#endif /* HAL_CAN_TX_POLICY_H */
