#include "hal/can_tx_policy.h"

#include <stddef.h>

#define FIFO_ELEMENTS_MAX (CAN_TX_POLICY_BUFFERS - CAN_TX_POLICY_DEDICATED_MAX)

/* Bit mask of TX buffer n (n < 32 guaranteed by every caller); no variable shift (MISRA 12.2). */
uint32_t can_tx_policy_buffer_mask(uint32_t n)
{
    static const uint32_t k_bit[CAN_TX_POLICY_BUFFERS] = {
        0x00000001u,
        0x00000002u,
        0x00000004u,
        0x00000008u,
        0x00000010u,
        0x00000020u,
        0x00000040u,
        0x00000080u,
        0x00000100u,
        0x00000200u,
        0x00000400u,
        0x00000800u,
        0x00001000u,
        0x00002000u,
        0x00004000u,
        0x00008000u,
        0x00010000u,
        0x00020000u,
        0x00040000u,
        0x00080000u,
        0x00100000u,
        0x00200000u,
        0x00400000u,
        0x00800000u,
        0x01000000u,
        0x02000000u,
        0x04000000u,
        0x08000000u,
        0x10000000u,
        0x20000000u,
        0x40000000u,
        0x80000000u,
};

    return (n < CAN_TX_POLICY_BUFFERS) ? k_bit[n] : 0u;
}

static uint32_t popcount32(uint32_t v)
{
    uint32_t n = 0u;
    uint32_t x = v;

    while (x != 0u) {
        x &= x - 1u;
        n++;
    }
    return n;
}

bool can_tx_policy_init(can_tx_policy_t* p, uint32_t fifo_elements, uint32_t stale_after_ms)
{
    uint32_t i;

    if ((p == NULL) || (fifo_elements < 1u) || (fifo_elements > FIFO_ELEMENTS_MAX)) {
        return false;
    }
    p->dedicated_count = 0u;
    p->fifo_elements = fifo_elements;
    p->stale_after_ms = stale_after_ms;
    p->seen_txbto = 0u;
    p->fifo_mask = 0u;
    for (i = 0u; i < fifo_elements; i++) {
        p->fifo_mask |= can_tx_policy_buffer_mask(CAN_TX_POLICY_DEDICATED_MAX + i);
    }
    for (i = 0u; i < CAN_TX_POLICY_BUFFERS; i++) {
        p->queued_ms[i] = 0u;
    }
    for (i = 0u; i < CAN_TX_POLICY_DEDICATED_MAX; i++) {
        p->ids[i].id = 0u;
        p->ids[i].extended = false;
    }
    p->counters = (can_tx_counters_t){0u, 0u, 0u, 0u, 0u, 0u};
    return true;
}

can_port_status_t can_tx_policy_set_dedicated(can_tx_policy_t* p, const can_port_tx_id_t* ids,
                                              uint32_t count)
{
    uint32_t i;
    uint32_t j;

    if ((p == NULL) || (count > CAN_TX_POLICY_DEDICATED_MAX) || ((count > 0u) && (ids == NULL))) {
        return CAN_PORT_ERR_ARG;
    }
    for (i = 0u; i < count; i++) {
        if (!can_id_valid(ids[i].id, ids[i].extended)) {
            return CAN_PORT_ERR_ARG;
        }
        for (j = 0u; j < i; j++) {
            if ((ids[j].id == ids[i].id) && (ids[j].extended == ids[i].extended)) {
                return CAN_PORT_ERR_ARG;
            }
        }
    }
    for (i = 0u; i < count; i++) {
        p->ids[i] = ids[i];
    }
    p->dedicated_count = count;
    return CAN_PORT_OK;
}

uint32_t can_tx_policy_fifo_mask(const can_tx_policy_t* p)
{
    return (p != NULL) ? p->fifo_mask : 0u;
}

can_tx_decision_t can_tx_policy_decide(can_tx_policy_t* p, uint32_t id, bool extended,
                                       uint32_t txbrp)
{
    can_tx_decision_t d = {CAN_TX_ACT_WRITE_FIFO, 0u};
    uint32_t i;

    for (i = 0u; i < p->dedicated_count; i++) {
        if ((p->ids[i].id == id) && (p->ids[i].extended == extended)) {
            d.buffer = i;
            if ((txbrp & can_tx_policy_buffer_mask(i)) != 0u) {
                d.action = CAN_TX_ACT_REPLACE_CANCEL;
                p->counters.replaced++;
            } else {
                d.action = CAN_TX_ACT_WRITE_DEDICATED;
            }
            return d;
        }
    }
    if ((txbrp & p->fifo_mask) != 0u) {
        d.action = CAN_TX_ACT_REJECT_FIFO_BUSY;
        p->counters.rejected_fifo_busy++;
    }
    return d;
}

void can_tx_policy_queued(can_tx_policy_t* p, uint32_t buffer, bool fifo, uint32_t now_ms)
{
    if ((p == NULL) || (buffer >= CAN_TX_POLICY_BUFFERS)) {
        return;
    }
    p->queued_ms[buffer] = now_ms;
    p->seen_txbto &= ~can_tx_policy_buffer_mask(buffer); /* a new request clears the buffer's TXBTO bit */
    if (fifo) {
        p->counters.accepted_fifo++;
    } else {
        p->counters.accepted_dedicated++;
    }
}

uint32_t can_tx_policy_stale_mask(can_tx_policy_t* p, uint32_t txbrp, uint32_t now_ms)
{
    uint32_t mask = 0u;
    uint32_t i;

    if ((p == NULL) || (p->stale_after_ms == 0u)) {
        return 0u;
    }
    /* Dedicated buffers only: a FIFO frame is bounded by services/can_sm (N_As, D-054 item 5),
     * which also tracks the abort sequence the ISO-TP links read. */
    for (i = 0u; i < CAN_TX_POLICY_DEDICATED_MAX; i++) {
        if (((txbrp & can_tx_policy_buffer_mask(i)) != 0u) && ((now_ms - p->queued_ms[i]) > p->stale_after_ms)) {
            mask |= can_tx_policy_buffer_mask(i);
            /* Restamp so a slow cancellation is counted once, not on every sweep. */
            p->queued_ms[i] = now_ms;
        }
    }
    p->counters.stale_cancelled += popcount32(mask);
    return mask;
}

uint32_t can_tx_policy_complete(can_tx_policy_t* p, uint32_t txbto)
{
    uint32_t fresh;
    uint32_t n;

    if (p == NULL) {
        return 0u;
    }
    fresh = txbto & ~p->seen_txbto;
    p->seen_txbto |= fresh;
    n = popcount32(fresh);
    p->counters.completed += n;
    return n;
}
