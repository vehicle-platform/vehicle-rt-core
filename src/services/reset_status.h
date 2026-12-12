#ifndef SERVICES_RESET_STATUS_H
#define SERVICES_RESET_STATUS_H

/*
 * State behind DID 0xFD04 RESET_STATUS (D-155 item 4), like services/lean_health for 0xFD03:
 * why the node last reset and what that switched off in this boot. Diagnostic only (QM).
 *
 * The boot code writes it once, before the scheduler starts; the UDS server (comms task) reads
 * it. Nothing writes it afterwards, so it needs no atomics. Without the write (the host
 * simulator) the record reads RECORD_VALID clear and zeros, never "no resets".
 *
 * The boot passes the decisions it took from the reset record (hal/reset_loop.h). A clear
 * tester_held_off does not mean that the tester runs: an image can keep it off for another reason,
 * and DID 0xFD00 has its state.
 */

#include "hal/reset_cause.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    reset_cause_t cause;
    reset_fault_t fault;
    uint32_t unplanned_resets; /* in a row, this boot's included (reset_loop_count_on_boot()) */
    bool tester_held_off;      /* the reset-loop latch keeps the vehicle-bus tester off */
    bool qm_tasks_off;         /* the QM tasks are left out of this boot */
} reset_status_t;

/* Tests: no record. */
void reset_status_init(void);

/* Boot, before the scheduler. NULL is ignored. */
void reset_status_set(const reset_status_t* status);

/* Comms task (UDS server): builds the 0xFD04 record. False if len differs from the gen/ length
 * or out is NULL. */
bool reset_status_read(uint8_t* out, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* SERVICES_RESET_STATUS_H */
