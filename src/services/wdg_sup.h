#ifndef SERVICES_WDG_SUP_H
#define SERVICES_WDG_SUP_H

/*
 * Watchdog supervision (T13b slice 2, D-064 item 4): the one decision "may the IWDG1 be
 * refreshed now". The refresh is allowed only when EVERY expected task is registered and
 * every registered task's alive counter (services/alive.h) changed within its own window.
 * Built on the alive monitor (services/alive_core.h), so the same stall semantics apply:
 * a task that never completed a cycle is stalled at once, a stall is sticky until the
 * counter changes again.
 *
 * Fail closed:
 *  - no task registered, or fewer than `expected` (a task that failed to register is not
 *    silently unsupervised): never alive;
 *  - NULL arguments, a zero window, or a full table: registration is refused;
 *  - registration closes at the first wdg_sup_all_alive() call, so the set cannot shrink
 *    or grow once the watchdog is running.
 *
 * Only the supervisor task calls wdg_sup_all_alive() and refreshes the IWDG (the glue,
 * cubemx/User/watchdog.c); an ISR or the idle hook never refreshes it, so a hung scheduler
 * or a starved supervisor ends in the watchdog reset. Static storage, no heap.
 */

#include "services/alive.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WDG_SUP_MAX_TASKS 8u

typedef struct {
    const alive_counter_t* counter;
    alive_monitor_t monitor;
    uint32_t window_ms;
} wdg_sup_slot_t;

typedef struct {
    wdg_sup_slot_t slot[WDG_SUP_MAX_TASKS];
    uint32_t count;      /* registered tasks */
    uint32_t expected;   /* tasks that must be registered before any refresh */
    uint32_t stalled;    /* bit i: slot i read stalled at the last check */
    bool closed;         /* set by the first check: registration is over */
} wdg_sup_t;

/* Boot only. `expected` is clamped to WDG_SUP_MAX_TASKS; 0 is allowed but never alive. */
void wdg_sup_init(wdg_sup_t* s, uint32_t expected);

/* Boot only, before the first check. False when refused (see above); the table is then
 * unchanged. The monitor baseline is the counter value read now. */
bool wdg_sup_register(wdg_sup_t* s, const alive_counter_t* counter, uint32_t window_ms);

/* Supervisor, every pass. True only when count >= expected > 0 and no registered task is
 * stalled at now_ms. Every slot is evaluated each call (no short-circuit), so the stalled
 * mask is complete. NULL reads false. */
bool wdg_sup_all_alive(wdg_sup_t* s, uint32_t now_ms);

/* Bit i set: task i (registration order) was stalled at the last check. Diagnostics only. */
uint32_t wdg_sup_stalled_mask(const wdg_sup_t* s);

#ifdef __cplusplus
}
#endif

#endif /* SERVICES_WDG_SUP_H */
