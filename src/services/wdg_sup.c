#include "services/wdg_sup.h"

#include <stddef.h>

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
void wdg_sup_init(wdg_sup_t* s, uint32_t expected)
{
    if (s != NULL) {
        for (uint32_t i = 0u; i < WDG_SUP_MAX_TASKS; i++) {
            s->slot[i].counter = NULL;
            s->slot[i].window_ms = 0u;
            alive_monitor_init(&s->slot[i].monitor, 0u);
        }
        s->count = 0u;
        s->expected = (expected > WDG_SUP_MAX_TASKS) ? WDG_SUP_MAX_TASKS : expected;
        s->stalled = 0u;
        s->closed = false;
        s->have_now = false;
        s->last_now_ms = 0u;
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
bool wdg_sup_register(wdg_sup_t* s, const alive_counter_t* counter, uint32_t window_ms)
{
    bool ok = false;

    if ((s != NULL) && (counter != NULL) && (window_ms > 0u) && !s->closed &&
        (s->count < WDG_SUP_MAX_TASKS)) {
        wdg_sup_slot_t* const slot = &s->slot[s->count];
        slot->counter = counter;
        slot->window_ms = window_ms;
        alive_monitor_init(&slot->monitor, alive_count(counter));
        s->count++;
        ok = true;
    }
    return ok;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
void wdg_sup_close(wdg_sup_t* s)
{
    if (s != NULL) {
        s->closed = true;
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
uint32_t wdg_sup_registered(const wdg_sup_t* s)
{
    return (s == NULL) ? 0u : s->count;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
bool wdg_sup_all_alive(wdg_sup_t* s, uint32_t now_ms)
{
    bool all_alive = false;

    if ((s != NULL) && !(s->have_now && (now_ms == s->last_now_ms))) {
        uint32_t stalled = 0u;

        s->closed = true;
        s->have_now = true;
        s->last_now_ms = now_ms;
        for (uint32_t i = 0u; i < s->count; i++) {
            wdg_sup_slot_t* const slot = &s->slot[i];
            if (alive_monitor_stalled(&slot->monitor, alive_count(slot->counter), now_ms,
                                      slot->window_ms)) {
                stalled |= (uint32_t)1u << i;
            }
        }
        s->stalled = stalled;
        all_alive = (s->expected > 0u) && (s->count >= s->expected) && (stalled == 0u);
    }
    return all_alive;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
uint32_t wdg_sup_stalled_mask(const wdg_sup_t* s)
{
    return (s == NULL) ? 0xFFFFFFFFu : s->stalled;
}
