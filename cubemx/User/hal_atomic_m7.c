/**
 * @file hal_atomic_m7.c
 * @brief Cortex-M7 port of hal/hal_atomic.h (D-065): the cross-task 32-bit exchange behind
 *        services/alive and services/snapshot on the target.
 *
 * Follows src/hal/README.md "H7 atomics requirements": an aligned 32-bit LDR/STR is one access,
 * with a DMB after the load (acquire) and before the store (release); the exchange is a PRIMASK
 * critical section (save, disable, DMB, load, store, DMB, restore the saved value), never
 * LDREX/STREX, whose retry is bounded only by the interrupt rate (E-17 BLOCKER-2). Callers are
 * tasks, never ISRs. Single core, no heap.
 */
#include "hal/hal_atomic.h"

#include "main.h"

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/alive and services/snapshot (own scan units) */
uint32_t hal_atomic_u32_load(const hal_atomic_u32_t *a)
{
    const volatile uint32_t *const p = &a->value;
    const uint32_t v = *p;

    __DMB();
    return v;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/alive and services/snapshot (own scan units) */
void hal_atomic_u32_store(hal_atomic_u32_t *a, uint32_t v)
{
    volatile uint32_t *const p = &a->value;

    __DMB();
    *p = v;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/snapshot (own scan unit) */
uint32_t hal_atomic_u32_exchange(hal_atomic_u32_t *a, uint32_t v)
{
    volatile uint32_t *const p = &a->value;
    const uint32_t primask = __get_PRIMASK();
    uint32_t old;

    __disable_irq();
    __DMB();
    old = *p;
    *p = v;
    __DMB();
    __set_PRIMASK(primask); /* restore, never __enable_irq(): a masked caller stays masked */
    return old;
}
