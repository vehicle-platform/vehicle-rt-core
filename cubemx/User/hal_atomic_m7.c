/**
 * @file hal_atomic_m7.c
 * @brief Cortex-M7 port of hal/hal_atomic.h (D-065): the cross-task 32-bit exchange behind
 *        services/alive and services/snapshot on the target.
 *
 * An aligned 32-bit load or store is a single access on the M7, so the acquire load and the
 * release store need no lock; the exchange compiles to LDREX/STREX. Single core, so the
 * barrier cost is the compiler's ordering plus a DMB. No heap, no libatomic.
 */
#include "hal/hal_atomic.h"

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/alive and services/snapshot (own scan units) */
uint32_t hal_atomic_u32_load(const hal_atomic_u32_t *a)
{
    /* cppcheck-suppress misra-c2012-17.3 ; DEV-009 */
    return __atomic_load_n(&a->value, __ATOMIC_ACQUIRE);
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/alive and services/snapshot (own scan units) */
void hal_atomic_u32_store(hal_atomic_u32_t *a, uint32_t v)
{
    /* cppcheck-suppress misra-c2012-17.3 ; DEV-009 */
    __atomic_store_n(&a->value, v, __ATOMIC_RELEASE);
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/snapshot (own scan unit) */
uint32_t hal_atomic_u32_exchange(hal_atomic_u32_t *a, uint32_t v)
{
    /* cppcheck-suppress misra-c2012-17.3 ; DEV-009 */
    return __atomic_exchange_n(&a->value, v, __ATOMIC_ACQ_REL);
}
