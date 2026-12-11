/**
 * @file power_io_unbound.c
 * @brief PROVISIONAL target binding of hal/power_io.h (T13c slice 1, D-138).
 *
 * PF2 (KL15_SENSE) and PF3 (HOLD) are not in cubemx/rt-core.ioc, and the generated code is not
 * edited outside USER CODE blocks, so neither pin is configured. The safe default:
 *  - hal_power_kl15() reports HAL_KL15_UNKNOWN, which by the D-138 rules never starts or cancels
 *    a shutdown sequence (only the software bound in features/power/keyoff_glue_core can turn an
 *    unreadable sense into a bounded shutdown, and only while the ECU is provably silent);
 *  - hal_power_set_hold() drives nothing: the HOLD pin keeps its reset state. No pin is
 *    configured, so no output is ever driven to the released level by this file.
 *
 * PRECONDITION FOR ON-BIKE RIDES: until PF2 and PF3 are added in CubeMX and this file is replaced
 * by the real binding (HOLD high at the first instruction of the reset handler, KL15 conditioned
 * in hardware), the H7 must not be used for an on-bike ride: a vehicle-bus wiring fault with an
 * unreadable sense could end in a bounded Pi shutdown (QM availability), and HOLD is not under
 * software control. A bench run is fine. See cubemx/README.md and src/features/power/README.md.
 */
#include "hal/power_io.h"

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/power_io (own scan unit) */
hal_kl15_t hal_power_kl15(void)
{
    return HAL_KL15_UNKNOWN;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/power_io (own scan unit) */
void hal_power_set_hold(bool asserted)
{
    (void)asserted; /* PROVISIONAL: no HOLD pin is configured */
}
