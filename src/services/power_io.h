#ifndef SERVICES_POWER_IO_H
#define SERVICES_POWER_IO_H

/*
 * The key-off path's view of the power pins (D-138), above hal/power_io.h so that
 * features/power never includes hal/ (CI layering). One reader of the KL15 sense and one
 * writer of HOLD: features/power/keyoff.c (CI). Main loop (comms task) only.
 */

#include "hal/power_io.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

hal_kl15_t power_io_kl15(void);

/* Drives HOLD and remembers the commanded level. */
void power_io_set_hold(bool asserted);

/* The last level written to HOLD; true before any write (the fail-safe default). */
bool power_io_hold_commanded(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVICES_POWER_IO_H */
