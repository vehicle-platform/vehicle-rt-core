#ifndef HAL_POWER_IO_H
#define HAL_POWER_IO_H

/*
 * Power pins of the key-off path (D-138): the KL15 sense input and the HOLD output.
 * PROVISIONAL pin assignment (vehicle-defs/docs/h743-pin-plan.md v0.3): KL15_SENSE on PF2,
 * HOLD on PF3; neither pin is in cubemx/rt-core.ioc yet. Only services/power_io includes
 * this header. The host port is hal/host/power_io_host; the H7 port is a follow-up (see
 * hal/README.md for its requirements).
 */

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HAL_KL15_UNKNOWN = 0, /* not configured or not measured yet: never a key-off or key-on */
    HAL_KL15_OFF = 1,
    HAL_KL15_ON = 2
} hal_kl15_t;

/* The KL15 level, conditioned and debounced in hardware (the core adds a 500 ms software debounce); UNKNOWN until the pin is usable. */
hal_kl15_t hal_power_kl15(void);

/* Drives the HOLD output: true keeps the supply on. */
void hal_power_set_hold(bool asserted);

#ifdef __cplusplus
}
#endif

#endif /* HAL_POWER_IO_H */
