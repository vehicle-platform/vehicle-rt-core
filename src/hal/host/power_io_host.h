#ifndef HAL_HOST_POWER_IO_HOST_H
#define HAL_HOST_POWER_IO_HOST_H

/* Host implementation of hal/power_io.h: a scripted KL15 level and a recorded HOLD pin. */

#include "hal/power_io.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Resets the fake: KL15 UNKNOWN, HOLD low, no writes counted. */
void power_io_host_reset(void);
void power_io_host_set_kl15(hal_kl15_t level);
bool power_io_host_hold(void);
uint32_t power_io_host_hold_writes(void);

#ifdef __cplusplus
}
#endif

#endif /* HAL_HOST_POWER_IO_HOST_H */
