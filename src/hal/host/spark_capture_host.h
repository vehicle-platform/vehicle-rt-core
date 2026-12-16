#ifndef HAL_HOST_SPARK_CAPTURE_HOST_H
#define HAL_HOST_SPARK_CAPTURE_HOST_H

/*
 * Host implementation of hal/spark_capture.h (D-034): the same ring (hal/spark_ring) as the target's
 * capture ISR, filled by tests, with a settable clock and a "not configured" switch. Single thread.
 */

#include "hal/spark_capture.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Configured (default true), tick rate 1 MHz, clock 0, empty ring. */
void spark_host_reset(void);

/* false: hal_spark_init() returns false and every other call reports "not configured". */
void spark_host_set_configured(bool configured);

void spark_host_set_tick_hz(uint32_t hz);
void spark_host_set_now(uint32_t ticks);

/* The capture ISR's push; false when the ring is full (counted as lost). */
bool spark_host_pulse(uint32_t stamp);

#ifdef __cplusplus
}
#endif

#endif /* HAL_HOST_SPARK_CAPTURE_HOST_H */
