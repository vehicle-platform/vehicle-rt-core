#ifndef HAL_SPARK_CAPTURE_H
#define HAL_SPARK_CAPTURE_H

/*
 * Spark-pulse input capture (T88, D-156): TIM4 CH1 (SPARK_IN, PD12) stamps every conditioned ignition
 * pulse. HAL-free interface; only services/vib_io includes it (CI layering check), and only the
 * vibration task calls the consumer side (one consumer, no lock). The capture ISR of the port pushes
 * into a static ring (hal/spark_ring.h); the consumer drains it.
 *
 * Time base: a free-running 32-bit tick counter at hal_spark_tick_hz() (the 16-bit timer extended by
 * its overflow count in the port). Stamps and hal_spark_now() use it, wrap-safe by unsigned subtraction.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* True when the capture runs. False means "not configured": the image has no usable TIM4 CH1 capture
 * (the target port is a stub until the .ioc has the TIM4 interrupt and a prescaler for a slow tick),
 * and the spark state stays UNAVAILABLE. Safe to call again. */
bool hal_spark_init(void);

/* Tick rate of the stamps in Hz; 0 when not configured. */
uint32_t hal_spark_tick_hz(void);

/* The current tick (the clock of the stamps). 0 when not configured. */
uint32_t hal_spark_now(void);

/* Takes up to max stamps, oldest first. *lost is the number of pulses dropped by a full ring since the
 * last call. Bounded, never waits. Returns the count. */
uint32_t hal_spark_read(uint32_t* stamps, uint32_t max, uint32_t* lost);

#ifdef __cplusplus
}
#endif

#endif /* HAL_SPARK_CAPTURE_H */
