#ifndef HAL_SPARK_RING_H
#define HAL_SPARK_RING_H

/*
 * Single-producer / single-consumer ring of capture stamps (T88, D-156): the producer is the input
 * capture ISR of the target port (or the host fake), the consumer the vibration task. Free-running
 * head/tail counters through hal/hal_atomic.h, no lock, no heap, every call bounded. A full ring drops
 * the new stamp and counts it (the consumer reads the count); it never overwrites unread stamps.
 */

#include "hal/hal_atomic.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SPARK_RING_SLOTS 64u /* power of two: 0.64 s of pulses at 100 Hz (a 6000 rpm single-cylinder wasted spark) */

typedef struct {
    uint32_t ts[SPARK_RING_SLOTS];
    hal_atomic_u32_t head; /* consumer */
    hal_atomic_u32_t tail; /* producer */
    hal_atomic_u32_t lost; /* producer: dropped stamps since init */
    uint32_t lost_seen;    /* consumer: the part of lost already reported */
} spark_ring_t;

/* Before the producer and the consumer run. */
void spark_ring_init(spark_ring_t* r);

/* Producer (ISR): false when the ring is full (counted in lost). */
bool spark_ring_push(spark_ring_t* r, uint32_t stamp);

/* Consumer: up to max stamps, oldest first; *lost receives the drops since the previous call. */
uint32_t spark_ring_pop(spark_ring_t* r, uint32_t* out, uint32_t max, uint32_t* lost);

#ifdef __cplusplus
}
#endif

#endif /* HAL_SPARK_RING_H */
