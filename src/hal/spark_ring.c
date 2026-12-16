#include "hal/spark_ring.h"

_Static_assert((SPARK_RING_SLOTS & (SPARK_RING_SLOTS - 1u)) == 0u, "SPARK_RING_SLOTS is a power of two");

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the capture port (own scan unit) */
void spark_ring_init(spark_ring_t* r)
{
    for (uint32_t i = 0u; i < SPARK_RING_SLOTS; i++) {
        r->ts[i] = 0u;
    }
    hal_atomic_u32_store(&r->head, 0u);
    hal_atomic_u32_store(&r->tail, 0u);
    hal_atomic_u32_store(&r->lost, 0u);
    r->lost_seen = 0u;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the capture port (own scan unit) */
bool spark_ring_push(spark_ring_t* r, uint32_t stamp)
{
    const uint32_t tail = hal_atomic_u32_load(&r->tail);
    const uint32_t head = hal_atomic_u32_load(&r->head);
    if ((tail - head) >= SPARK_RING_SLOTS) {
        hal_atomic_u32_store(&r->lost, hal_atomic_u32_load(&r->lost) + 1u); /* producer-only writer */
        return false;
    }
    r->ts[tail & (SPARK_RING_SLOTS - 1u)] = stamp;
    hal_atomic_u32_store(&r->tail, tail + 1u); /* release: the stamp is visible before the tail */
    return true;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the capture port (own scan unit) */
uint32_t spark_ring_pop(spark_ring_t* r, uint32_t* out, uint32_t max, uint32_t* lost)
{
    const uint32_t tail = hal_atomic_u32_load(&r->tail);
    uint32_t head = hal_atomic_u32_load(&r->head);
    uint32_t n = 0u;
    while ((head != tail) && (n < max)) {
        out[n] = r->ts[head & (SPARK_RING_SLOTS - 1u)];
        head++;
        n++;
    }
    hal_atomic_u32_store(&r->head, head);
    const uint32_t lost_now = hal_atomic_u32_load(&r->lost);
    *lost = lost_now - r->lost_seen;
    r->lost_seen = lost_now;
    return n;
}
