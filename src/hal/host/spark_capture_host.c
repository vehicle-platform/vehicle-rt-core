#include "hal/host/spark_capture_host.h"

#include "hal/spark_ring.h"

static spark_ring_t ring;
static bool configured = true;
static bool started;
static uint32_t tick_hz = 1000000u;
static uint32_t now_ticks;

void spark_host_reset(void)
{
    spark_ring_init(&ring);
    configured = true;
    started = false;
    tick_hz = 1000000u;
    now_ticks = 0u;
}

void spark_host_set_configured(bool c)
{
    configured = c;
}

void spark_host_set_tick_hz(uint32_t hz)
{
    tick_hz = hz;
}

void spark_host_set_now(uint32_t ticks)
{
    now_ticks = ticks;
}

bool spark_host_pulse(uint32_t stamp)
{
    return started && spark_ring_push(&ring, stamp);
}

bool hal_spark_init(void)
{
    started = configured;
    return started;
}

uint32_t hal_spark_tick_hz(void)
{
    return started ? tick_hz : 0u;
}

uint32_t hal_spark_now(void)
{
    return started ? now_ticks : 0u;
}

uint32_t hal_spark_read(uint32_t* stamps, uint32_t max, uint32_t* lost)
{
    if (!started) {
        *lost = 0u;
        return 0u;
    }
    return spark_ring_pop(&ring, stamps, max, lost);
}
