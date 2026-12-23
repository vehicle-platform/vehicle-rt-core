#include "features/vibration/vib_task.h"

#include "services/snapshot.h"
#include "services/vib_io.h"

#include <string.h>

#define DRAIN_PASSES 3u   /* 3 x 32 entries: 60 ms of data per step, far above the 16 a 10 ms step finds */
#define SPARK_BATCH 16u
#define SPARK_PASSES 4u
#define UNITS ((uint32_t)VIB_IO_UNITS)

_Static_assert((VIB_PUBLISH_PERIOD_MS % VIB_TASK_PERIOD_MS) == 0u, "the publish period is whole task steps");

/* Wrap-safe "now has reached at" for 1 ms tick counters (a difference below half the range). */
static bool reached(uint32_t now_ms, uint32_t at_ms)
{
    const uint32_t elapsed = now_ms - at_ms;
    return elapsed < 0x80000000u;
}

typedef enum { SENSOR_NEW = 0, SENSOR_OK, SENSOR_FAULT } sensor_state_t;

typedef struct {
    sensor_state_t state;
    uint32_t retry_at_ms;
} sensor_t;

static vib_core_t vib_cores[2];
static spark_core_t vib_spark;
static sensor_t vib_sensors[2];
static vib_features_t vib_feat[2];
static spark_out_t vib_spark_out;
static vib_snapshot_t vib_counters; /* the counters and flags kept between publishes */
static vib_snapshot_t vib_slots[SNAPSHOT_SLOTS];
static snapshot_t vib_snap;
static uint32_t vib_next_publish_ms;
static bool vib_started;
static bool vib_want_self_test;

static void fault_features(vib_features_t* f)
{
    (void)memset(f, 0, sizeof(*f));
    f->state = VIB_STATE_FAULT;
    f->orders_state = VIB_ORDERS_FAULT;
}

static void unavailable_features(vib_features_t* f)
{
    (void)memset(f, 0, sizeof(*f));
    f->state = VIB_STATE_UNAVAILABLE;
    f->orders_state = VIB_ORDERS_UNAVAILABLE;
}

static void sensor_failed(uint32_t u, uint32_t now_ms)
{
    vib_sensors[u].state = SENSOR_FAULT;
    vib_sensors[u].retry_at_ms = now_ms + VIB_RETRY_MS;
    vib_counters.sensor_faults[u]++;
    fault_features(&vib_feat[u]);
}

static void sensor_start(uint32_t u, uint32_t now_ms)
{
    const vib_io_status_t s = vib_io_accel_init((vib_io_unit_t)u, vib_want_self_test);
    if (s == VIB_IO_OK) {
        vib_sensors[u].state = SENSOR_OK;
        vib_core_init(&vib_cores[u], VIB_IO_G_PER_LSB, (int16_t)VIB_IO_SAT_LSB);
        unavailable_features(&vib_feat[u]);
    } else {
        sensor_failed(u, now_ms);
    }
}

static void drain_sensor(uint32_t u, uint32_t now_ms)
{
    int16_t buf[VIB_IO_FIFO_DEPTH][3];
    bool more = true;
    for (uint32_t pass = 0u; (pass < DRAIN_PASSES) && more; pass++) {
        uint32_t n = 0u;
        const vib_io_status_t s = vib_io_accel_read((vib_io_unit_t)u, buf, VIB_IO_FIFO_DEPTH, &n);
        if ((s == VIB_IO_OK) || (s == VIB_IO_OVERRUN)) {
            if (s == VIB_IO_OVERRUN) {
                /* Samples are missing before these: a window across the gap would smear, restart it. */
                vib_counters.overruns[u]++;
                vib_core_init(&vib_cores[u], VIB_IO_G_PER_LSB, (int16_t)VIB_IO_SAT_LSB);
                unavailable_features(&vib_feat[u]);
            }
            /* The explicit conversion to pointer-to-const-array: gcc -pedantic (before C23) refuses the implicit one. */
            vib_core_push(&vib_cores[u], (const int16_t(*)[3])buf, n);
            /* A pass that did not fill the buffer emptied the FIFO: stop, so a normal step costs one pass. */
            more = (n >= VIB_IO_FIFO_DEPTH);
        } else {
            more = false;
            if (s != VIB_IO_EMPTY) {
                sensor_failed(u, now_ms);
            }
        }
    }
}

static void drain_spark(void)
{
    uint32_t stamps[SPARK_BATCH];
    uint32_t lost_total = 0u;
    bool more = true;
    for (uint32_t pass = 0u; (pass < SPARK_PASSES) && more; pass++) {
        uint32_t lost = 0u;
        const uint32_t n = vib_io_spark_read(stamps, SPARK_BATCH, &lost);
        lost_total += lost;
        for (uint32_t i = 0u; i < n; i++) {
            spark_core_on_pulse(&vib_spark, stamps[i]);
        }
        more = (n == SPARK_BATCH);
    }
    if (lost_total > 0u) {
        /* The ring drops the newest stamps, so the hole is behind the full ring just drained. */
        vib_counters.spark_lost += lost_total;
        spark_core_gap(&vib_spark);
    }
}

static void first_step(uint32_t now_ms)
{
    vib_counters.spark_configured = vib_io_spark_init();
    spark_core_init(&vib_spark, vib_io_spark_tick_hz(), SPARK_PULSES_PER_REV);
    for (uint32_t u = 0u; u < UNITS; u++) {
        sensor_start(u, now_ms);
    }
    vib_next_publish_ms = now_ms + VIB_PUBLISH_PERIOD_MS;
    vib_started = true;
}

static void publish(uint32_t now_ms)
{
    if (vib_counters.spark_configured) {
        spark_core_step(&vib_spark, vib_io_spark_now(), &vib_spark_out);
    }
    vib_snapshot_t* r = &vib_slots[snapshot_write_index(&vib_snap)];
    vib_counters.seq++;
    vib_counters.stamp_ms = now_ms;
    *r = vib_counters;
    r->engine = vib_feat[0];
    r->swingarm = vib_feat[1];
    r->spark = vib_spark_out;
    snapshot_publish(&vib_snap);
    vib_next_publish_ms += VIB_PUBLISH_PERIOD_MS;
    if (reached(now_ms, vib_next_publish_ms)) {
        vib_next_publish_ms = now_ms + VIB_PUBLISH_PERIOD_MS; /* overran: no burst of catch-up records */
    }
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 task glue (own scan unit) */
void vib_task_init(bool self_test)
{
    (void)memset(vib_cores, 0, sizeof(vib_cores));
    (void)memset(&vib_spark, 0, sizeof(vib_spark));
    (void)memset(vib_sensors, 0, sizeof(vib_sensors));
    (void)memset(&vib_counters, 0, sizeof(vib_counters));
    (void)memset(vib_slots, 0, sizeof(vib_slots));
    (void)memset(&vib_spark_out, 0, sizeof(vib_spark_out));
    for (uint32_t u = 0u; u < UNITS; u++) {
        unavailable_features(&vib_feat[u]);
        vib_core_init(&vib_cores[u], 0.0f, 0); /* permanently UNAVAILABLE until the sensor starts */
    }
    spark_core_init(&vib_spark, 0u, SPARK_PULSES_PER_REV);
    for (uint32_t i = 0u; i < (uint32_t)SNAPSHOT_SLOTS; i++) {
        unavailable_features(&vib_slots[i].engine);
        unavailable_features(&vib_slots[i].swingarm);
    }
    snapshot_init(&vib_snap);
    vib_next_publish_ms = 0u;
    vib_started = false;
    vib_want_self_test = self_test;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 task glue (own scan unit) */
void vib_task_step(uint32_t now_ms)
{
    if (!vib_started) {
        first_step(now_ms);
    }
    for (uint32_t u = 0u; u < UNITS; u++) {
        if ((vib_sensors[u].state == SENSOR_FAULT) && reached(now_ms, vib_sensors[u].retry_at_ms)) {
            sensor_start(u, now_ms);
        }
        if (vib_sensors[u].state == SENSOR_OK) {
            drain_sensor(u, now_ms);
        }
    }
    if (vib_counters.spark_configured) {
        drain_spark();
    }
    /* The engine orders need the RPM of the last spark step; the swingarm frame has no orders. */
    const float rpm = (vib_spark_out.state == SPARK_STATE_VALID) ? vib_spark_out.rpm : 0.0f;
    for (uint32_t u = 0u; u < UNITS; u++) {
        if ((vib_sensors[u].state == SENSOR_OK) && vib_core_hop_ready(&vib_cores[u])) {
            vib_core_compute(&vib_cores[u], (u == 0u) ? rpm : 0.0f, &vib_feat[u]);
        }
    }
    if (reached(now_ms, vib_next_publish_ms)) {
        publish(now_ms);
    }
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: the CAN sender (a later slice) and the host tests call it */
bool vib_task_snapshot_read(vib_snapshot_t* out)
{
    uint8_t i = 0u;
    const bool fresh = snapshot_read_index(&vib_snap, &i);
    *out = vib_slots[i];
    return fresh;
}
