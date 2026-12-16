#ifndef FEATURES_VIBRATION_VIB_TASK_H
#define FEATURES_VIBRATION_VIB_TASK_H

/*
 * The vibration and spark task step (T88 slice 2, D-156 PROVISIONAL, QM). Portable: the H743 task
 * (cubemx/User/rt_tasks.c, RTCORE_VIB) and the host tests call vib_task_step() every
 * VIB_TASK_PERIOD_MS. Per step it drains both ADXL345 FIFOs and the spark capture ring through
 * services/vib_io, feeds vib_core (per sensor) and spark_core, computes the features when a 160-sample
 * hop is ready (the engine RPM of the last spark step feeds the engine sensor's orders only), and every
 * VIB_PUBLISH_PERIOD_MS publishes the latest features as one record on a services/snapshot.
 *
 * Why 10 ms and not 100 ms: the ADXL345 FIFO holds 32 entries = 20 ms at 1600 Hz and the data-ready
 * pins (PF9/PF10, PROVISIONAL) are not in the .ioc, so the task polls FIFO_STATUS; a 100 ms cycle would
 * lose 80 % of the samples. The 100 ms feature rate of D-156 is the publish period.
 *
 * QM and unsupervised: it reads sensors and writes only its own snapshot. It is created only when the
 * boot did not follow an unplanned reset (D-155, cubemx/User/rt_tasks.c). A failed sensor (wrong ID, bus
 * error, self-test) reports FAULT and is retried every VIB_RETRY_MS; a missing spark capture reports
 * UNAVAILABLE. Nothing here reaches the safety path (no CAN output, no E2E, no services/com).
 *
 * TODO (not in this slice): the platform.dbc frames 0x400-0x404 (VibrationEngine, VibrationSwingarm,
 * VibrationEngineOrders, SparkIgnition, ChargingRipple, D-156 item 3) are not released in vehicle-defs
 * yet. When the defs tag exists, the comms task reads the record with vib_task_snapshot_read() (its one
 * consumer call site), packs it with the generated functions and sends it at the gen/ cycle times.
 *
 * Tasks: vib_task_init() before the task runs; vib_task_step() in the vibration task only;
 * vib_task_snapshot_read() in one other task only (second-reader rule of services/snapshot).
 */

#include "features/spark/spark_core.h"
#include "features/vibration/vib_core.h"

#include <stdbool.h>
#include <stdint.h>

#define VIB_TASK_PERIOD_MS (10u)
#define VIB_PUBLISH_PERIOD_MS (100u)
#define VIB_RETRY_MS (1000u)

typedef struct {
    vib_features_t engine;
    vib_features_t swingarm;
    spark_out_t spark;
    uint32_t seq;            /* publishes since boot */
    uint32_t stamp_ms;       /* step time of the publish */
    uint32_t overruns[2];    /* FIFO overruns since boot: engine, swingarm */
    uint32_t sensor_faults[2];  /* init or bus failures since boot */
    uint32_t spark_lost;     /* capture stamps dropped by a full ring since boot */
    bool spark_configured;   /* the capture runs; false keeps SPARK_STATE UNAVAILABLE */
} vib_snapshot_t;

/* Boot, before the task runs. self_test: run the ADXL345 self-test at every sensor start (about 100 ms
 * blocked in the task, the lowest-priority QM work). */
void vib_task_init(bool self_test);

/* One step at kernel time now_ms (1 ms ticks). Bounded: at most 3 FIFO reads per sensor and 4 capture
 * reads per call. */
void vib_task_step(uint32_t now_ms);

/* The newest published record. True when it is new since the last call; *out is always a complete
 * record (all UNAVAILABLE before the first publish). */
bool vib_task_snapshot_read(vib_snapshot_t* out);

#endif /* FEATURES_VIBRATION_VIB_TASK_H */
