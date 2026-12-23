#ifndef FEATURES_SPARK_SPARK_CORE_H
#define FEATURES_SPARK_SPARK_CORE_H

/*
 * Pure spark-pulse (ignition lead clip) interval processing (T88, D-156). No HAL/RTOS:
 * the glue feeds the TIM input-capture timestamps through spark_core_on_pulse() (one call
 * per captured pulse, in capture order) and calls spark_core_step() at the 100 ms frame
 * rate. The outputs mirror platform.dbc 0x403 SparkIgnition (SPARK_*), unclamped.
 *
 * Time: uint32 timer ticks at tick_hz, wrap-safe (all differences are unsigned
 * subtractions; the step clock is compared as a signed difference, so a pulse stamped a
 * few ticks after `now` reads as no time elapsed).
 *
 * Limits (D-156 item 4): the clip sees ignition pulses, not combustion. SPARK_PULSES_PER_REV
 * is a build parameter: 1 = one pulse per revolution; the CL250 may fire a wasted spark
 * (1 per revolution) or once per cycle (1 per two revolutions). CONFIRM on the CL250
 * (D-156 item 4); for once per cycle pass 1 and double the result in the glue, or
 * extend this core with a revolutions-per-pulse term.
 *
 * Behaviour:
 *  - rpm = 60 * tick_hz / (median interval * pulses_per_rev); the median of the last
 *    SPARK_MEDIAN_N intervals (mean of the two middle ones for an even count).
 *  - Missed pulse: at a steady speed (ring holds >= SPARK_STEADY_MIN intervals and all lie
 *    within [median / 1.3, median * 1.3]) an interval longer than 1.5 x the median counts
 *    round(interval / median) - 1 missed pulses. Such an interval is not stored (it would
 *    pull the median and the CV); a gap longer than the stop timeout is a restart, not a
 *    miss, and clears the history. A second long interval in a row, or one longer than
 *    SPARK_MAX_MISS_RATIO x the median, is a speed change or a restart after noise: the history
 *    restarts from it, so the median follows the new speed (rpm reads STOPPED until
 *    SPARK_MIN_INTERVALS intervals are known again).
 *  - Lost stamps (spark_core_gap()): the interval across them is not judged or stored; the
 *    engine fired, only the capture missed it.
 *  - CV = standard deviation / mean of the stored intervals younger than one second, in
 *    percent (at most SPARK_HIST_N of them).
 *  - States: UNAVAILABLE until configured; STOPPED when no pulse came for the stop timeout
 *    or fewer than SPARK_MIN_INTERVALS intervals are known (rpm 0); FAULT when the median
 *    interval implies more than SPARK_MAX_RPM (noise or a broken conditioner; it clears
 *    by itself once real intervals fill the median window); VALID otherwise.
 *
 * Memory: static, one spark_core_t (about 2.3 KB). No heap, no recursion.
 */

#include <stdbool.h>
#include <stdint.h>

#ifndef SPARK_PULSES_PER_REV
#define SPARK_PULSES_PER_REV (1u) /* CONFIRM on the CL250, D-156 item 4 */
#endif

#define SPARK_MEDIAN_N (16u)
#define SPARK_HIST_N (256u)       /* interval history for the 1 s CV */
#define SPARK_MISS_EVENTS (32u)   /* missed-pulse events kept for the last-second count */
#define SPARK_MIN_INTERVALS (4u)  /* intervals needed before rpm is reported */
#define SPARK_STEADY_MIN (8u)     /* intervals needed before a miss can be judged */
#define SPARK_MAX_MISS_RATIO (8.5f) /* longer intervals are a restart, not dropouts */
#define SPARK_STOP_TIMEOUT_MS (500u)
#define SPARK_MAX_RPM (15000u)    /* above this a pulse rate is implausible (redline ~9500) */

typedef enum {
    SPARK_STATE_UNAVAILABLE = 0,
    SPARK_STATE_VALID = 1,
    SPARK_STATE_STOPPED = 2,
    SPARK_STATE_FAULT = 3
} spark_state_t;

typedef struct {
    spark_state_t state;
    float rpm;
    uint8_t missed_last_second; /* saturates at 255 */
    uint16_t missed_total;      /* since init, saturates at 65535 */
    float interval_cv_pct;
} spark_out_t;

typedef struct {
    uint32_t ts[SPARK_HIST_N];        /* pulse stamp of each stored interval */
    uint32_t interval[SPARK_HIST_N];
    uint32_t miss_ts[SPARK_MISS_EVENTS];
    uint16_t miss_n[SPARK_MISS_EVENTS];
    uint32_t tick_hz;
    uint32_t pulses_per_rev;
    uint32_t last_ts;
    uint16_t head;      /* next write index of the history */
    uint16_t count;     /* stored intervals, <= SPARK_HIST_N */
    uint16_t miss_head;
    uint16_t miss_count;
    uint16_t missed_total;
    bool configured;
    bool have_last;
    bool stopped;
    bool gap;          /* stamps were lost before the next pulse */
    bool last_dropout; /* the previous interval was counted as a dropout */
} spark_core_t;

/* tick_hz == 0 or pulses_per_rev == 0 leaves the core UNAVAILABLE. */
void spark_core_init(spark_core_t *s, uint32_t tick_hz, uint32_t pulses_per_rev);

/* One captured pulse at timer stamp ts_ticks. */
void spark_core_on_pulse(spark_core_t *s, uint32_t ts_ticks);

/* The capture lost stamps after the last pulse given to spark_core_on_pulse(). */
void spark_core_gap(spark_core_t *s);

/* Frame step at timer clock now_ticks. */
void spark_core_step(spark_core_t *s, uint32_t now_ticks, spark_out_t *out);

#endif /* FEATURES_SPARK_SPARK_CORE_H */
