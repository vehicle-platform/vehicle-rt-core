#include "features/spark/spark_core.h"

#include <math.h>
#include <string.h>

#define SPARK_HIST_MASK (SPARK_HIST_N - 1u)
_Static_assert((SPARK_HIST_N & (SPARK_HIST_N - 1u)) == 0u, "history size is a power of two");
_Static_assert(SPARK_HIST_N <= 65535u, "history indices are 16 bit");
_Static_assert(SPARK_MEDIAN_N <= SPARK_HIST_N, "median window fits the history");

#define MS_PER_S (1000u)

static uint32_t stop_timeout_ticks(const spark_core_t *s)
{
    return (s->tick_hz / MS_PER_S) * SPARK_STOP_TIMEOUT_MS;
}

/* Shortest interval a plausible engine speed can produce. */
static uint32_t min_interval_ticks(const spark_core_t *s)
{
    const uint32_t per_rev = (s->tick_hz * 60u) / SPARK_MAX_RPM;
    return per_rev / s->pulses_per_rev;
}

void spark_core_init(spark_core_t *s, uint32_t tick_hz, uint32_t pulses_per_rev)
{
    (void)memset(s, 0, sizeof(*s));
    s->tick_hz = tick_hz;
    s->pulses_per_rev = pulses_per_rev;
    s->configured = (tick_hz >= MS_PER_S) && (pulses_per_rev > 0u);
}

/* Interval of age i (0 = newest) from the history. */
static uint32_t hist_interval(const spark_core_t *s, uint32_t i)
{
    return s->interval[(((uint32_t)s->head) + SPARK_HIST_N - 1u - i) & SPARK_HIST_MASK];
}

static uint32_t hist_ts(const spark_core_t *s, uint32_t i)
{
    return s->ts[(((uint32_t)s->head) + SPARK_HIST_N - 1u - i) & SPARK_HIST_MASK];
}

/* Copy the newest up-to-SPARK_MEDIAN_N intervals sorted (insertion sort); returns the count. */
static uint32_t sorted_recent(const spark_core_t *s, uint32_t sorted[SPARK_MEDIAN_N])
{
    const uint32_t n = (s->count < SPARK_MEDIAN_N) ? s->count : SPARK_MEDIAN_N;
    for (uint32_t i = 0u; i < n; i++) {
        const uint32_t v = hist_interval(s, i);
        uint32_t j = i;
        while ((j > 0u) && (sorted[j - 1u] > v)) {
            sorted[j] = sorted[j - 1u];
            j--;
        }
        sorted[j] = v;
    }
    return n;
}

static uint32_t median_of_sorted(const uint32_t sorted[SPARK_MEDIAN_N], uint32_t n)
{
    uint32_t med = 0u;
    if (n > 0u) {
        if ((n % 2u) == 1u) {
            med = sorted[n / 2u];
        } else {
            med = sorted[(n / 2u) - 1u] + ((sorted[n / 2u] - sorted[(n / 2u) - 1u]) / 2u);
        }
    }
    return med;
}

/* Steady: enough intervals and every recent one within 1.3x of the median. */
static bool is_steady(const uint32_t sorted[SPARK_MEDIAN_N], uint32_t n, uint32_t med)
{
    bool ok = false;
    if ((n >= SPARK_STEADY_MIN) && (med > 0u)) {
        const float m = (float)med;
        ok = ((((float)sorted[0]) * 1.3f) >= m) && (((float)sorted[n - 1u]) <= (m * 1.3f));
    }
    return ok;
}

static void add_miss(spark_core_t *s, uint32_t ts, uint32_t missed)
{
    const uint32_t total = ((uint32_t)s->missed_total) + missed;
    s->missed_total = (uint16_t)((total > 65535u) ? 65535u : total);
    s->miss_ts[s->miss_head] = ts;
    s->miss_n[s->miss_head] = (uint16_t)((missed > 65535u) ? 65535u : missed);
    s->miss_head = (uint16_t)((((uint32_t)s->miss_head) + 1u) % SPARK_MISS_EVENTS);
    if (s->miss_count < SPARK_MISS_EVENTS) {
        s->miss_count++;
    }
}

static void store_interval(spark_core_t *s, uint32_t ts, uint32_t interval)
{
    s->ts[s->head] = ts;
    s->interval[s->head] = interval;
    s->head = (uint16_t)((((uint32_t)s->head) + 1u) & SPARK_HIST_MASK);
    if (s->count < SPARK_HIST_N) {
        s->count++;
    }
}

static void clear_history(spark_core_t *s)
{
    s->count = 0u;
    s->head = 0u;
    s->last_dropout = false;
}

/*
 * Handle one interval against the current median. A dropout (steady speed, interval
 * > 1.5 x median, at most SPARK_MAX_MISS_RATIO x) is counted and not stored. A second
 * long interval in a row, or one beyond the ratio, is a speed change or a restart after
 * noise, not a dropout: the history restarts from this interval (otherwise the median
 * would never follow the new speed).
 */
static void handle_interval(spark_core_t *s, uint32_t ts, uint32_t interval)
{
    uint32_t sorted[SPARK_MEDIAN_N];
    const uint32_t n = sorted_recent(s, sorted);
    const uint32_t med = median_of_sorted(sorted, n);
    if (is_steady(sorted, n, med) && (((float)interval) > (1.5f * (float)med))) {
        const float ratio = ((float)interval) / (float)med;
        if (s->last_dropout || (ratio > SPARK_MAX_MISS_RATIO)) {
            clear_history(s);
            store_interval(s, ts, interval);
        } else {
            add_miss(s, ts, ((uint32_t)(ratio + 0.5f)) - 1u);
            s->last_dropout = true;
        }
    } else {
        s->last_dropout = false;
        store_interval(s, ts, interval);
    }
}

void spark_core_on_pulse(spark_core_t *s, uint32_t ts_ticks)
{
    if (!s->configured) {
        return;
    }
    if (s->have_last && !s->gap) {
        const uint32_t interval = ts_ticks - s->last_ts; /* wrap-safe */
        if (interval > stop_timeout_ticks(s)) {
            clear_history(s); /* restart after a stop: the old speed says nothing */
        } else {
            handle_interval(s, ts_ticks, interval);
        }
    }
    s->last_ts = ts_ticks;
    s->have_last = true;
    s->gap = false;
    s->stopped = false;
}

void spark_core_gap(spark_core_t *s)
{
    s->gap = true;
    s->last_dropout = false;
}

/* Forgets misses older than one second. Without it an old one would look new again when the
 * tick counter comes round to its stamp (71.6 min at 1 MHz). */
static void drop_old_misses(spark_core_t *s, uint32_t now)
{
    bool old = true;
    while ((s->miss_count > 0u) && old) {
        const uint32_t oldest = (((uint32_t)s->miss_head) + SPARK_MISS_EVENTS - s->miss_count) % SPARK_MISS_EVENTS;
        const uint32_t diff = now - s->miss_ts[oldest];
        old = ((int32_t)diff) > (int32_t)s->tick_hz;
        if (old) {
            s->miss_count--;
        }
    }
}

/* Sum of the kept misses; drop_old_misses() left only those of the last second. */
static uint8_t missed_in_last_second(const spark_core_t *s)
{
    uint32_t sum = 0u;
    for (uint32_t i = 1u; i <= s->miss_count; i++) {
        sum += s->miss_n[(((uint32_t)s->miss_head) + SPARK_MISS_EVENTS - i) % SPARK_MISS_EVENTS];
    }
    return (uint8_t)((sum > 255u) ? 255u : sum);
}

/* CV in percent over the stored intervals younger than one second. */
static float interval_cv(const spark_core_t *s, uint32_t now)
{
    uint32_t n = 0u;
    float sum = 0.0f;
    float cv = 0.0f;
    for (uint32_t i = 0u; i < s->count; i++) {
        const uint32_t diff = now - hist_ts(s, i);
        if (((int32_t)diff) > (int32_t)s->tick_hz) {
            break; /* newest first, so everything after is older */
        }
        sum += (float)hist_interval(s, i);
        n++;
    }
    if (n >= 2u) {
        const float mean = sum / (float)n;
        float ss = 0.0f;
        for (uint32_t i = 0u; i < n; i++) {
            const float d = ((float)hist_interval(s, i)) - mean;
            ss += d * d;
        }
        cv = (mean > 0.0f) ? (100.0f * sqrtf(ss / (float)n) / mean) : 0.0f;
    }
    return cv;
}

static void fill_valid(const spark_core_t *s, uint32_t now, uint32_t med, spark_out_t *out)
{
    out->rpm = (60.0f * (float)s->tick_hz) / ((float)med * (float)s->pulses_per_rev);
    out->interval_cv_pct = interval_cv(s, now);
}

void spark_core_step(spark_core_t *s, uint32_t now_ticks, spark_out_t *out)
{
    (void)memset(out, 0, sizeof(*out));
    if (!s->configured) {
        out->state = SPARK_STATE_UNAVAILABLE;
        return;
    }
    out->missed_total = s->missed_total;
    drop_old_misses(s, now_ticks);
    const uint32_t since_pulse = now_ticks - s->last_ts;
    if (s->have_last && (((int32_t)since_pulse) > (int32_t)stop_timeout_ticks(s))) {
        s->stopped = true;
    }
    uint32_t sorted[SPARK_MEDIAN_N];
    const uint32_t n = sorted_recent(s, sorted);
    const uint32_t med = median_of_sorted(sorted, n);
    out->state = SPARK_STATE_STOPPED;
    if (!s->stopped && s->have_last && (n >= SPARK_MIN_INTERVALS) && (med > 0u)) {
        out->missed_last_second = missed_in_last_second(s);
        if (med < min_interval_ticks(s)) {
            out->state = SPARK_STATE_FAULT;
        } else {
            out->state = SPARK_STATE_VALID;
            fill_valid(s, now_ticks, med, out);
        }
    }
}
