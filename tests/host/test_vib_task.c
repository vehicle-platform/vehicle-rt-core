/*
 * L0 tests for features/vibration/vib_task (T88 slice 2, D-156) on the host fakes of both sensors and
 * the spark capture: synthetic sines through the whole chain (FIFO drain, vib_core, spark_core,
 * snapshot), a wrong sensor ID, a bus error and its retry, a FIFO overrun, and a spark capture that
 * is not configured.
 */
#include "features/vibration/vib_task.h"
#include "hal/adxl345_core.h"
#include "hal/host/adxl345_host.h"
#include "hal/host/spark_capture_host.h"
#include "services/vib_io.h"

#include <math.h>
#include <stdint.h>
#include <unity.h>

#define PI_F (3.14159265f)
#define FS_HZ (1600.0f)
#define PER_STEP (16u) /* 10 ms at 1600 Hz */

typedef struct {
    float amp_g;
    float f_hz;
    uint32_t n; /* samples produced so far */
} sine_t;

static sine_t sig[2];
static uint32_t now;
static uint32_t rng;
static vib_snapshot_t snap;

void setUp(void)
{
    adxl_host_reset();
    spark_host_reset();
    sig[0] = (sine_t){2.0f, 200.0f, 0u};
    sig[1] = (sine_t){1.0f, 100.0f, 0u};
    now = 1000u;
    rng = 1u;
    vib_task_init(true);
}

void tearDown(void) {}

/* 1 LSB of dither plus 1 g of gravity on z, so no axis is ever constant. */
static void feed_unit(hal_adxl_unit_t u, uint32_t n)
{
    for (uint32_t i = 0u; i < n; i++) {
        rng = (rng * 1664525u) + 1013904223u;
        const int16_t dith = (int16_t)((rng >> 24) & 1u);
        const float t = (float)sig[u].n / FS_HZ;
        const float x = (sig[u].amp_g / VIB_IO_G_PER_LSB) * sinf(2.0f * PI_F * sig[u].f_hz * t);
        (void)adxl_host_push(u, (int16_t)(lrintf(x) + dith), dith, (int16_t)(256 + dith));
        sig[u].n++;
    }
}

/* One 10 ms step: both sensors deliver 16 samples, the clock advances. spark_gen: pulse train. */
static uint32_t pulse_period_us;
static uint32_t next_pulse_us;

static void step(void)
{
    feed_unit(HAL_ADXL_ENGINE, PER_STEP);
    feed_unit(HAL_ADXL_SWINGARM, PER_STEP);
    now += 10u;
    spark_host_set_now(now * 1000u);
    while ((pulse_period_us != 0u) && ((int32_t)(next_pulse_us - (now * 1000u)) <= 0)) {
        (void)spark_host_pulse(next_pulse_us);
        next_pulse_us += pulse_period_us;
    }
    vib_task_step(now);
}

static void run_ms(uint32_t ms)
{
    for (uint32_t i = 0u; i < (ms / 10u); i++) {
        step();
    }
}

static void test_the_io_constants_match_the_driver(void)
{
    TEST_ASSERT_EQUAL_UINT32(ADXL345_ODR_HZ, VIB_IO_ODR_HZ);
    TEST_ASSERT_EQUAL_FLOAT(ADXL345_G_PER_LSB, VIB_IO_G_PER_LSB);
    TEST_ASSERT_EQUAL_INT(ADXL345_SAT_LSB, VIB_IO_SAT_LSB);
    TEST_ASSERT_EQUAL_UINT32(ADXL345_FIFO_DEPTH, VIB_IO_FIFO_DEPTH);
}

static void test_before_the_first_publish_everything_is_unavailable(void)
{
    TEST_ASSERT_FALSE(vib_task_snapshot_read(&snap));
    TEST_ASSERT_EQUAL(VIB_STATE_UNAVAILABLE, snap.engine.state);
    TEST_ASSERT_EQUAL(VIB_STATE_UNAVAILABLE, snap.swingarm.state);
    TEST_ASSERT_EQUAL(SPARK_STATE_UNAVAILABLE, snap.spark.state);
    TEST_ASSERT_EQUAL_UINT32(0u, snap.seq);
}

static void test_a_sine_on_each_sensor_gives_valid_features_at_the_right_frequency(void)
{
    run_ms(800u);
    TEST_ASSERT_TRUE(vib_task_snapshot_read(&snap));
    TEST_ASSERT_TRUE(adxl_host_last_self_test(HAL_ADXL_ENGINE));
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, snap.engine.state);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, snap.swingarm.state);
    TEST_ASSERT_FLOAT_WITHIN(3.2f, 200.0f, snap.engine.peak_freq_hz);
    TEST_ASSERT_FLOAT_WITHIN(3.2f, 100.0f, snap.swingarm.peak_freq_hz);
    /* amplitude A on x: RMS A / sqrt(2) in the time domain and in the peak bins */
    TEST_ASSERT_FLOAT_WITHIN(0.06f, 1.414f, snap.engine.rms_g[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.08f, 1.414f, snap.engine.peak_amp_g);
    TEST_ASSERT_FLOAT_WITHIN(0.04f, 0.707f, snap.swingarm.rms_g[0]);
    TEST_ASSERT_TRUE(snap.engine.band_mid_g > snap.engine.band_low_g); /* 200 Hz is in 100-300 Hz */
    TEST_ASSERT_TRUE(snap.swingarm.band_mid_g > 0.0f);
    TEST_ASSERT_EQUAL_UINT32(0u, snap.overruns[0] + snap.overruns[1]);
    TEST_ASSERT_EQUAL_UINT32(0u, snap.sensor_faults[0] + snap.sensor_faults[1]);
}

static void test_the_record_is_published_every_100_ms(void)
{
    run_ms(1000u);
    (void)vib_task_snapshot_read(&snap);
    TEST_ASSERT_UINT32_WITHIN(1u, 10u, snap.seq);
    TEST_ASSERT_TRUE(snap.stamp_ms <= now);
    TEST_ASSERT_TRUE((now - snap.stamp_ms) <= VIB_PUBLISH_PERIOD_MS);
}

static void test_a_wrong_sensor_id_is_a_fault_and_the_other_sensor_still_works(void)
{
    adxl_host_set_id(HAL_ADXL_ENGINE, 0x00u);
    run_ms(800u);
    TEST_ASSERT_TRUE(vib_task_snapshot_read(&snap));
    TEST_ASSERT_EQUAL(VIB_STATE_FAULT, snap.engine.state);
    TEST_ASSERT_EQUAL(VIB_ORDERS_FAULT, snap.engine.orders_state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, snap.engine.peak_amp_g);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, snap.swingarm.state);
    TEST_ASSERT_TRUE(snap.sensor_faults[0] >= 1u);
    TEST_ASSERT_EQUAL_UINT32(0u, snap.sensor_faults[1]);
}

static void test_a_failed_sensor_is_retried_each_second_and_recovers(void)
{
    adxl_host_set_id(HAL_ADXL_ENGINE, 0x00u);
    run_ms(500u);
    const uint32_t inits = adxl_host_init_count(HAL_ADXL_ENGINE);
    TEST_ASSERT_EQUAL_UINT32(1u, inits);
    adxl_host_set_id(HAL_ADXL_ENGINE, ADXL345_DEVID);
    run_ms(1200u); /* the retry comes 1 s after the failure, then the window needs 0.32 s */
    TEST_ASSERT_EQUAL_UINT32(2u, adxl_host_init_count(HAL_ADXL_ENGINE));
    sig[0].n = 0u;
    run_ms(600u);
    (void)vib_task_snapshot_read(&snap);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, snap.engine.state);
}

static void test_a_self_test_failure_is_a_fault(void)
{
    adxl_host_set_init_status(HAL_ADXL_SWINGARM, HAL_ADXL_SELFTEST_FAIL);
    run_ms(300u);
    (void)vib_task_snapshot_read(&snap);
    TEST_ASSERT_EQUAL(VIB_STATE_FAULT, snap.swingarm.state);
}

static void test_a_bus_error_while_running_is_a_fault(void)
{
    run_ms(800u);
    adxl_host_set_bus_error(HAL_ADXL_SWINGARM, true);
    run_ms(100u);
    (void)vib_task_snapshot_read(&snap);
    TEST_ASSERT_EQUAL(VIB_STATE_FAULT, snap.swingarm.state);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, snap.engine.state);
}

static void test_a_fifo_overrun_restarts_that_sensors_window(void)
{
    run_ms(800u);
    feed_unit(HAL_ADXL_ENGINE, 40u); /* more than the 32 the FIFO holds, nobody drains */
    now += 10u;
    vib_task_step(now);
    run_ms(0u);
    for (uint32_t i = 0u; i < 20u; i++) { /* only time passes, no new samples, until a publish */
        now += 10u;
        vib_task_step(now);
    }
    (void)vib_task_snapshot_read(&snap);
    TEST_ASSERT_EQUAL_UINT32(1u, snap.overruns[0]);
    TEST_ASSERT_EQUAL(VIB_STATE_UNAVAILABLE, snap.engine.state);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, snap.swingarm.state);
}

static void test_a_spark_capture_that_is_not_configured_stays_unavailable(void)
{
    spark_host_set_configured(false);
    vib_task_init(false);
    run_ms(800u);
    (void)vib_task_snapshot_read(&snap);
    TEST_ASSERT_FALSE(snap.spark_configured);
    TEST_ASSERT_EQUAL(SPARK_STATE_UNAVAILABLE, snap.spark.state);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, snap.engine.state);
    TEST_ASSERT_EQUAL(VIB_ORDERS_NO_RPM, snap.engine.orders_state);
    TEST_ASSERT_FALSE(adxl_host_last_self_test(HAL_ADXL_ENGINE));
}

static void test_spark_pulses_give_rpm_and_the_engine_orders(void)
{
    sig[0] = (sine_t){1.0f, 50.0f, 0u}; /* 1x of 3000 rpm */
    pulse_period_us = 20000u;           /* 50 pulses/s, one pulse per revolution */
    next_pulse_us = now * 1000u + pulse_period_us;
    run_ms(2000u);
    (void)vib_task_snapshot_read(&snap);
    pulse_period_us = 0u;
    TEST_ASSERT_TRUE(snap.spark_configured);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, snap.spark.state);
    TEST_ASSERT_FLOAT_WITHIN(30.0f, 3000.0f * (float)SPARK_PULSES_PER_REV, snap.spark.rpm);
    TEST_ASSERT_EQUAL(VIB_ORDERS_VALID, snap.engine.orders_state);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.707f, snap.engine.order_first_g);
    TEST_ASSERT_EQUAL(VIB_ORDERS_NO_RPM, snap.swingarm.orders_state); /* no orders on the swingarm */
}

static void test_a_full_capture_ring_is_not_a_misfire(void)
{
    pulse_period_us = 10000u;
    next_pulse_us = now * 1000u;
    run_ms(1000u);
    for (uint32_t i = 0u; i < 68u; i++) { /* the task gets no CPU for 0.68 s: the 64-slot ring loses a few */
        now += 10u;
        spark_host_set_now(now * 1000u);
        (void)spark_host_pulse(next_pulse_us);
        next_pulse_us += pulse_period_us;
    }
    run_ms(1000u);
    TEST_ASSERT_TRUE(vib_task_snapshot_read(&snap));
    TEST_ASSERT_TRUE(snap.spark_lost > 0u);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, snap.spark.state);
    TEST_ASSERT_EQUAL_UINT16(0u, snap.spark.missed_total);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_io_constants_match_the_driver);
    RUN_TEST(test_before_the_first_publish_everything_is_unavailable);
    RUN_TEST(test_a_sine_on_each_sensor_gives_valid_features_at_the_right_frequency);
    RUN_TEST(test_the_record_is_published_every_100_ms);
    RUN_TEST(test_a_wrong_sensor_id_is_a_fault_and_the_other_sensor_still_works);
    RUN_TEST(test_a_failed_sensor_is_retried_each_second_and_recovers);
    RUN_TEST(test_a_self_test_failure_is_a_fault);
    RUN_TEST(test_a_bus_error_while_running_is_a_fault);
    RUN_TEST(test_a_fifo_overrun_restarts_that_sensors_window);
    RUN_TEST(test_a_spark_capture_that_is_not_configured_stays_unavailable);
    RUN_TEST(test_spark_pulses_give_rpm_and_the_engine_orders);
    RUN_TEST(test_a_full_capture_ring_is_not_a_misfire);
    return UNITY_END();
}
