/* L0 tests for features/spark/spark_core (T88, D-156): rpm, missed pulses, stop, fault, CV. */
#include "features/spark/spark_core.h"

#include <stdint.h>
#include <unity.h>

#define HZ (1000000u) /* 1 MHz ticks */

static spark_core_t sc;
static spark_out_t out;

void setUp(void) { spark_core_init(&sc, HZ, 1u); }
void tearDown(void) {}

/* Feed n pulses spaced `period` ticks from ts; returns the stamp of the last pulse. */
static uint32_t feed(uint32_t ts, uint32_t period, uint32_t n)
{
    uint32_t t = ts;
    for (uint32_t i = 0u; i < n; i++) {
        spark_core_on_pulse(&sc, t);
        t += period;
    }
    return t - period;
}

#define P3000 (20000u) /* 3000 rpm at 1 pulse/rev = 20 ms */

void test_unconfigured_is_unavailable(void)
{
    spark_core_init(&sc, 0u, 1u);
    spark_core_on_pulse(&sc, 100u);
    spark_core_step(&sc, 200u, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_UNAVAILABLE, out.state);
    spark_core_init(&sc, HZ, 0u);
    spark_core_step(&sc, 200u, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_UNAVAILABLE, out.state);
}

void test_no_pulses_is_stopped(void)
{
    spark_core_step(&sc, 1000u, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_STOPPED, out.state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.rpm);
}

void test_steady_3000_rpm(void)
{
    const uint32_t last = feed(5000u, P3000, 40u);
    spark_core_step(&sc, last + 1000u, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, out.rpm); /* 0.5 % */
    TEST_ASSERT_EQUAL_UINT8(0u, out.missed_last_second);
    TEST_ASSERT_EQUAL_UINT16(0u, out.missed_total);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, out.interval_cv_pct);
}

void test_pulses_per_rev_two(void)
{
    spark_core_init(&sc, HZ, 2u);
    const uint32_t last = feed(0u, 10000u, 40u); /* 100 pulses/s = 3000 rpm at 2/rev */
    spark_core_step(&sc, last, &out);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, out.rpm);
}

void test_few_intervals_not_yet_valid(void)
{
    const uint32_t last = feed(0u, P3000, SPARK_MIN_INTERVALS); /* only 3 intervals */
    spark_core_step(&sc, last, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_STOPPED, out.state);
    spark_core_on_pulse(&sc, last + P3000);
    spark_core_step(&sc, last + P3000, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
}

void test_one_dropped_pulse_counts_one(void)
{
    uint32_t t = feed(0u, P3000, 30u);
    t += P3000; /* the pulse at t is missing */
    spark_core_on_pulse(&sc, t + P3000);
    t += P3000;
    t = feed(t + P3000, P3000, 10u);
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL_UINT8(1u, out.missed_last_second);
    TEST_ASSERT_EQUAL_UINT16(1u, out.missed_total);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, out.rpm);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
}

void test_two_consecutive_drops_count_two(void)
{
    uint32_t t = feed(0u, P3000, 30u);
    spark_core_on_pulse(&sc, t + (3u * P3000));
    t += 3u * P3000;
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL_UINT8(2u, out.missed_last_second);
    TEST_ASSERT_EQUAL_UINT16(2u, out.missed_total);
}

void test_missed_last_second_ages_out_total_stays(void)
{
    uint32_t t = feed(0u, P3000, 30u);
    spark_core_on_pulse(&sc, t + (2u * P3000));
    t += 2u * P3000;
    t = feed(t + P3000, P3000, 80u); /* > 1.5 s of steady pulses afterwards */
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL_UINT8(0u, out.missed_last_second);
    TEST_ASSERT_EQUAL_UINT16(1u, out.missed_total);
}

void test_tick_counter_wraparound(void)
{
    const uint32_t start = 0xFFFFFF00u - (20u * P3000);
    uint32_t t = feed(start, P3000, 40u); /* crosses 2^32 */
    TEST_ASSERT_TRUE(t < start);          /* it really wrapped */
    spark_core_step(&sc, t + 500u, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, out.rpm);
    /* a dropped pulse right across the wrap counts as one */
    spark_core_on_pulse(&sc, t + (2u * P3000));
    t += 2u * P3000;
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL_UINT16(1u, out.missed_total);
}

void test_stop_timeout(void)
{
    const uint32_t last = feed(0u, P3000, 30u);
    spark_core_step(&sc, last + 400000u, &out); /* 0.4 s: still within the timeout */
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    spark_core_step(&sc, last + 600000u, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_STOPPED, out.state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.rpm);
}

void test_restart_after_stop_is_not_a_miss(void)
{
    uint32_t last = feed(0u, P3000, 30u);
    spark_core_step(&sc, last + 3000000u, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_STOPPED, out.state);
    last = feed(last + 3000000u, 40000u, 20u); /* cranking at 1500 rpm */
    spark_core_step(&sc, last, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT16(0u, out.missed_total);
    TEST_ASSERT_FLOAT_WITHIN(8.0f, 1500.0f, out.rpm);
}

void test_noise_burst_is_fault_then_recovers(void)
{
    uint32_t last = feed(0u, P3000, 30u);
    last = feed(last + 100u, 100u, 40u); /* 600 000 rpm equivalent */
    spark_core_step(&sc, last, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.rpm);
    last = feed(last + P3000, P3000, 40u);
    spark_core_step(&sc, last, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
}

void test_speed_drop_is_not_endless_dropouts(void)
{
    uint32_t t = feed(0u, 12000u, 30u); /* 5000 rpm */
    t = feed(t + 40000u, 40000u, 20u);  /* sudden 1500 rpm */
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(8.0f, 1500.0f, out.rpm);
    TEST_ASSERT_TRUE(out.missed_total <= 2u);
}

void test_single_glitch_does_not_disturb(void)
{
    uint32_t t = feed(0u, P3000, 30u);
    spark_core_on_pulse(&sc, t + 3000u); /* glitch 3 ms after a pulse */
    spark_core_on_pulse(&sc, t + P3000);
    t = feed(t + (2u * P3000), P3000, 10u);
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, out.rpm);
    TEST_ASSERT_EQUAL_UINT16(0u, out.missed_total);
}

void test_cv_of_jittered_train(void)
{
    /* intervals alternate 18 ms / 22 ms: mean 20 ms, sigma 2 ms, CV 10 % */
    uint32_t t = 0u;
    for (uint32_t i = 0u; i < 40u; i++) {
        spark_core_on_pulse(&sc, t);
        t += ((i % 2u) == 0u) ? 18000u : 22000u;
    }
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 10.0f, out.interval_cv_pct);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, out.rpm);
    TEST_ASSERT_EQUAL_UINT16(0u, out.missed_total);
}

void test_cv_uses_only_the_last_second(void)
{
    uint32_t t = 0u;
    for (uint32_t i = 0u; i < 40u; i++) { /* rough first, 0.8 s */
        spark_core_on_pulse(&sc, t);
        t += ((i % 2u) == 0u) ? 15000u : 25000u;
    }
    t = feed(t, P3000, 70u); /* then a clean 1.4 s */
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, out.interval_cv_pct);
}

void test_long_gaps_are_restarts_not_misses(void)
{
    uint32_t t = feed(0u, P3000, 30u);
    for (uint32_t i = 0u; i < 80u; i++) {
        spark_core_on_pulse(&sc, t + (400u * P3000)); /* 400 periods = 8 s: a restart, not a miss */
        t += 400u * P3000;
        t = feed(t + P3000, P3000, 30u);
    }
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL_UINT16(0u, out.missed_total);
}

void test_missed_counts_accumulate_to_300(void)
{
    /* 200 intervals of 1 missed pulse each need steady speed in between: drop every 12th */
    uint32_t t = feed(0u, P3000, 30u);
    for (uint32_t i = 0u; i < 300u; i++) {
        spark_core_on_pulse(&sc, t + (2u * P3000));
        t += 2u * P3000;
        t = feed(t + P3000, P3000, 11u);
    }
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL_UINT16(300u, out.missed_total);
    TEST_ASSERT_TRUE(out.missed_last_second <= 255u);
}

void test_lost_stamps_are_not_missed_pulses(void)
{
    uint32_t t = feed(0u, P3000, 30u);
    spark_core_gap(&sc);
    t = feed(t + (4u * P3000), P3000, 1u); /* 3 stamps lost by the capture */
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 3000.0f, out.rpm);
    TEST_ASSERT_EQUAL_UINT16(0u, out.missed_total);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, out.interval_cv_pct);
    spark_core_on_pulse(&sc, t + (2u * P3000)); /* the next interval is judged again */
    spark_core_step(&sc, t + (2u * P3000), &out);
    TEST_ASSERT_EQUAL_UINT16(1u, out.missed_total);
}

void test_a_miss_does_not_come_back_when_the_counter_wraps(void)
{
    uint32_t t = feed(0u, P3000, 30u);
    t = feed(t + (2u * P3000), P3000, 1u);
    const uint32_t miss = t;
    spark_core_step(&sc, t, &out);
    TEST_ASSERT_EQUAL_UINT8(1u, out.missed_last_second);
    uint32_t steps = 0u;
    do { /* one lap of the 32-bit counter, 71.6 min, a step every 10 pulses */
        t = feed(t + P3000, P3000, 10u);
        spark_core_step(&sc, t, &out);
        steps++;
    } while (steps < ((UINT32_MAX / (10u * P3000)) + 1u));
    TEST_ASSERT_TRUE((t - miss) < HZ); /* the counter is back at the miss */
    TEST_ASSERT_EQUAL(SPARK_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL_UINT8(0u, out.missed_last_second);
    TEST_ASSERT_EQUAL_UINT16(1u, out.missed_total);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_unconfigured_is_unavailable);
    RUN_TEST(test_no_pulses_is_stopped);
    RUN_TEST(test_steady_3000_rpm);
    RUN_TEST(test_pulses_per_rev_two);
    RUN_TEST(test_few_intervals_not_yet_valid);
    RUN_TEST(test_one_dropped_pulse_counts_one);
    RUN_TEST(test_two_consecutive_drops_count_two);
    RUN_TEST(test_missed_last_second_ages_out_total_stays);
    RUN_TEST(test_tick_counter_wraparound);
    RUN_TEST(test_stop_timeout);
    RUN_TEST(test_restart_after_stop_is_not_a_miss);
    RUN_TEST(test_noise_burst_is_fault_then_recovers);
    RUN_TEST(test_speed_drop_is_not_endless_dropouts);
    RUN_TEST(test_single_glitch_does_not_disturb);
    RUN_TEST(test_cv_of_jittered_train);
    RUN_TEST(test_cv_uses_only_the_last_second);
    RUN_TEST(test_long_gaps_are_restarts_not_misses);
    RUN_TEST(test_missed_counts_accumulate_to_300);
    RUN_TEST(test_lost_stamps_are_not_missed_pulses);
    RUN_TEST(test_a_miss_does_not_come_back_when_the_counter_wraps);
    return UNITY_END();
}
