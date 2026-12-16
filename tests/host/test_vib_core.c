/*
 * L0 tests for features/vibration/vib_core (T88, D-156): window state, RMS and spectrum
 * scaling, bands, orders, saturation and stuck output.
 */
#include "features/vibration/vib_core.h"

#include <math.h>
#include <stdint.h>
#include <unity.h>

#define G (0.0039f)
#define VIB_FS_HZ (1600.0f)
#define SAT ((int16_t)4095)
#define PI_F (3.14159265f)
#define N_FEED (2048u)

static vib_core_t core;
static vib_features_t out;
static int16_t blk[N_FEED][3];
static uint32_t rng = 1u;

void setUp(void)
{
    vib_core_init(&core, G, SAT);
    rng = 1u;
}
void tearDown(void) {}

/* +-0.5 LSB dither so no axis is ever constant. */
static float dither(void)
{
    rng = (rng * 1664525u) + 1013904223u;
    return ((float)(rng >> 9) / 8388608.0f) - 0.5f;
}

/* Fill blk with sum of sines per axis: amp_g[axis] at f_hz[axis] (amp 0 = none). */
static void gen(uint32_t n, const float amp[3], const float f[3], const float amp2[3], const float f2[3])
{
    for (uint32_t i = 0u; i < n; i++) {
        const float t = (float)i / VIB_FS_HZ;
        for (uint32_t a = 0u; a < 3u; a++) {
            float v = (amp[a] * sinf(2.0f * PI_F * f[a] * t)) + (amp2[a] * sinf(2.0f * PI_F * f2[a] * t));
            v = (v / G) + dither();
            blk[i][a] = (int16_t)lrintf(v);
        }
    }
}

static void feed_sine_x(float amp_g, float f_hz)
{
    const float amp[3] = {amp_g, 0.0f, 0.0f};
    const float f[3] = {f_hz, 1.0f, 1.0f};
    const float z[3] = {0.0f, 0.0f, 0.0f};
    gen(N_FEED, amp, f, z, f);
    vib_core_push(&core, (const int16_t (*)[3])blk, N_FEED);
}

void test_window_not_full_is_unavailable(void)
{
    const float amp[3] = {0.5f, 0.0f, 0.0f};
    const float f[3] = {100.0f, 1.0f, 1.0f};
    const float z[3] = {0.0f, 0.0f, 0.0f};
    gen(VIB_WINDOW - 1u, amp, f, z, f);
    vib_core_push(&core, (const int16_t (*)[3])blk, VIB_WINDOW - 1u);
    vib_core_compute(&core, 3000.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_UNAVAILABLE, out.state);
    TEST_ASSERT_EQUAL(VIB_ORDERS_UNAVAILABLE, out.orders_state);
    TEST_ASSERT_FALSE(vib_core_hop_ready(&core));
    vib_core_push(&core, (const int16_t (*)[3])blk, 1u);
    TEST_ASSERT_TRUE(vib_core_hop_ready(&core));
    vib_core_compute(&core, 3000.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, out.state);
    TEST_ASSERT_FALSE(vib_core_hop_ready(&core));
}

void test_unconfigured_stays_unavailable(void)
{
    vib_core_init(&core, 0.0f, SAT);
    feed_sine_x(0.5f, 100.0f);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_UNAVAILABLE, out.state);
}

void test_hop_ready_every_160_samples(void)
{
    feed_sine_x(0.5f, 100.0f);
    vib_core_compute(&core, 0.0f, &out);
    vib_core_push(&core, (const int16_t (*)[3])blk, VIB_HOP - 1u);
    TEST_ASSERT_FALSE(vib_core_hop_ready(&core));
    vib_core_push(&core, (const int16_t (*)[3])blk, 1u);
    TEST_ASSERT_TRUE(vib_core_hop_ready(&core));
}

void test_sine_on_bin_center_rms_peak_and_band(void)
{
    const float f = 100.0f; /* bin 32 exactly: the band-mid edge */
    feed_sine_x(1.0f, f);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.7071f, out.rms_g[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, out.rms_g[1]);
    TEST_ASSERT_FLOAT_WITHIN(VIB_BIN_HZ, f, out.peak_freq_hz);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.7071f, out.peak_amp_g);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f / sqrtf(2.0f) * 1.0f, sqrtf((out.band_low_g * out.band_low_g) +
                                  (out.band_mid_g * out.band_mid_g) + (out.band_high_g * out.band_high_g)));
    /* sqrt(2) crest of a sine */
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.414f, out.crest);
}

void test_sine_off_bin_peak_within_one_bin(void)
{
    const float f = 123.4f;
    feed_sine_x(0.8f, f);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_FLOAT_WITHIN(VIB_BIN_HZ, f, out.peak_freq_hz);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.8f / sqrtf(2.0f), out.rms_g[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.8f / sqrtf(2.0f), out.peak_amp_g);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.8f / sqrtf(2.0f), out.band_mid_g);
}

void test_two_sines_in_different_bands(void)
{
    const float amp1[3] = {1.0f, 0.0f, 0.0f};
    const float f1[3] = {50.0f, 1.0f, 1.0f};
    const float amp2[3] = {0.0f, 0.5f, 0.0f};
    const float f2[3] = {500.0f, 500.0f, 1.0f};
    gen(N_FEED, amp1, f1, amp2, f2);
    vib_core_push(&core, (const int16_t (*)[3])blk, N_FEED);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, out.state);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.7071f, out.band_low_g);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, out.band_mid_g);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.3536f, out.band_high_g);
    TEST_ASSERT_FLOAT_WITHIN(VIB_BIN_HZ, 50.0f, out.peak_freq_hz);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.7071f, out.rms_g[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.3536f, out.rms_g[1]);
}

void test_dc_and_gravity_removed_and_low_bins_excluded(void)
{
    /* 1 g on z (DC) plus a 5 Hz tone: the DC is removed, 5 Hz is below the peak search. */
    for (uint32_t i = 0u; i < N_FEED; i++) {
        const float t = (float)i / VIB_FS_HZ;
        blk[i][0] = (int16_t)lrintf((0.5f * sinf(2.0f * PI_F * 5.0f * t) / G) + dither());
        blk[i][1] = (int16_t)lrintf(dither());
        blk[i][2] = (int16_t)lrintf((1.0f / G) + (0.3f * sinf(2.0f * PI_F * 200.0f * t) / G) + dither());
    }
    vib_core_push(&core, (const int16_t (*)[3])blk, N_FEED);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.3f / sqrtf(2.0f), out.rms_g[2]);
    TEST_ASSERT_FLOAT_WITHIN(VIB_BIN_HZ, 200.0f, out.peak_freq_hz);
}

void test_orders_at_half_one_two(void)
{
    const float rpm = 3000.0f; /* 50 Hz */
    /* 0.5x on x, 1x on y, 2x on z */
    for (uint32_t i = 0u; i < N_FEED; i++) {
        const float t = (float)i / VIB_FS_HZ;
        blk[i][0] = (int16_t)lrintf((0.4f * sinf(2.0f * PI_F * 25.0f * t) / G) + dither());
        blk[i][1] = (int16_t)lrintf((0.8f * sinf(2.0f * PI_F * 50.0f * t) / G) + dither());
        blk[i][2] = (int16_t)lrintf((0.2f * sinf(2.0f * PI_F * 100.0f * t) / G) + dither());
    }
    vib_core_push(&core, (const int16_t (*)[3])blk, N_FEED);
    vib_core_compute(&core, rpm, &out);
    TEST_ASSERT_EQUAL(VIB_ORDERS_VALID, out.orders_state);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.4f / sqrtf(2.0f), out.order_half_g);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.8f / sqrtf(2.0f), out.order_first_g);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.2f / sqrtf(2.0f), out.order_second_g);
}

void test_orders_off_bin_rpm_still_captured(void)
{
    const float rpm = 3333.0f; /* 55.55 Hz, between bins */
    feed_sine_x(1.0f, rpm / 60.0f);
    vib_core_compute(&core, rpm, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.7071f, out.order_first_g);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, out.order_half_g);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, out.order_second_g);
}

void test_no_rpm(void)
{
    feed_sine_x(0.5f, 60.0f);
    vib_core_compute(&core, -1.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, out.state);
    TEST_ASSERT_EQUAL(VIB_ORDERS_NO_RPM, out.orders_state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.order_first_g);
    TEST_ASSERT_TRUE(out.band_low_g > 0.3f);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_ORDERS_NO_RPM, out.orders_state);
}

void test_saturation(void)
{
    feed_sine_x(0.5f, 60.0f);
    blk[0][1] = SAT;
    vib_core_push(&core, (const int16_t (*)[3])blk, 1u); /* one full-scale sample in the window */
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_SATURATED, out.state);
    TEST_ASSERT_TRUE(out.rms_g[0] > 0.2f); /* numbers still filled (lower bounds) */
    /* negative full scale as well */
    vib_core_init(&core, G, SAT);
    feed_sine_x(0.5f, 60.0f);
    blk[0][2] = (int16_t)-SAT;
    vib_core_push(&core, (const int16_t (*)[3])blk, 1u);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_SATURATED, out.state);
    /* the saturated sample leaves the window after 512 more samples */
    feed_sine_x(0.5f, 60.0f);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_VALID, out.state);
}

void test_stuck_output_is_fault(void)
{
    for (uint32_t i = 0u; i < N_FEED; i++) {
        blk[i][0] = 100;
        blk[i][1] = -50;
        blk[i][2] = 256;
    }
    vib_core_push(&core, (const int16_t (*)[3])blk, N_FEED);
    vib_core_compute(&core, 3000.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_FAULT, out.state);
    TEST_ASSERT_EQUAL(VIB_ORDERS_FAULT, out.orders_state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.rms_g[0]);
}

void test_stuck_at_full_scale_reads_fault_not_saturated(void)
{
    for (uint32_t i = 0u; i < VIB_WINDOW; i++) {
        blk[i][0] = SAT;
        blk[i][1] = SAT;
        blk[i][2] = SAT;
    }
    vib_core_push(&core, (const int16_t (*)[3])blk, VIB_WINDOW);
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_EQUAL(VIB_STATE_FAULT, out.state);
}

void test_ring_wraps_over_many_windows(void)
{
    for (uint32_t r = 0u; r < 5u; r++) {
        feed_sine_x(0.6f, 150.0f);
        feed_sine_x(0.6f, 150.0f);
        vib_core_push(&core, (const int16_t (*)[3])blk, 77u); /* misaligned head */
    }
    vib_core_compute(&core, 0.0f, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.6f / sqrtf(2.0f), out.rms_g[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_window_not_full_is_unavailable);
    RUN_TEST(test_unconfigured_stays_unavailable);
    RUN_TEST(test_hop_ready_every_160_samples);
    RUN_TEST(test_sine_on_bin_center_rms_peak_and_band);
    RUN_TEST(test_sine_off_bin_peak_within_one_bin);
    RUN_TEST(test_two_sines_in_different_bands);
    RUN_TEST(test_dc_and_gravity_removed_and_low_bins_excluded);
    RUN_TEST(test_orders_at_half_one_two);
    RUN_TEST(test_orders_off_bin_rpm_still_captured);
    RUN_TEST(test_no_rpm);
    RUN_TEST(test_saturation);
    RUN_TEST(test_stuck_output_is_fault);
    RUN_TEST(test_stuck_at_full_scale_reads_fault_not_saturated);
    RUN_TEST(test_ring_wraps_over_many_windows);
    return UNITY_END();
}
