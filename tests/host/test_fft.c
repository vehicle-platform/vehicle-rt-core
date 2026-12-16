/* L0 tests for services/fft (T88, D-156): the 512-point FFT against a naive DFT, the tables. */
#include "services/fft.h"

#include <math.h>
#include <stdint.h>
#include <unity.h>

/* Unity is built without double support: compare doubles by hand. */
#define ASSERT_NEAR(tol, want, got) TEST_ASSERT_TRUE(fabs((want) - (got)) <= (tol))

static float re[FFT_N];
static float im[FFT_N];
static float x[FFT_N];
static float pw[FFT_BINS];
static uint32_t rng = 12345u;

void setUp(void) { rng = 12345u; }
void tearDown(void) {}

static float rnd(void)
{
    rng = (rng * 1664525u) + 1013904223u;
    return ((float)(rng >> 8) / 8388608.0f) - 1.0f; /* [-1, 1) */
}

void test_fft_matches_naive_dft_on_random_input(void)
{
    const double pi = 3.14159265358979323846;
    for (uint32_t n = 0u; n < FFT_N; n++) {
        re[n] = rnd();
        im[n] = rnd();
        x[n] = re[n];
    }
    static double xr[FFT_N];
    static double xi[FFT_N];
    for (uint32_t n = 0u; n < FFT_N; n++) {
        xr[n] = (double)re[n];
        xi[n] = (double)im[n];
    }
    fft512(re, im);
    for (uint32_t k = 0u; k < FFT_N; k += 7u) {
        double sr = 0.0;
        double si = 0.0;
        for (uint32_t n = 0u; n < FFT_N; n++) {
            const double a = -2.0 * pi * (double)((k * n) % FFT_N) / (double)FFT_N;
            sr += (xr[n] * cos(a)) - (xi[n] * sin(a));
            si += (xr[n] * sin(a)) + (xi[n] * cos(a));
        }
        ASSERT_NEAR(2e-3, sr, (double)re[k]);
        ASSERT_NEAR(2e-3, si, (double)im[k]);
    }
}

void test_real_power_of_impulse_is_flat(void)
{
    for (uint32_t n = 0u; n < FFT_N; n++) {
        re[n] = (n == 0u) ? 1.0f : 0.0f;
    }
    fft512_real_power(re, im, pw);
    for (uint32_t k = 0u; k < FFT_BINS; k++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, pw[k]);
    }
}

void test_real_power_matches_complex_fft(void)
{
    static float re2[FFT_N];
    static float im2[FFT_N];
    for (uint32_t n = 0u; n < FFT_N; n++) {
        x[n] = rnd();
        re[n] = x[n];
        re2[n] = x[n];
        im2[n] = 0.0f;
    }
    fft512(re2, im2);
    fft512_real_power(re, im, pw);
    for (uint32_t k = 0u; k < FFT_BINS; k++) {
        const float want = (re2[k] * re2[k]) + (im2[k] * im2[k]);
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, want, pw[k]);
    }
}

void test_parseval(void)
{
    double e_time = 0.0;
    for (uint32_t n = 0u; n < FFT_N; n++) {
        re[n] = rnd();
        im[n] = 0.0f;
        e_time += (double)re[n] * (double)re[n];
    }
    fft512(re, im);
    double e_freq = 0.0;
    for (uint32_t k = 0u; k < FFT_N; k++) {
        e_freq += ((double)re[k] * (double)re[k]) + ((double)im[k] * (double)im[k]);
    }
    ASSERT_NEAR(1e-3 * e_time, e_time, e_freq / (double)FFT_N);
}

void test_hann_table(void)
{
    double sum = 0.0;
    double sq = 0.0;
    for (uint32_t n = 0u; n < FFT_N; n++) {
        sum += (double)fft512_hann[n];
        sq += (double)fft512_hann[n] * (double)fft512_hann[n];
    }
    ASSERT_NEAR(1e-5, 0.5, sum / (double)FFT_N);
    ASSERT_NEAR(1e-5, 0.375, sq / (double)FFT_N);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, fft512_hann[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_fft_matches_naive_dft_on_random_input);
    RUN_TEST(test_real_power_of_impulse_is_flat);
    RUN_TEST(test_real_power_matches_complex_fft);
    RUN_TEST(test_parseval);
    RUN_TEST(test_hann_table);
    return UNITY_END();
}
