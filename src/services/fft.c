#include "services/fft.h"

/* Bit-reversal permutation by the in-place swap walk; bounded by FFT_N. */
static void bit_reverse(float re[FFT_N], float im[FFT_N])
{
    uint32_t j = 0u;
    for (uint32_t i = 0u; i < (FFT_N - 1u); i++) {
        if (i < j) {
            const float tr = re[i];
            const float ti = im[i];
            re[i] = re[j];
            im[i] = im[j];
            re[j] = tr;
            im[j] = ti;
        }
        uint32_t bit = FFT_N >> 1;
        while ((j & bit) != 0u) {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
    }
}

void fft512(float re[FFT_N], float im[FFT_N])
{
    bit_reverse(re, im);
    for (uint32_t len = 2u; len <= FFT_N; len <<= 1) {
        const uint32_t half = len >> 1;
        const uint32_t step = FFT_N / len;
        for (uint32_t base = 0u; base < FFT_N; base += len) {
            for (uint32_t k = 0u; k < half; k++) {
                /* W = exp(-j 2 pi k step / N) = cos - j sin */
                const float wr = fft512_cos[k * step];
                const float wi = -fft512_sin[k * step];
                const uint32_t a = base + k;
                const uint32_t b = a + half;
                const float tr = (re[b] * wr) - (im[b] * wi);
                const float ti = (re[b] * wi) + (im[b] * wr);
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }
}

void fft512_real_power(float re[FFT_N], float im[FFT_N], float power[FFT_BINS])
{
    for (uint32_t i = 0u; i < FFT_N; i++) {
        im[i] = 0.0f;
    }
    fft512(re, im);
    for (uint32_t k = 0u; k < FFT_BINS; k++) {
        power[k] = (re[k] * re[k]) + (im[k] * im[k]);
    }
}
