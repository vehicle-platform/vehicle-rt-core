#include "features/vibration/vib_core.h"

#include <math.h>
#include <string.h>

#include "services/fft.h"

_Static_assert(VIB_WINDOW == FFT_N, "the window is the FFT size");
_Static_assert(VIB_NBINS == FFT_BINS, "bins match the FFT");

#define VIB_MASK (VIB_WINDOW - 1u)
#define VIB_AXES (3u)
#define VIB_HANN_MEAN_SQ (0.375f)
/* Bins below 10 Hz are excluded from the peak search: ceil(10 / 3.125) = 4. */
#define VIB_PEAK_FIRST_BIN (4u)
#define VIB_PEAK_LAST_BIN (256u)
/* Bands by bin index: [10, 100) Hz, [100, 300) Hz, [300, 800] Hz. */
#define VIB_BAND_LOW_FIRST (4u)
#define VIB_BAND_MID_FIRST (32u)  /* 100 Hz */
#define VIB_BAND_HIGH_FIRST (96u) /* 300 Hz */
#define VIB_ORDER_HALF_WIDTH (1u)

typedef struct {
    float mean[VIB_AXES]; /* LSB */
    bool stuck;
    bool saturated;
} vib_stats_t;

static uint32_t ring_index(const vib_core_t *s, uint32_t n)
{
    return (((uint32_t)s->head) + n) & VIB_MASK; /* head is the oldest sample when full */
}

void vib_core_init(vib_core_t *s, float g_per_lsb, int16_t sat_lsb)
{
    (void)memset(s, 0, sizeof(*s));
    s->g_per_lsb = g_per_lsb;
    s->sat_lsb = sat_lsb;
}

void vib_core_push(vib_core_t *s, const int16_t xyz[][3], uint32_t n)
{
    for (uint32_t i = 0u; i < n; i++) {
        for (uint32_t a = 0u; a < VIB_AXES; a++) {
            s->buf[s->head][a] = xyz[i][a];
        }
        s->head = (uint16_t)((((uint32_t)s->head) + 1u) & VIB_MASK);
        if (s->total < UINT32_MAX) {
            s->total++;
        }
        if (s->since_hop < UINT32_MAX) {
            s->since_hop++;
        }
    }
}

bool vib_core_hop_ready(const vib_core_t *s)
{
    return (s->total >= VIB_WINDOW) && (s->since_hop >= VIB_HOP);
}

static void clear_out(vib_features_t *out, vib_state_t st)
{
    (void)memset(out, 0, sizeof(*out));
    out->state = st;
    out->orders_state = (st == VIB_STATE_FAULT) ? VIB_ORDERS_FAULT : VIB_ORDERS_UNAVAILABLE;
}

/* Per-axis mean, constant and full-scale detection over the window. */
static void window_stats(const vib_core_t *s, vib_stats_t *st)
{
    int32_t sum[VIB_AXES] = {0, 0, 0};
    int16_t lo[VIB_AXES];
    int16_t hi[VIB_AXES];
    for (uint32_t a = 0u; a < VIB_AXES; a++) {
        lo[a] = s->buf[0][a];
        hi[a] = s->buf[0][a];
    }
    for (uint32_t n = 0u; n < VIB_WINDOW; n++) {
        for (uint32_t a = 0u; a < VIB_AXES; a++) {
            const int16_t v = s->buf[n][a];
            sum[a] += (int32_t)v;
            lo[a] = (v < lo[a]) ? v : lo[a];
            hi[a] = (v > hi[a]) ? v : hi[a];
        }
    }
    st->stuck = true;
    st->saturated = false;
    for (uint32_t a = 0u; a < VIB_AXES; a++) {
        st->mean[a] = (float)sum[a] / (float)VIB_WINDOW;
        st->stuck = st->stuck && (lo[a] == hi[a]);
        st->saturated = st->saturated || (hi[a] >= s->sat_lsb) || (lo[a] <= (int16_t)(-s->sat_lsb));
    }
}

/* Time-domain RMS per axis and the crest factor of the mean-removed magnitude. */
static void time_features(const vib_core_t *s, const vib_stats_t *st, vib_features_t *out)
{
    float ss[VIB_AXES] = {0.0f, 0.0f, 0.0f};
    float max_sq = 0.0f;
    float sum_sq = 0.0f;
    for (uint32_t n = 0u; n < VIB_WINDOW; n++) {
        const uint32_t idx = ring_index(s, n);
        float mag_sq = 0.0f;
        for (uint32_t a = 0u; a < VIB_AXES; a++) {
            const float d = (((float)s->buf[idx][a]) - st->mean[a]) * s->g_per_lsb;
            ss[a] += d * d;
            mag_sq += d * d;
        }
        sum_sq += mag_sq;
        max_sq = (mag_sq > max_sq) ? mag_sq : max_sq;
    }
    for (uint32_t a = 0u; a < VIB_AXES; a++) {
        out->rms_g[a] = sqrtf(ss[a] / (float)VIB_WINDOW);
    }
    const float rms_mag = sqrtf(sum_sq / (float)VIB_WINDOW);
    out->crest = (rms_mag > 0.0f) ? (sqrtf(max_sq) / rms_mag) : 0.0f;
}

/* Three-axis one-sided mean-square spectrum in g^2 (see the header for the scaling). */
static void spectrum(vib_core_t *s, const vib_stats_t *st)
{
    for (uint32_t k = 0u; k < VIB_NBINS; k++) {
        s->psum[k] = 0.0f;
    }
    for (uint32_t a = 0u; a < VIB_AXES; a++) {
        for (uint32_t n = 0u; n < VIB_WINDOW; n++) {
            const float d = (((float)s->buf[ring_index(s, n)][a]) - st->mean[a]) * s->g_per_lsb;
            s->re[n] = d * fft512_hann[n];
        }
        fft512_real_power(s->re, s->im, s->pax);
        for (uint32_t k = 0u; k < VIB_NBINS; k++) {
            s->psum[k] += s->pax[k];
        }
    }
    const float norm = 1.0f / ((float)VIB_WINDOW * (float)VIB_WINDOW * VIB_HANN_MEAN_SQ);
    for (uint32_t k = 0u; k < VIB_NBINS; k++) {
        const float two_sided = ((k == 0u) || (k == (VIB_NBINS - 1u))) ? 1.0f : 2.0f;
        s->psum[k] *= norm * two_sided;
    }
}

/* Sum of the mean-square over bins first..last inclusive (clamped to the spectrum). */
static float bins_sum(const vib_core_t *s, uint32_t first, uint32_t last)
{
    float acc = 0.0f;
    const uint32_t end = (last < VIB_NBINS) ? last : (VIB_NBINS - 1u);
    for (uint32_t k = first; k <= end; k++) {
        acc += s->psum[k];
    }
    return acc;
}

static void peak_and_bands(const vib_core_t *s, vib_features_t *out)
{
    uint32_t kmax = VIB_PEAK_FIRST_BIN;
    for (uint32_t k = VIB_PEAK_FIRST_BIN; k <= VIB_PEAK_LAST_BIN; k++) {
        if (s->psum[k] > s->psum[kmax]) {
            kmax = k;
        }
    }
    out->peak_freq_hz = (float)kmax * VIB_BIN_HZ;
    out->peak_amp_g = sqrtf(bins_sum(s, kmax - 1u, kmax + 1u));
    out->band_low_g = sqrtf(bins_sum(s, VIB_BAND_LOW_FIRST, VIB_BAND_MID_FIRST - 1u));
    out->band_mid_g = sqrtf(bins_sum(s, VIB_BAND_MID_FIRST, VIB_BAND_HIGH_FIRST - 1u));
    out->band_high_g = sqrtf(bins_sum(s, VIB_BAND_HIGH_FIRST, VIB_PEAK_LAST_BIN));
}

/* RMS within +-1 bin of order * f_rev; 0 when the order lies above the spectrum. */
static float order_amp(const vib_core_t *s, float f_rev_hz, float order)
{
    const float centre = (f_rev_hz * order) / VIB_BIN_HZ;
    float amp = 0.0f;
    if ((centre >= 1.0f) && (centre < (float)VIB_PEAK_LAST_BIN)) {
        const uint32_t k = (uint32_t)(centre + 0.5f);
        amp = sqrtf(bins_sum(s, k - VIB_ORDER_HALF_WIDTH, k + VIB_ORDER_HALF_WIDTH));
    }
    return amp;
}

void vib_core_compute(vib_core_t *s, float rpm, vib_features_t *out)
{
    vib_stats_t st;
    if ((s->total < VIB_WINDOW) || !(s->g_per_lsb > 0.0f) || (s->sat_lsb <= 0)) {
        clear_out(out, VIB_STATE_UNAVAILABLE);
        return;
    }
    s->since_hop = 0u;
    window_stats(s, &st);
    if (st.stuck) {
        clear_out(out, VIB_STATE_FAULT);
        return;
    }
    clear_out(out, st.saturated ? VIB_STATE_SATURATED : VIB_STATE_VALID);
    time_features(s, &st, out);
    spectrum(s, &st);
    peak_and_bands(s, out);
    if (rpm > 0.0f) {
        const float f_rev = rpm / 60.0f;
        out->orders_state = VIB_ORDERS_VALID;
        out->order_half_g = order_amp(s, f_rev, 0.5f);
        out->order_first_g = order_amp(s, f_rev, 1.0f);
        out->order_second_g = order_amp(s, f_rev, 2.0f);
    } else {
        out->orders_state = VIB_ORDERS_NO_RPM;
    }
}
