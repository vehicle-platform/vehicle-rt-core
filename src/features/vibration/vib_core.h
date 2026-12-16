#ifndef FEATURES_VIBRATION_VIB_CORE_H
#define FEATURES_VIBRATION_VIB_CORE_H

/*
 * Pure vibration feature extraction for ONE three-axis accelerometer (T88, D-156). QM,
 * no HAL/RTOS: the glue (a later slice) drains the sensor FIFO into vib_core_push() and
 * calls vib_core_compute() every 100 ms with the spark RPM. The outputs mirror the
 * platform.dbc frames 0x400-0x402 (VIB_*); packing and range clamping belong to the
 * generated code, so the values here are physical and unclamped.
 *
 * Window: fs = 1600 Hz, 512 samples (0.32 s), hop 160 samples (0.1 s), bin width
 * 3.125 Hz, Nyquist 800 Hz. A new feature set is due every VIB_HOP samples
 * (vib_core_hop_ready()); compute() itself always uses the last 512 samples.
 *
 * Scaling (the window correction): the signal is mean-removed per axis, multiplied by a
 * periodic Hann window and transformed. One-sided mean-square per bin is
 *     P[k] = s_k * |X[k]|^2 / (N^2 * mean(w^2)),  s_k = 2 (0 < k < N/2) else 1,
 * with mean(w^2) = 0.375 for the Hann window (power correction 1/0.375). By Parseval the
 * sum of P over all bins equals the mean-square of the mean-removed signal, and a pure
 * sine of amplitude A (anywhere in 0 < f < Nyquist) puts A^2 / 2 into the three bins of
 * its main lobe, so band, peak and order RMS values read A / sqrt(2) like the time-domain
 * RMS. Powers are summed over the three axes before any square root.
 *
 * States (raw values equal the DBC value tables):
 *  - UNAVAILABLE: fewer than VIB_WINDOW samples since init (all numbers 0).
 *  - FAULT: every axis constant over the whole window (a stuck output; a live sensor
 *    always shows at least one LSB of noise). Checked before SATURATED.
 *  - SATURATED: at least one sample reached +-sat_lsb (the numbers are lower bounds).
 *  - VALID otherwise.
 * Orders: NO_RPM when the RPM argument is not positive (bands stay valid, orders 0).
 *
 * Memory: static, one vib_core_t per sensor (about 9.2 KB). No heap, no recursion.
 */

#include <stdbool.h>
#include <stdint.h>

#define VIB_WINDOW (512u)
#define VIB_HOP (160u)
#define VIB_BIN_HZ (3.125f) /* VIB_FS_HZ / VIB_WINDOW */
#define VIB_NBINS (257u)

/* The glue passes the sensor scale to vib_core_init(): ADXL345 full resolution, +-16 g, is
 * 0.0039 g/LSB and +-4095 LSB; the output rate is 1600 Hz. */

typedef enum {
    VIB_STATE_UNAVAILABLE = 0,
    VIB_STATE_VALID = 1,
    VIB_STATE_SATURATED = 2,
    VIB_STATE_FAULT = 3
} vib_state_t;

typedef enum {
    VIB_ORDERS_UNAVAILABLE = 0,
    VIB_ORDERS_VALID = 1,
    VIB_ORDERS_NO_RPM = 2,
    VIB_ORDERS_FAULT = 3
} vib_orders_state_t;

typedef struct {
    vib_state_t state;
    float rms_g[3];       /* per axis, mean removed */
    float peak_freq_hz;   /* largest bin of the summed spectrum, bins below 10 Hz excluded */
    float peak_amp_g;     /* RMS of the peak bin and its two neighbours, three axes */
    float crest;          /* peak / RMS of the mean-removed magnitude */
    float band_low_g;     /* 10-100 Hz */
    float band_mid_g;     /* 100-300 Hz */
    float band_high_g;    /* 300-800 Hz */
    vib_orders_state_t orders_state;
    float order_half_g;   /* 0.5 x rpm/60, +-1 bin, three axes */
    float order_first_g;  /* 1 x */
    float order_second_g; /* 2 x */
} vib_features_t;

typedef struct {
    int16_t buf[VIB_WINDOW][3]; /* raw LSB ring */
    float re[VIB_WINDOW];       /* FFT work */
    float im[VIB_WINDOW];
    float pax[VIB_NBINS];       /* one axis power */
    float psum[VIB_NBINS];      /* three-axis one-sided mean-square */
    float g_per_lsb;
    int16_t sat_lsb;
    uint16_t head;              /* next write index */
    uint32_t total;             /* samples since init, saturating */
    uint32_t since_hop;         /* samples since the last compute, saturating */
} vib_core_t;

/* g_per_lsb <= 0 or sat_lsb <= 0 leaves the core permanently UNAVAILABLE. */
void vib_core_init(vib_core_t *s, float g_per_lsb, int16_t sat_lsb);

/* Append n samples (x, y, z raw LSB) in time order. */
void vib_core_push(vib_core_t *s, const int16_t xyz[][3], uint32_t n);

/* True when at least VIB_HOP samples arrived since the last compute and the window is full. */
bool vib_core_hop_ready(const vib_core_t *s);

/* Features of the last VIB_WINDOW samples. rpm <= 0 (or NaN) means no engine speed. */
void vib_core_compute(vib_core_t *s, float rpm, vib_features_t *out);

#endif /* FEATURES_VIBRATION_VIB_CORE_H */
