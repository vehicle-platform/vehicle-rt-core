#include "hal/adxl345_core.h"

#include <stddef.h>

#define ST_SETTLE_MS 25u /* > 32 entries at 1600 Hz (20 ms): the whole FIFO is fresh after it */

static bool wr(const adxl345_bus_t* b, uint8_t reg, uint8_t val)
{
    return b->write(b->ctx, reg, val);
}

static bool rd1(const adxl345_bus_t* b, uint8_t reg, uint8_t* val)
{
    return b->read(b->ctx, reg, val, 1u);
}

static void pause_ms(const adxl345_bus_t* b, uint32_t ms)
{
    if (b->delay_ms != NULL) {
        b->delay_ms(b->ctx, ms);
    }
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the SPI port (own scan unit) */
void adxl345_decode_entry(const uint8_t raw[ADXL345_ENTRY_BYTES], int16_t xyz[3])
{
    for (uint32_t i = 0u; i < 3u; i++) {
        const uint16_t u = (uint16_t)((uint16_t)raw[2u * i] | (uint16_t)((uint16_t)raw[(2u * i) + 1u] << 8));
        xyz[i] = (int16_t)u;
    }
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the SPI port (own scan unit) */
bool adxl345_selftest_ok(const float delta_g[3])
{
    const float x = delta_g[0];
    const float y = -delta_g[1];
    const float z = delta_g[2];
    return (x >= ADXL345_ST_X_MIN_G) && (x <= ADXL345_ST_X_MAX_G) && (y >= ADXL345_ST_Y_MIN_G) &&
           (y <= ADXL345_ST_Y_MAX_G) && (z >= ADXL345_ST_Z_MIN_G) && (z <= ADXL345_ST_Z_MAX_G);
}

/* Reads FIFO_STATUS and up to max entries, no INT_SOURCE. */
static adxl345_status_t read_entries(const adxl345_bus_t* b, int16_t xyz[][3], uint32_t max, uint32_t* n)
{
    uint8_t st = 0u;
    *n = 0u;
    if (!rd1(b, ADXL345_REG_FIFO_STATUS, &st)) {
        return ADXL345_BUS_ERR;
    }
    uint32_t entries = (uint32_t)st & 0x3Fu;
    if (entries > ADXL345_FIFO_DEPTH) {
        entries = ADXL345_FIFO_DEPTH;
    }
    if (entries > max) {
        entries = max;
    }
    for (uint32_t i = 0u; i < entries; i++) {
        uint8_t raw[ADXL345_ENTRY_BYTES];
        if (!b->read(b->ctx, ADXL345_REG_DATAX0, raw, ADXL345_ENTRY_BYTES)) {
            return ADXL345_BUS_ERR;
        }
        adxl345_decode_entry(raw, xyz[i]);
        *n = i + 1u;
    }
    return (*n == 0u) ? ADXL345_EMPTY : ADXL345_OK;
}

typedef struct {
    uint8_t reg;
    uint8_t val;
} reg_val_t;

#define FIFO_STREAM ((uint8_t)(ADXL345_FIFO_MODE_STREAM | ADXL345_FIFO_WATERMARK))

static adxl345_status_t configure(const adxl345_bus_t* b)
{
    /* Standby first, the FIFO emptied by a pass through bypass, measuring last. */
    static const reg_val_t config_seq[] = {
        {ADXL345_REG_POWER_CTL, ADXL345_POWER_CTL_STANDBY},
        {ADXL345_REG_BW_RATE, ADXL345_BW_RATE_1600HZ},
        {ADXL345_REG_DATA_FORMAT, ADXL345_DATA_FORMAT_FULLRES_16G},
        {ADXL345_REG_FIFO_CTL, ADXL345_FIFO_MODE_BYPASS},
        {ADXL345_REG_INT_MAP, 0u},
        {ADXL345_REG_INT_ENABLE, ADXL345_INT_WATERMARK},
        {ADXL345_REG_FIFO_CTL, FIFO_STREAM},
        {ADXL345_REG_POWER_CTL, ADXL345_POWER_CTL_MEASURE},
    };

    static const reg_val_t readback_seq[] = {
        {ADXL345_REG_BW_RATE, ADXL345_BW_RATE_1600HZ},
        {ADXL345_REG_DATA_FORMAT, ADXL345_DATA_FORMAT_FULLRES_16G},
        {ADXL345_REG_FIFO_CTL, FIFO_STREAM},
        {ADXL345_REG_POWER_CTL, ADXL345_POWER_CTL_MEASURE},
    };

    bool ok = true;
    for (uint32_t i = 0u; ok && (i < (sizeof(config_seq) / sizeof(config_seq[0]))); i++) {
        ok = wr(b, config_seq[i].reg, config_seq[i].val);
    }
    for (uint32_t i = 0u; ok && (i < (sizeof(readback_seq) / sizeof(readback_seq[0]))); i++) {
        uint8_t v = 0u;
        ok = rd1(b, readback_seq[i].reg, &v) && (v == readback_seq[i].val);
    }
    return ok ? ADXL345_OK : ADXL345_BUS_ERR;
}

/* Mean of the FIFO content in g, after the settling time. */
static adxl345_status_t mean_g(const adxl345_bus_t* b, float mean[3])
{
    int16_t buf[ADXL345_FIFO_DEPTH][3];
    uint32_t n = 0u;
    pause_ms(b, ST_SETTLE_MS);
    const adxl345_status_t s = read_entries(b, buf, ADXL345_FIFO_DEPTH, &n);
    if (s != ADXL345_OK) {
        return (s == ADXL345_EMPTY) ? ADXL345_BUS_ERR : s;
    }
    for (uint32_t a = 0u; a < 3u; a++) {
        float sum = 0.0f;
        for (uint32_t i = 0u; i < n; i++) {
            sum += (float)buf[i][a];
        }
        mean[a] = (sum / (float)n) * ADXL345_G_PER_LSB;
    }
    return ADXL345_OK;
}

static adxl345_status_t self_test(const adxl345_bus_t* b)
{
    float off[3];
    float on[3];
    adxl345_status_t s = mean_g(b, off);
    if ((s == ADXL345_OK) && !wr(b, ADXL345_REG_DATA_FORMAT,
                                 (uint8_t)(ADXL345_DATA_FORMAT_FULLRES_16G | ADXL345_DATA_FORMAT_SELF_TEST))) {
        s = ADXL345_BUS_ERR;
    }
    if (s == ADXL345_OK) {
        s = mean_g(b, on);
    }
    /* Self-test off again whatever happened. */
    const bool cleared = wr(b, ADXL345_REG_DATA_FORMAT, ADXL345_DATA_FORMAT_FULLRES_16G);
    if (s != ADXL345_OK) {
        return s;
    }
    if (!cleared) {
        return ADXL345_BUS_ERR;
    }
    const float delta[3] = {on[0] - off[0], on[1] - off[1], on[2] - off[2]};
    return adxl345_selftest_ok(delta) ? ADXL345_OK : ADXL345_SELFTEST_FAIL;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the SPI port (own scan unit) */
adxl345_status_t adxl345_core_init(const adxl345_bus_t* bus, bool do_self_test)
{
    adxl345_status_t s = ADXL345_BUS_ERR;
    uint8_t id = 0u;
    if ((bus == NULL) || (bus->read == NULL) || (bus->write == NULL)) {
        return ADXL345_BUS_ERR;
    }
    if (!rd1(bus, ADXL345_REG_DEVID, &id)) {
        return ADXL345_BUS_ERR;
    }
    if (id != ADXL345_DEVID) {
        return ADXL345_BAD_ID;
    }
    s = configure(bus);
    if ((s == ADXL345_OK) && do_self_test) {
        s = self_test(bus);
    }
    if (s == ADXL345_OK) {
        /* Drop what the settling and the self-test left in the FIFO and the overrun flag. */
        uint8_t src = 0u;
        const bool ok = wr(bus, ADXL345_REG_FIFO_CTL, ADXL345_FIFO_MODE_BYPASS) &&
                        wr(bus, ADXL345_REG_FIFO_CTL, FIFO_STREAM) &&
                        rd1(bus, ADXL345_REG_INT_SOURCE, &src);
        s = ok ? ADXL345_OK : ADXL345_BUS_ERR;
    }
    if (s != ADXL345_OK) {
        (void)wr(bus, ADXL345_REG_POWER_CTL, ADXL345_POWER_CTL_STANDBY);
    }
    return s;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the SPI port (own scan unit) */
adxl345_status_t adxl345_core_read(const adxl345_bus_t* bus, int16_t xyz[][3], uint32_t max, uint32_t* n)
{
    uint8_t src = 0u;
    *n = 0u;
    if (!rd1(bus, ADXL345_REG_INT_SOURCE, &src)) {
        return ADXL345_BUS_ERR;
    }
    const adxl345_status_t s = read_entries(bus, xyz, max, n);
    if (((src & ADXL345_INT_OVERRUN) != 0u) && (s == ADXL345_OK)) {
        return ADXL345_OVERRUN;
    }
    return s;
}
