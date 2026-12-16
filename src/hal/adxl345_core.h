#ifndef HAL_ADXL345_CORE_H
#define HAL_ADXL345_CORE_H

/*
 * Pure ADXL345 driver logic (T88, D-156): register encoding, the configuration sequence with
 * read-back, the ID check, FIFO entry decoding and the self-test sequence and verdict. No HAL: the
 * SPI transfers and the delay come in through adxl345_bus_t, so the same code runs against the host
 * register-map simulation (tests/host/adxl345_sim.h) and against SPI1 (cubemx/User/adxl345_spi.c).
 * HAL-layer code (src/hal), QM.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Registers (datasheet Rev. G, Table 19). */
#define ADXL345_REG_DEVID 0x00u
#define ADXL345_REG_BW_RATE 0x2Cu
#define ADXL345_REG_POWER_CTL 0x2Du
#define ADXL345_REG_INT_ENABLE 0x2Eu
#define ADXL345_REG_INT_MAP 0x2Fu
#define ADXL345_REG_INT_SOURCE 0x30u
#define ADXL345_REG_DATA_FORMAT 0x31u
#define ADXL345_REG_DATAX0 0x32u
#define ADXL345_REG_FIFO_CTL 0x38u
#define ADXL345_REG_FIFO_STATUS 0x39u

#define ADXL345_DEVID 0xE5u
#define ADXL345_BW_RATE_1600HZ 0x0Eu          /* output rate 1600 Hz, normal power */
#define ADXL345_DATA_FORMAT_FULLRES_16G 0x0Bu /* FULL_RES, range +-16 g, right-justified */
#define ADXL345_DATA_FORMAT_SELF_TEST 0x80u
#define ADXL345_POWER_CTL_STANDBY 0x00u
#define ADXL345_POWER_CTL_MEASURE 0x08u
#define ADXL345_FIFO_MODE_BYPASS 0x00u
#define ADXL345_FIFO_MODE_STREAM 0x80u
#define ADXL345_FIFO_WATERMARK 16u
#define ADXL345_INT_WATERMARK 0x02u
#define ADXL345_INT_OVERRUN 0x01u
#define ADXL345_FIFO_DEPTH 32u
#define ADXL345_ENTRY_BYTES 6u

#define ADXL345_ODR_HZ 1600u
#define ADXL345_G_PER_LSB 0.0039f /* full resolution: 3.9 mg/LSB at every range */
#define ADXL345_SAT_LSB 4095      /* 13-bit signed */

/* Self-test (datasheet Table 1, widened to accept 2.0..3.6 V supplies). PROVISIONAL: CONFIRM against
 * the datasheet tables of the part on the board; a good part must pass, a dead one must not. The
 * change is (self-test on) minus (off), in g: X positive, Y negative, Z positive. */
#define ADXL345_ST_X_MIN_G 0.13f
#define ADXL345_ST_X_MAX_G 3.7f
#define ADXL345_ST_Y_MIN_G 0.13f /* magnitudes: the Y change must be negative */
#define ADXL345_ST_Y_MAX_G 3.7f
#define ADXL345_ST_Z_MIN_G 0.19f
#define ADXL345_ST_Z_MAX_G 6.0f

typedef enum {
    ADXL345_OK = 0,
    ADXL345_EMPTY,
    ADXL345_OVERRUN,
    ADXL345_BAD_ID,
    ADXL345_SELFTEST_FAIL,
    ADXL345_BUS_ERR
} adxl345_status_t;

/* One bus per sensor. read: len bytes starting at register reg (multi-byte, address auto-increment);
 * write: one register. Both return false on a bus failure. delay_ms may be NULL (the host simulation). */
typedef struct {
    bool (*read)(void* ctx, uint8_t reg, uint8_t* buf, uint32_t len);
    bool (*write)(void* ctx, uint8_t reg, uint8_t val);
    void (*delay_ms)(void* ctx, uint32_t ms);
    void* ctx;
} adxl345_bus_t;

/* Decodes one FIFO entry (DATAX0..DATAZ1, little endian, 13-bit sign-extended). */
void adxl345_decode_entry(const uint8_t raw[ADXL345_ENTRY_BYTES], int16_t xyz[3]);

/* True when the change (g) of every axis is inside the limits above. NaN fails. */
bool adxl345_selftest_ok(const float delta_g[3]);

/* ID check, configuration with read-back, optional self-test (about 100 ms of delay_ms). On success the
 * sensor measures with its FIFO in stream mode; on any error it is left in standby. */
adxl345_status_t adxl345_core_init(const adxl345_bus_t* bus, bool self_test);

/* Reads INT_SOURCE and FIFO_STATUS, then up to max entries (at most ADXL345_FIFO_DEPTH) into xyz.
 * *n = entries delivered. OVERRUN: delivered, but the FIFO overflowed since the last read. */
adxl345_status_t adxl345_core_read(const adxl345_bus_t* bus, int16_t xyz[][3], uint32_t max, uint32_t* n);

#ifdef __cplusplus
}
#endif

#endif /* HAL_ADXL345_CORE_H */
