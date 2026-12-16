#ifndef HAL_ADXL345_H
#define HAL_ADXL345_H

/*
 * The two ADXL345 accelerometers of the vibration features (T88, D-156): engine hanger and rear
 * swingarm, on SPI1. HAL-free interface; only services/vib_io includes it (CI layering check), and
 * only the vibration task calls it (one consumer, no lock). Never from an ISR.
 *
 * Fixed configuration (hal/adxl345_core.h): 1600 Hz output rate, +-16 g full resolution
 * (3.9 mg/LSB, +-4095 LSB), FIFO in stream mode with a watermark of ADXL345_FIFO_WATERMARK entries.
 * The FIFO holds 32 entries = 20 ms at 1600 Hz, so the caller must drain at least every 20 ms; a
 * longer gap loses samples and the next read reports HAL_ADXL_OVERRUN.
 *
 * Data-ready / watermark notification: INT1 of the two sensors is PF9 / PF10, which are PROVISIONAL
 * pins (h743-pin-plan v0.2) and are NOT in rt-core.ioc, so the target port does not use an interrupt:
 * the task polls hal_adxl_read_fifo() (FIFO_STATUS) every 10 ms. A port that has the interrupt calls the
 * hook registered with hal_adxl_set_notify(); the host fake calls it when the watermark is reached.
 * The hook runs in the port's context (an ISR on the target) and must only set a flag.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { HAL_ADXL_ENGINE = 0, HAL_ADXL_SWINGARM = 1, HAL_ADXL_UNITS = 2 } hal_adxl_unit_t;

typedef enum {
    HAL_ADXL_OK = 0,        /* init done, or n >= 1 samples delivered */
    HAL_ADXL_EMPTY,         /* the FIFO holds no sample (n = 0) */
    HAL_ADXL_OVERRUN,       /* n >= 1 samples delivered, but samples were lost BEFORE them */
    HAL_ADXL_BAD_ID,        /* DEVID is not 0xE5: no sensor, or a wrong part */
    HAL_ADXL_SELFTEST_FAIL, /* the self-test change is outside the limits */
    HAL_ADXL_BUS_ERR,       /* SPI failure or configuration read-back mismatch */
    HAL_ADXL_NOT_INIT       /* the port is not bound to hardware, or init has not succeeded */
} hal_adxl_status_t;

/* Configures the sensor (and runs the self-test when self_test is set; it blocks about 100 ms).
 * Bounded. Safe to call again after an error. */
hal_adxl_status_t hal_adxl_init(hal_adxl_unit_t unit, bool self_test);

/* Takes up to max entries (x, y, z raw LSB, time order, +-4095) from the FIFO into xyz; *n is the
 * count. Bounded: at most 32 entries per call. */
hal_adxl_status_t hal_adxl_read_fifo(hal_adxl_unit_t unit, int16_t xyz[][3], uint32_t max, uint32_t* n);

typedef void (*hal_adxl_notify_fn)(hal_adxl_unit_t unit);

/* Registers the watermark hook (NULL removes it). See above: the target port never calls it. */
void hal_adxl_set_notify(hal_adxl_notify_fn fn);

#ifdef __cplusplus
}
#endif

#endif /* HAL_ADXL345_H */
