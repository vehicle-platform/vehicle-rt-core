#ifndef SERVICES_VIB_IO_H
#define SERVICES_VIB_IO_H

/*
 * Sensor access of the vibration task (T88, D-156): the two ADXL345 accelerometers (hal/adxl345.h) and
 * the spark input capture (hal/spark_capture.h) behind one service, so features/vibration never
 * includes hal/ (CI layering). A thin pass-through that renames the HAL statuses; it holds no state
 * and adds no logic. Vibration task only (one consumer); never from an ISR. This header does not
 * bring in the HAL headers.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { VIB_IO_ENGINE = 0, VIB_IO_SWINGARM = 1, VIB_IO_UNITS = 2 } vib_io_unit_t;

typedef enum {
    VIB_IO_OK = 0,
    VIB_IO_EMPTY,
    VIB_IO_OVERRUN, /* samples delivered, but some were lost before them */
    VIB_IO_FAULT_ID,
    VIB_IO_FAULT_SELFTEST,
    VIB_IO_FAULT_BUS,
    VIB_IO_NOT_INIT
} vib_io_status_t;

/* The sensor configuration the vibration core is scaled for (hal/adxl345_core.h; tests check it). */
#define VIB_IO_ODR_HZ 1600u
#define VIB_IO_G_PER_LSB 0.0039f
#define VIB_IO_SAT_LSB 4095
#define VIB_IO_FIFO_DEPTH 32u

vib_io_status_t vib_io_accel_init(vib_io_unit_t unit, bool self_test);

/* Up to max entries (raw LSB x, y, z) into xyz, *n = delivered. Bounded: at most 32 per call. */
vib_io_status_t vib_io_accel_read(vib_io_unit_t unit, int16_t xyz[][3], uint32_t max, uint32_t* n);

/* False: the spark capture is not configured in this image; the spark state stays UNAVAILABLE. */
bool vib_io_spark_init(void);
uint32_t vib_io_spark_tick_hz(void);
uint32_t vib_io_spark_now(void);
uint32_t vib_io_spark_read(uint32_t* stamps, uint32_t max, uint32_t* lost);

#ifdef __cplusplus
}
#endif

#endif /* SERVICES_VIB_IO_H */
