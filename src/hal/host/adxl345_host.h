#ifndef HAL_HOST_ADXL345_HOST_H
#define HAL_HOST_ADXL345_HOST_H

/*
 * Host implementation of hal/adxl345.h (D-034): one FIFO of 32 entries per sensor that tests fill with
 * synthetic samples, plus fault injection (wrong ID, failed init, bus error, FIFO overflow). Single
 * thread: the tests call it from the thread that steps the vibration task.
 */

#include "hal/adxl345.h"
#include "hal/adxl345_core.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Empty FIFOs, ID 0xE5, no fault, not initialised, no hook, counters 0. */
void adxl_host_reset(void);

/* The DEVID the fake answers with at init (default ADXL345_DEVID). */
void adxl_host_set_id(hal_adxl_unit_t unit, uint8_t id);

/* While not HAL_ADXL_OK, hal_adxl_init() returns this status after the ID check. */
void adxl_host_set_init_status(hal_adxl_unit_t unit, hal_adxl_status_t status);

/* While set, hal_adxl_read_fifo() returns HAL_ADXL_BUS_ERR. */
void adxl_host_set_bus_error(hal_adxl_unit_t unit, bool error);

/* Appends one entry. A full FIFO (32) drops it and the next read reports HAL_ADXL_OVERRUN. Calls the
 * hook when the level reaches ADXL345_FIFO_WATERMARK. False when dropped. */
bool adxl_host_push(hal_adxl_unit_t unit, int16_t x, int16_t y, int16_t z);

uint32_t adxl_host_level(hal_adxl_unit_t unit);
uint32_t adxl_host_init_count(hal_adxl_unit_t unit);
/* True when the last hal_adxl_init() of the unit asked for the self-test. */
bool adxl_host_last_self_test(hal_adxl_unit_t unit);

#ifdef __cplusplus
}
#endif

#endif /* HAL_HOST_ADXL345_HOST_H */
