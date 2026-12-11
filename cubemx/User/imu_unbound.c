/**
 * @file imu_unbound.c
 * @brief PROVISIONAL target binding of hal/imu.h: no IMU port exists on the H743 yet (T13c).
 *
 * Reports HAL_IMU_ERR for the configuration and every pop, which is the documented state of an
 * IMU that is not initialised (hal/imu.h): services/imu then yields INVALID samples, the EKF
 * task still completes its cycles (INVALID outputs, so 0x020 carries no lean) and the safety
 * node falls back to its own IMU (D-042). Replace this file with the SPI/DMA port when the IMU
 * is wired; nothing else changes. Not a safety decision: an absent IMU never loosens anything.
 */
#include "hal/imu.h"

#include <stddef.h>

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/imu (own scan unit) */
hal_imu_status_t hal_imu_get_config(hal_imu_config_t *cfg)
{
    (void)cfg;
    return HAL_IMU_ERR;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/imu (own scan unit) */
hal_imu_status_t hal_imu_pop(hal_imu_sample_t *out)
{
    (void)out;
    return HAL_IMU_ERR;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/imu (own scan unit) */
void hal_imu_flush(void)
{
    /* nothing to discard */
}
