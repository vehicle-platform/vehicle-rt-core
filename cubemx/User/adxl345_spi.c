/**
 * @file adxl345_spi.c
 * @brief hal/adxl345.h on SPI1 for the two vibration sensors (T88, D-156), built only with RTCORE_VIB.
 *
 * Polled, no interrupt and no DMA: the data-ready pins PF9 / PF10 are PROVISIONAL and not in
 * rt-core.ioc, so the vibration task calls hal_adxl_read_fifo() every 10 ms and the driver reads
 * FIFO_STATUS and the entries itself, one 7-byte transaction per entry (the sensor needs 5 us between two
 * FIFO reads: the chip select stays high for that long). 16 entries per 10 ms at 2.5 Mbit/s (the .ioc
 * prescaler 32) are about 0.7 ms of busy time, in the lowest-priority QM task, which every other task
 * preempts. Every HAL wait has a timeout (a stuck bus is HAL_ADXL_BUS_ERR, retried by the task).
 *
 * The .ioc configures SPI1 for the MAX31856 as 4-bit frames, mode 0; this file reconfigures the handle
 * once at the first hal_adxl_init(): 8-bit frames, mode 3 (CPOL 1, CPHA 2nd edge), which the ADXL345
 * needs and the MAX31856 also accepts. The task that owns the EGT sensor later must keep that setting.
 * The only SPI1 user in this image is the vibration task; a second one needs a lock (not built).
 *
 * NOT VERIFIED on the board (tests/bench/vibration_spark.md). Logic: src/hal/adxl345_core.c (host-tested).
 */
#include "hal/adxl345.h"
#include "hal/adxl345_core.h"

#include "cmsis_os2.h"
#include "main.h"
#include "rt_stats.h"

#include <stddef.h>

#define SPI_TIMEOUT_MS 2u
#define CS_HIGH_GAP_US 5u
#define XFER_MAX (1u + ADXL345_ENTRY_BYTES)
#define READ_FLAG 0x80u
#define MULTI_FLAG 0x40u

extern SPI_HandleTypeDef hspi1; /* Src/main.c */
extern uint32_t SystemCoreClock;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} unit_ctx_t;

static unit_ctx_t unit_ctx[HAL_ADXL_UNITS] = {
    {CS_ADXL_ENG_GPIO_Port, CS_ADXL_ENG_Pin},
    {CS_ADXL_ARM_GPIO_Port, CS_ADXL_ARM_Pin},
};
static adxl345_bus_t bus[HAL_ADXL_UNITS];
static bool ready[HAL_ADXL_UNITS];
static bool spi_ready;

static void gap_us(uint32_t us)
{
    const uint32_t cycles = ((SystemCoreClock / 1000000u) * us) + 1u;
    const uint32_t t0 = rt_stats_cycles();
    while ((rt_stats_cycles() - t0) < cycles) {
        /* bounded: the DWT counter runs from rt_stats_init() */
    }
}

static bool xfer(const unit_ctx_t *u, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    HAL_GPIO_WritePin(u->port, u->pin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, len, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(u->port, u->pin, GPIO_PIN_SET);
    gap_us(CS_HIGH_GAP_US);
    return st == HAL_OK;
}

static bool bus_read(void *ctx, uint8_t reg, uint8_t *buf, uint32_t len)
{
    uint8_t tx[XFER_MAX] = {0};
    uint8_t rx[XFER_MAX] = {0};
    if ((len == 0u) || (len > ADXL345_ENTRY_BYTES)) {
        return false;
    }
    /* cppcheck-suppress misra-c2012-11.5 ; DEV-003: ctx is the unit_ctx_t this file registered */
    const unit_ctx_t *u = (const unit_ctx_t *)ctx;
    tx[0] = (uint8_t)(READ_FLAG | ((len > 1u) ? MULTI_FLAG : 0u) | reg);
    if (!xfer(u, tx, rx, (uint16_t)(len + 1u))) {
        return false;
    }
    for (uint32_t i = 0u; i < len; i++) {
        buf[i] = rx[i + 1u];
    }
    return true;
}

static bool bus_write(void *ctx, uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = {reg, val};
    uint8_t rx[2] = {0u, 0u};
    /* cppcheck-suppress misra-c2012-11.5 ; DEV-003: ctx is the unit_ctx_t this file registered */
    const unit_ctx_t *u = (const unit_ctx_t *)ctx;
    return xfer(u, tx, rx, 2u);
}

static void bus_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    (void)osDelay(ms);
}

static hal_adxl_status_t map_status(adxl345_status_t s)
{
    hal_adxl_status_t r = HAL_ADXL_BUS_ERR;
    switch (s) {
    case ADXL345_OK:
        r = HAL_ADXL_OK;
        break;
    case ADXL345_EMPTY:
        r = HAL_ADXL_EMPTY;
        break;
    case ADXL345_OVERRUN:
        r = HAL_ADXL_OVERRUN;
        break;
    case ADXL345_BAD_ID:
        r = HAL_ADXL_BAD_ID;
        break;
    case ADXL345_SELFTEST_FAIL:
        r = HAL_ADXL_SELFTEST_FAIL;
        break;
    case ADXL345_BUS_ERR:
    default:
        r = HAL_ADXL_BUS_ERR;
        break;
    }
    return r;
}

static bool spi_setup(void)
{
    if (!spi_ready) {
        hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
        hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
        hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
        /* Keep SCK driven at its idle-high level while SPE is off between transfers: otherwise the pin
         * floats, rises only after CS is low, and the ADXL345 may count that as a clock edge (bit slip). */
        hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
        spi_ready = (HAL_SPI_Init(&hspi1) == HAL_OK);
    }
    return spi_ready;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/vib_io (own scan unit) */
hal_adxl_status_t hal_adxl_init(hal_adxl_unit_t unit, bool self_test)
{
    if (((uint32_t)unit >= (uint32_t)HAL_ADXL_UNITS) || !spi_setup()) {
        return HAL_ADXL_NOT_INIT;
    }
    bus[unit].read = bus_read;
    bus[unit].write = bus_write;
    bus[unit].delay_ms = bus_delay;
    bus[unit].ctx = &unit_ctx[unit];
    const hal_adxl_status_t s = map_status(adxl345_core_init(&bus[unit], self_test));
    ready[unit] = (s == HAL_ADXL_OK);
    return s;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/vib_io (own scan unit) */
hal_adxl_status_t hal_adxl_read_fifo(hal_adxl_unit_t unit, int16_t xyz[][3], uint32_t max, uint32_t *n)
{
    *n = 0u;
    if (((uint32_t)unit >= (uint32_t)HAL_ADXL_UNITS) || !ready[unit]) {
        return HAL_ADXL_NOT_INIT;
    }
    return map_status(adxl345_core_read(&bus[unit], xyz, max, n));
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/vib_io (own scan unit) */
void hal_adxl_set_notify(hal_adxl_notify_fn fn)
{
    (void)fn; /* PF9 / PF10 are not in the .ioc: the port is polled and never notifies */
}
