#include "hal/host/adxl345_host.h"

#include <stddef.h>

typedef struct {
    int16_t fifo[ADXL345_FIFO_DEPTH][3];
    uint32_t level;
    uint32_t head;
    uint8_t id;
    hal_adxl_status_t init_status;
    bool bus_error;
    bool inited;
    bool overrun;
    bool last_self_test;
    uint32_t init_count;
} unit_t;

static unit_t units[HAL_ADXL_UNITS];
static hal_adxl_notify_fn hook;

static bool valid(hal_adxl_unit_t u)
{
    return (u == HAL_ADXL_ENGINE) || (u == HAL_ADXL_SWINGARM);
}

void adxl_host_reset(void)
{
    for (uint32_t i = 0u; i < (uint32_t)HAL_ADXL_UNITS; i++) {
        unit_t* u = &units[i];
        u->level = 0u;
        u->head = 0u;
        u->id = ADXL345_DEVID;
        u->init_status = HAL_ADXL_OK;
        u->bus_error = false;
        u->inited = false;
        u->overrun = false;
        u->last_self_test = false;
        u->init_count = 0u;
    }
    hook = NULL;
}

void adxl_host_set_id(hal_adxl_unit_t unit, uint8_t id)
{
    if (valid(unit)) {
        units[unit].id = id;
    }
}

void adxl_host_set_init_status(hal_adxl_unit_t unit, hal_adxl_status_t status)
{
    if (valid(unit)) {
        units[unit].init_status = status;
    }
}

void adxl_host_set_bus_error(hal_adxl_unit_t unit, bool error)
{
    if (valid(unit)) {
        units[unit].bus_error = error;
    }
}

bool adxl_host_push(hal_adxl_unit_t unit, int16_t x, int16_t y, int16_t z)
{
    if (!valid(unit)) {
        return false;
    }
    unit_t* u = &units[unit];
    if (!u->inited) {
        return false; /* a sensor in standby produces nothing */
    }
    if (u->level >= ADXL345_FIFO_DEPTH) {
        u->overrun = true;
        return false;
    }
    const uint32_t at = (u->head + u->level) % ADXL345_FIFO_DEPTH;
    u->fifo[at][0] = x;
    u->fifo[at][1] = y;
    u->fifo[at][2] = z;
    u->level++;
    if ((u->level == ADXL345_FIFO_WATERMARK) && (hook != NULL)) {
        hook(unit);
    }
    return true;
}

uint32_t adxl_host_level(hal_adxl_unit_t unit)
{
    return valid(unit) ? units[unit].level : 0u;
}

uint32_t adxl_host_init_count(hal_adxl_unit_t unit)
{
    return valid(unit) ? units[unit].init_count : 0u;
}

bool adxl_host_last_self_test(hal_adxl_unit_t unit)
{
    return valid(unit) && units[unit].last_self_test;
}

hal_adxl_status_t hal_adxl_init(hal_adxl_unit_t unit, bool self_test)
{
    if (!valid(unit)) {
        return HAL_ADXL_NOT_INIT;
    }
    unit_t* u = &units[unit];
    u->init_count++;
    u->last_self_test = self_test;
    u->inited = false;
    if (u->id != ADXL345_DEVID) {
        return HAL_ADXL_BAD_ID;
    }
    if (u->init_status != HAL_ADXL_OK) {
        return u->init_status;
    }
    u->level = 0u;
    u->head = 0u;
    u->overrun = false;
    u->inited = true;
    return HAL_ADXL_OK;
}

hal_adxl_status_t hal_adxl_read_fifo(hal_adxl_unit_t unit, int16_t xyz[][3], uint32_t max, uint32_t* n)
{
    *n = 0u;
    if (!valid(unit) || !units[unit].inited) {
        return HAL_ADXL_NOT_INIT;
    }
    unit_t* u = &units[unit];
    if (u->bus_error) {
        return HAL_ADXL_BUS_ERR;
    }
    while ((u->level > 0u) && (*n < max)) {
        xyz[*n][0] = u->fifo[u->head][0];
        xyz[*n][1] = u->fifo[u->head][1];
        xyz[*n][2] = u->fifo[u->head][2];
        u->head = (u->head + 1u) % ADXL345_FIFO_DEPTH;
        u->level--;
        (*n)++;
    }
    const bool overrun = u->overrun && (*n > 0u);
    if (overrun) {
        u->overrun = false;
    }
    if (*n == 0u) {
        return HAL_ADXL_EMPTY;
    }
    return overrun ? HAL_ADXL_OVERRUN : HAL_ADXL_OK;
}

void hal_adxl_set_notify(hal_adxl_notify_fn fn)
{
    hook = fn;
}
