#include "services/vib_io.h"

#include "hal/adxl345.h"
#include "hal/adxl345_core.h"
#include "hal/spark_capture.h"

_Static_assert((uint32_t)VIB_IO_UNITS == (uint32_t)HAL_ADXL_UNITS, "unit lists match");
_Static_assert(VIB_IO_ODR_HZ == ADXL345_ODR_HZ, "the scale of the vibration core is the driver's");
_Static_assert(VIB_IO_SAT_LSB == ADXL345_SAT_LSB, "the scale of the vibration core is the driver's");
_Static_assert(VIB_IO_FIFO_DEPTH == ADXL345_FIFO_DEPTH, "the drain size is the FIFO depth");

static vib_io_status_t map_status(hal_adxl_status_t s)
{
    vib_io_status_t r = VIB_IO_NOT_INIT;
    switch (s) {
    case HAL_ADXL_OK:
        r = VIB_IO_OK;
        break;
    case HAL_ADXL_EMPTY:
        r = VIB_IO_EMPTY;
        break;
    case HAL_ADXL_OVERRUN:
        r = VIB_IO_OVERRUN;
        break;
    case HAL_ADXL_BAD_ID:
        r = VIB_IO_FAULT_ID;
        break;
    case HAL_ADXL_SELFTEST_FAIL:
        r = VIB_IO_FAULT_SELFTEST;
        break;
    case HAL_ADXL_BUS_ERR:
        r = VIB_IO_FAULT_BUS;
        break;
    case HAL_ADXL_NOT_INIT:
    default:
        r = VIB_IO_NOT_INIT;
        break;
    }
    return r;
}

static hal_adxl_unit_t map_unit(vib_io_unit_t u)
{
    return (u == VIB_IO_SWINGARM) ? HAL_ADXL_SWINGARM : HAL_ADXL_ENGINE;
}

vib_io_status_t vib_io_accel_init(vib_io_unit_t unit, bool self_test)
{
    return map_status(hal_adxl_init(map_unit(unit), self_test));
}

vib_io_status_t vib_io_accel_read(vib_io_unit_t unit, int16_t xyz[][3], uint32_t max, uint32_t* n)
{
    return map_status(hal_adxl_read_fifo(map_unit(unit), xyz, max, n));
}

bool vib_io_spark_init(void)
{
    return hal_spark_init();
}

uint32_t vib_io_spark_tick_hz(void)
{
    return hal_spark_tick_hz();
}

uint32_t vib_io_spark_now(void)
{
    return hal_spark_now();
}

uint32_t vib_io_spark_read(uint32_t* stamps, uint32_t max, uint32_t* lost)
{
    return hal_spark_read(stamps, max, lost);
}
