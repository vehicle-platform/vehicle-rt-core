#include "hal/host/power_io_host.h"

static hal_kl15_t kl15_level;
static bool hold_level;
static uint32_t hold_writes;

void power_io_host_reset(void)
{
    kl15_level = HAL_KL15_UNKNOWN;
    hold_level = false;
    hold_writes = 0u;
}

void power_io_host_set_kl15(hal_kl15_t level)
{
    kl15_level = level;
}

bool power_io_host_hold(void)
{
    return hold_level;
}

uint32_t power_io_host_hold_writes(void)
{
    return hold_writes;
}

hal_kl15_t hal_power_kl15(void)
{
    return kl15_level;
}

void hal_power_set_hold(bool asserted)
{
    hold_level = asserted;
    hold_writes++;
}
