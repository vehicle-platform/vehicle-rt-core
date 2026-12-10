#include "services/power_io.h"

static bool hold_commanded = true;

hal_kl15_t power_io_kl15(void)
{
    return hal_power_kl15();
}

void power_io_set_hold(bool asserted)
{
    hold_commanded = asserted;
    hal_power_set_hold(asserted);
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: read back by the tests
bool power_io_hold_commanded(void)
{
    return hold_commanded;
}
