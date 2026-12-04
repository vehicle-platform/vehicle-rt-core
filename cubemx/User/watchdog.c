/**
 * @file watchdog.c
 * @brief IWDG1 refresh gated by services/wdg_sup (T13b slice 2).
 *
 * IWDG1 is started by MX_IWDG1_Init (prescaler 16, reload 1000, about 0.5 s at the 32 kHz LSI).
 * A withheld refresh therefore ends in a reset within that time, and the reset cause is
 * reported as IWDG1 by boot_reset_cause() (T77). The refresh call below is the only one in the
 * image (CI greps for it); the debug freeze (__HAL_DBGMCU_FREEZE_IWDG1) is set in main().
 */
#include "watchdog.h"

#include "main.h"
#include "services/wdg_sup.h"

extern IWDG_HandleTypeDef hiwdg1;

static wdg_sup_t sup;
static alive_counter_t supervisor_alive;
static uint32_t withheld;

void watchdog_init(void)
{
    wdg_sup_init(&sup, WATCHDOG_EXPECTED_TASKS);
    alive_init(&supervisor_alive);
    withheld = 0u;
    if (!wdg_sup_register(&sup, &supervisor_alive, WATCHDOG_SUPERVISOR_WINDOW_MS)) {
        Error_Handler();
    }
}

bool watchdog_register(const alive_counter_t *counter, uint32_t window_ms)
{
    return wdg_sup_register(&sup, counter, window_ms);
}

bool watchdog_service(uint32_t now_ms)
{
    bool refreshed = false;

    alive_bump(&supervisor_alive);
    if (wdg_sup_all_alive(&sup, now_ms)) {
        refreshed = (HAL_IWDG_Refresh(&hiwdg1) == HAL_OK);
    }
    if (!refreshed && (withheld < UINT32_MAX)) {
        withheld++;
    }
    return refreshed;
}

uint32_t watchdog_stalled_mask(void)
{
    return wdg_sup_stalled_mask(&sup);
}

uint32_t watchdog_withheld_count(void)
{
    return withheld;
}
