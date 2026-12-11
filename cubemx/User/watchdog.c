/**
 * @file watchdog.c
 * @brief IWDG1 refresh gated by services/wdg_sup (T13b slice 2), see watchdog.h.
 *
 * IWDG1 is started by MX_IWDG1_Init (prescaler 16, reload 1000, about 0.5 s at the 32 kHz LSI).
 * A withheld refresh therefore ends in a reset within that time, and the reset cause is
 * reported as IWDG1 by boot_reset_cause() (T77). The refresh call below is the only one in the
 * image (CI greps and disassembles for it); the debug freeze (__HAL_DBGMCU_FREEZE_IWDG1) is
 * set in main().
 */
#include "watchdog.h"

#include "FreeRTOS.h"
#include "boot_checks.h"
#include "hal/wdg_reset_count.h"
#include "main.h"
#include "services/wdg_sup.h"
#include "task.h"

extern IWDG_HandleTypeDef hiwdg1;

_Static_assert(WATCHDOG_EXPECTED_TASKS <= WDG_SUP_MAX_TASKS, "too many supervised tasks");

static wdg_sup_t sup;
static uint32_t withheld;
static bool run_started;
static uint32_t run_start_ms;
static bool counter_cleared;

void watchdog_init(void)
{
    wdg_sup_init(&sup, WATCHDOG_EXPECTED_TASKS);
    withheld = 0u;
    run_started = false;
    counter_cleared = false;
}

bool watchdog_register(const alive_counter_t *counter, uint32_t window_ms)
{
    return (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) &&
           wdg_sup_register(&sup, counter, window_ms);
}

void watchdog_boot_check(void)
{
    if (wdg_sup_registered(&sup) != WATCHDOG_EXPECTED_TASKS) {
        Error_Handler();
    }
    wdg_sup_close(&sup);
}

bool watchdog_service(uint32_t now_ms)
{
    bool refreshed = false;
#if WATCHDOG_EXPECTED_TASKS == 0u
    /* A build without supervised tasks: unconditional, see watchdog.h (not this image). */
    const bool allowed = true;
#else
    const bool allowed = wdg_sup_all_alive(&sup, now_ms);
#endif

    if (allowed) {
        refreshed = (HAL_IWDG_Refresh(&hiwdg1) == HAL_OK);
    }
    if (!refreshed && (withheld < UINT32_MAX)) {
        withheld++;
    }
    /* A stable run (refreshed for WDG_RESET_STABLE_MS) ends the consecutive-reset count. */
    if (refreshed && !counter_cleared) {
        if (!run_started) {
            run_started = true;
            run_start_ms = now_ms;
        } else if ((uint32_t)(now_ms - run_start_ms) >= WDG_RESET_STABLE_MS) {
            boot_wdg_reset_count_clear();
            counter_cleared = true;
        } else {
            /* not stable yet */
        }
    } else if (!refreshed) {
        run_started = false; /* a withheld pass restarts the stable-run timer */
    } else {
        /* already cleared */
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
