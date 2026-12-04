/*
 * IWDG1 supervision glue (T13b slice 2). The only place that refreshes the watchdog: the
 * refresh happens in the supervisor task (the default task, Src/main.c USER CODE 5). Red-zone,
 * invariant-8 code (watchdog/heartbeat).
 *
 * HONEST STATE UNTIL T13c: no supervised task exists yet (the EKF and comms tasks are T13c),
 * so WATCHDOG_EXPECTED_TASKS is 0 and the refresh is EFFECTIVELY UNCONDITIONAL: the default
 * task feeds IWDG1 every 100 ms whatever the other code does. Only the IWDG timeout protects
 * against a hung scheduler or a starved default task. The supervision (services/wdg_sup)
 * takes over the moment WATCHDOG_EXPECTED_TASKS is raised above 0: then every one of that many
 * tasks must register a counter and move it within its window, or the refresh is withheld.
 * The supervisor does NOT supervise itself (a loop that bumps its own counter proves nothing).
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include "services/alive.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Supervised tasks the image creates and must register. Src/main.c asserts at compile time
 * that this equals RTCORE_SUPERVISED_TASKS_CREATED, and watchdog_boot_check() checks the
 * registered count at run time. Raise both together when T13c creates a task. */
#define WATCHDOG_EXPECTED_TASKS 0u

/* Boot, before the scheduler starts: clears the supervision table. */
void watchdog_init(void);

/* Supervised tasks register their alive counter at boot, before the scheduler starts.
 * False when refused (scheduler already running, full, zero window, registration closed). */
bool watchdog_register(const alive_counter_t *counter, uint32_t window_ms);

/* Boot, after the supervised tasks are created and before osKernelStart(): fails closed
 * (Error_Handler, a reset) when the registered count differs from WATCHDOG_EXPECTED_TASKS,
 * then closes registration. */
void watchdog_boot_check(void);

/* One supervisor pass at kernel time now_ms (osKernelGetTickCount, never HAL_GetTick: the
 * tick the pass ages on must be the one a hung scheduler stops). Refreshes IWDG1 only when
 * allowed (see above); after WDG_RESET_STABLE_MS of refreshed run it clears the consecutive
 * IWDG-reset counter. Returns true when it refreshed. */
bool watchdog_service(uint32_t now_ms);

/* Diagnostics: bit i set = task i stalled at the last pass; refreshes withheld since boot. */
uint32_t watchdog_stalled_mask(void);
uint32_t watchdog_withheld_count(void);

#ifdef __cplusplus
}
#endif

#endif /* WATCHDOG_H */
