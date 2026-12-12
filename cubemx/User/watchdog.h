/*
 * IWDG1 supervision glue (T13b slice 2). The only place that refreshes the watchdog: the
 * refresh happens in the supervisor task (the default task, Src/main.c USER CODE 5). Red-zone,
 * invariant-8 code (watchdog/heartbeat).
 *
 * STATE (T13c slice 1): the EKF task and the comms task (User/rt_tasks.c) are created and register
 * their alive counters, so WATCHDOG_EXPECTED_TASKS is 2 and the refresh is CONDITIONAL: the default
 * task feeds IWDG1 only when every expected task's counter moved within its window (RT_APP_*_WDG_WINDOW_MS
 * of app/rt_app.h), else the refresh is withheld and the IWDG1 resets the node within its 0.5 s
 * timeout. A build with WATCHDOG_EXPECTED_TASKS 0 would feed unconditionally (watchdog.c); it is not
 * a configuration of this image. The supervisor task is the default task (Src/main.c USER CODE 5).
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
 * registered count at run time. Raise both together when a supervised task is created. */
#define WATCHDOG_EXPECTED_TASKS 2u /* the EKF task and the comms task, User/rt_tasks.c (T13c slice 1) */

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
 * allowed (see above); after RESET_LOOP_STABLE_MS of refreshed run it clears the
 * consecutive-unplanned-reset record. Returns true when it refreshed. */
bool watchdog_service(uint32_t now_ms);

/* Diagnostics: bit i set = task i stalled at the last pass; refreshes withheld since boot. */
uint32_t watchdog_stalled_mask(void);
uint32_t watchdog_withheld_count(void);

#ifdef __cplusplus
}
#endif

#endif /* WATCHDOG_H */
