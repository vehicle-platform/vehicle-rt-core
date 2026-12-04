/*
 * IWDG1 supervision glue (T13b slice 2). The only place that refreshes the watchdog: the
 * refresh happens in the supervisor task (the default task, Src/main.c USER CODE 5), and only
 * when services/wdg_sup says every expected task checked in within its window. Never from an
 * ISR, the idle hook or a timer callback. Red-zone, invariant-8 code (watchdog/heartbeat).
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include "services/alive.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Supervised tasks the image must register before the watchdog is fed: today only the
 * supervisor loop itself; the EKF and comms tasks raise this when T13c creates them. */
#define WATCHDOG_EXPECTED_TASKS 1u

/* Alive window of the supervisor loop in ms (loop period 100 ms, with margin). */
#define WATCHDOG_SUPERVISOR_WINDOW_MS 300u

/* Boot, before the scheduler starts: clears the table and registers the supervisor loop. */
void watchdog_init(void);

/* Other tasks register their alive counter here at boot (before the first service call).
 * False when refused (full, zero window, registration closed). */
bool watchdog_register(const alive_counter_t *counter, uint32_t window_ms);

/* One supervisor pass: bumps the supervisor loop's own counter, evaluates every task and
 * refreshes IWDG1 only if all are alive. Returns true when it refreshed. */
bool watchdog_service(uint32_t now_ms);

/* Diagnostics: bit i set = task i stalled at the last pass; refreshes withheld since boot. */
uint32_t watchdog_stalled_mask(void);
uint32_t watchdog_withheld_count(void);

#ifdef __cplusplus
}
#endif

#endif /* WATCHDOG_H */
