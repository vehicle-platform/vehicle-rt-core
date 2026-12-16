/*
 * The FreeRTOS tasks of the H743 image (T13c), created statically (no heap): the comms task and the
 * EKF task, registered with the watchdog supervision, and the derived-signal task (slice 2), which is
 * QM, runs below the supervisor and is deliberately not registered. Red-zone,
 * invariant-8 code (watchdog supervision, safety-frame path). The task bodies are the portable
 * steps of app/rt_app; this file only owns the RTOS objects, the periods and the WCET brackets.
 */
#ifndef RT_TASKS_H
#define RT_TASKS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Supervised tasks this file creates (and registers with watchdog_register()). Src/main.c
 * asserts at compile time that RTCORE_SUPERVISED_TASKS_CREATED equals this and
 * WATCHDOG_EXPECTED_TASKS. */
#define RT_TASKS_SUPERVISED 2u

/* Boot, before osKernelStart(), after watchdog_init() and rt_stats_init(): boots app/rt_app
 * (the vehicle-bus tester stays closed while boot_reset_loop_latched()), creates the EKF task
 * (priority above the comms task) and the comms task with static control blocks and stacks, and
 * registers both alive counters; then the derived task, unless this boot follows an unplanned reset
 * (boot_reset_loop_count() above 0), and under the same condition the log task (RTCORE_LOG_CARD) and the vibration task (RTCORE_VIB). Checks the priority order against the supervisor. False when
 * anything failed: the caller must fail closed (Error_Handler). */
bool rt_tasks_create(void);

#ifdef __cplusplus
}
#endif

#endif /* RT_TASKS_H */
