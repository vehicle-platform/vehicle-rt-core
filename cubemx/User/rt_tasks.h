/*
 * The supervised FreeRTOS tasks of the H743 image (T13c slice 1): the comms task and the EKF
 * task, created statically (no heap) and registered with the watchdog supervision. Red-zone,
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
 * registers both alive counters. False when anything failed: the caller must fail closed
 * (Error_Handler). */
bool rt_tasks_create(void);

#ifdef __cplusplus
}
#endif

#endif /* RT_TASKS_H */
