#ifndef APP_RT_APP_H
#define APP_RT_APP_H

/*
 * The portable body of the H7 supervised tasks (T13c slice 1): the objects the comms task and
 * the EKF task share, their boot order and one step function per task. The RTOS side
 * (cubemx/User/rt_tasks.c) only creates the static tasks, registers their alive counters with
 * the watchdog supervision and calls these steps; nothing here includes an RTOS or HAL header,
 * so the same code runs in the host tests.
 *
 * Boot order (cornering README, "Boot order"), all before the scheduler:
 *   rt_app_boot(): can_if, diag, vehicle_signals, the vehicle tester (client) unless inhibited,
 *   the UDS server, the republisher, the heartbeat, the 0x082 monitor, the lean link and EKF,
 *   the EKF alive registration, 0x020, the key-off glue, the derived-input and ride-record hand-overs, the acceptance filters.
 *
 * Tasks:
 *   comms task (priority 2, period RT_APP_COMMS_PERIOD_MS): rt_app_comms_step() runs
 *     comms_pass(), the ONE call of the key-off glue step (every RT_APP_KEYOFF_PERIOD_MS, CI
 *     enforces the single call site), then bumps its alive counter.
 *   EKF task (priority 1, period PLATFORM_EKF_LEAN_CYCLE_TIME_MS): rt_app_ekf_step() runs
 *     lean_ekf_step(), which bumps the EKF alive counter at the end of a complete cycle.
 * Both counters are supervised by services/wdg_sup through cubemx/User/watchdog.c: the IWDG1 is
 * refreshed only while both tasks complete cycles within their windows.
 *
 * The derived-signal task (D-070, QM) is not stepped here: this file must not include the derived
 * headers (CI). rt_app_boot() only initialises the hand-over the comms task publishes into
 * (services/derived_inputs); the task itself lives in cubemx/User/rt_tasks.c, below both
 * supervised tasks and the supervisor, and nothing here waits for it.
 */

#include "services/alive.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Comms task period (cornering README: at most VEHICLE_CL250_CLIENT_STEP_MAX_MS, D-053). */
#define RT_APP_COMMS_PERIOD_MS 1u

/* The key-off glue runs once per this period (D-138: the 0x121 request cycle is 100 ms). */
#define RT_APP_KEYOFF_PERIOD_MS 100u

/* Watchdog windows (PROVISIONAL until measured on the H743): the supervisor pass is 100 ms and
 * the IWDG1 timeout about 500 ms, so a stalled task is seen at most one supervisor period after
 * its window ends and the reset follows within the IWDG timeout of the last refresh. The first
 * cycle of each task completes within a few ms of the scheduler start (README follow-up: below
 * about 400 ms). */
#define RT_APP_COMMS_WDG_WINDOW_MS 150u
#define RT_APP_EKF_WDG_WINDOW_MS 150u

typedef struct {
    bool booted;           /* rt_app_boot() ran to the end of its setup */
    bool filters_ok;       /* both CAN ports accepted their acceptance filters */
    bool tester_inhibited; /* the vehicle tester was kept off at boot (reset-loop latch) */
    bool tester_open;      /* the vehicle tester (UDS client) opened */
    bool keyoff_rx_ok;     /* the 0x122 receiver of the key-off glue registered */
} rt_app_status_t;

/* Boot, once, before the scheduler. tester_inhibited keeps the vehicle-bus tester closed for
 * the whole boot (the reset-loop latch, boot_reset_loop_latched()): nothing is ever
 * sent on the vehicle bus then, every other function still runs. Returns false when a part of
 * the setup failed (the caller must fail closed); a refused CAN filter set (an unbound or
 * unstarted port) is NOT a setup failure, it reads in rt_app_status()->filters_ok. */
bool rt_app_boot(bool tester_inhibited);

const rt_app_status_t* rt_app_status(void);

/* The alive counters for the watchdog registration (valid after rt_app_boot()). */
const alive_counter_t* rt_app_comms_alive(void);
const alive_counter_t* rt_app_ekf_alive(void);

/* One comms task period. Does nothing before a successful rt_app_boot(). */
void rt_app_comms_step(void);

/* One EKF task period at kernel time now_ms. Does nothing before a successful rt_app_boot(). */
void rt_app_ekf_step(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* APP_RT_APP_H */
