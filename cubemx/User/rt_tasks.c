/**
 * @file rt_tasks.c
 * @brief The comms task and the EKF task of the H743 image (T13c slice 1), see rt_tasks.h.
 *
 * Priorities (cornering README, task priority table): FDCAN/IMU ISRs, then the EKF task (20 ms,
 * the highest task priority), then the comms task (1 ms), then the default task (the watchdog
 * supervisor, 100 ms, Src/main.c). The supervisor sits below both on purpose: a task that
 * monopolises the CPU starves the refresh and ends in the IWDG1 reset, the same outcome as a
 * stalled counter.
 *
 * Each step is bracketed by the DWT probe of its task (rt_stats, budgets in
 * services/wcet_budgets.h). The periods use osDelayUntil on the kernel tick; a task that overran
 * its period resynchronises to the current tick instead of running a burst of catch-up passes.
 * Every static object lives in .bss (DTCM): no allocation at run time (invariant 5).
 */
#include "rt_tasks.h"

#include "app/rt_app.h"
#include "boot_checks.h"
#include "can_port_fdcan.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "main.h"
#include "platform.h"
#include "rt_stats.h"
#include "watchdog.h"

/* PROVISIONAL stack sizes, deliberately generous for the -O0 Debug image: the first H743 run reads the
 * high-water marks (rt_stats_collect) and the sizes are trimmed by a recorded change. */
#define EKF_TASK_STACK_WORDS 768u
#define COMMS_TASK_STACK_WORDS 2048u
/* The vehicle port refuses every write until the tester slice (can_port_fdcan.c, D-021, D-037). */
#define RT_TASKS_VEHICLE_TX_CAPABLE 0
#define EKF_PERIOD_TICKS PLATFORM_EKF_LEAN_CYCLE_TIME_MS
#define COMMS_PERIOD_TICKS RT_APP_COMMS_PERIOD_MS

_Static_assert(WATCHDOG_EXPECTED_TASKS == RT_TASKS_SUPERVISED, "supervised task count mismatch");
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

static osThreadId_t ekf_handle;
static osThreadId_t comms_handle;
static uint32_t ekf_stack[EKF_TASK_STACK_WORDS];
static uint32_t comms_stack[COMMS_TASK_STACK_WORDS];
static StaticTask_t ekf_tcb;
static StaticTask_t comms_tcb;

static void sleep_until_next(uint32_t *next_tick, uint32_t period)
{
    *next_tick += period;
    if (osDelayUntil(*next_tick) != osOK) {
        *next_tick = osKernelGetTickCount(); /* overran: resynchronise, no catch-up burst */
    }
}

static void ekf_task(void *argument)
{
    (void)argument;
    uint32_t next = osKernelGetTickCount();
    for (;;) {
        rt_stats_begin(RT_PROBE_EKF);
        rt_app_ekf_step(osKernelGetTickCount());
        (void)rt_stats_end(RT_PROBE_EKF);
        sleep_until_next(&next, EKF_PERIOD_TICKS);
    }
}

static void comms_task(void *argument)
{
    (void)argument;
    uint32_t next = osKernelGetTickCount();
    for (;;) {
        rt_stats_begin(RT_PROBE_COMMS);
        rt_app_comms_step();
        (void)rt_stats_end(RT_PROBE_COMMS);
        sleep_until_next(&next, COMMS_PERIOD_TICKS);
    }
}

static bool create_task(osThreadId_t *handle, osThreadFunc_t fn, const char *name, StaticTask_t *tcb,
                        uint32_t *stack, uint32_t stack_bytes, osPriority_t prio)
{
    const osThreadAttr_t attr = {
        .name = name,
        .cb_mem = tcb,
        .cb_size = sizeof(StaticTask_t),
        .stack_mem = stack,
        .stack_size = stack_bytes,
        .priority = prio,
    };
    *handle = osThreadNew(fn, NULL, &attr);
    return *handle != NULL;
}

bool rt_tasks_create(void)
{
#if defined(RTCORE_BOOT_START_FDCAN)
    /* Bring-up build: bind the ports before the boot sets the filters, start them after. The
     * vehicle port is bus monitoring only (can_port_fdcan.h); no frame is ever transmitted on it
     * by this image (D-021, D-037). Without this option the ports stay unbound: every CAN access
     * is refused (CAN_PORT_ERR_CLOSED), the comms logic runs fail-closed and nothing is sent. */
    bool ok = can_port_fdcan_bind(CAN_PORT_VEHICLE, &hfdcan1) && can_port_fdcan_bind(CAN_PORT_PLATFORM, &hfdcan2);
#else
    bool ok = true;
#endif
    /* The vehicle-bus tester stays off (a) for the whole boot while the consecutive-IWDG-reset latch
     * holds: a node in a reset loop must not talk to the ECU; and (b) while this image's vehicle port
     * cannot transmit (RT_TASKS_VEHICLE_TX_CAPABLE 0, tester slice not done): an open tester whose
     * requests never leave would read the ECU as silent and let the KL15 software bound (60 s) start
     * a key-off sequence on every boot (safety review MAJOR-1). Closed, the tester reads NOT_RUNNING. */
    ok = ok && rt_app_boot(boot_wdg_reset_latched() || (RT_TASKS_VEHICLE_TX_CAPABLE == 0));
#if defined(RTCORE_BOOT_START_FDCAN)
    /* The acceptance filters must have been accepted before the controllers join the bus. */
    ok = ok && rt_app_status()->filters_ok && can_port_fdcan_start(CAN_PORT_VEHICLE, BOOT_FDCAN1_EXPECTED_BPS) &&
         can_port_fdcan_start(CAN_PORT_PLATFORM, BOOT_FDCAN2_EXPECTED_BPS);
#endif
    ok = ok && watchdog_register(rt_app_ekf_alive(), RT_APP_EKF_WDG_WINDOW_MS);
    ok = ok && watchdog_register(rt_app_comms_alive(), RT_APP_COMMS_WDG_WINDOW_MS);
    ok = ok && create_task(&ekf_handle, ekf_task, "ekfTask", &ekf_tcb, ekf_stack, (uint32_t)sizeof(ekf_stack),
                           osPriorityHigh);
    ok = ok && create_task(&comms_handle, comms_task, "commsTask", &comms_tcb, comms_stack,
                           (uint32_t)sizeof(comms_stack), osPriorityAboveNormal);
    return ok;
}
