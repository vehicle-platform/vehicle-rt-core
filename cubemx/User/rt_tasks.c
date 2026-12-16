/**
 * @file rt_tasks.c
 * @brief The comms, EKF and derived-signal tasks of the H743 image (T13c), see rt_tasks.h.
 *
 * Priorities (cornering README, task priority table): FDCAN/IMU ISRs, then the EKF task (20 ms,
 * the highest task priority), then the comms task (1 ms), then the default task (the watchdog
 * supervisor, 100 ms, Src/main.c). The supervisor sits below both on purpose: a task that
 * monopolises the CPU starves the refresh and ends in the IWDG1 reset, the same outcome as a
 * stalled counter.
 *
 * The derived-signal task (D-070, 10 ms) is QM information and runs BELOW the supervisor on
 * purpose: it reads and writes only through services/snapshot (no lock, no wait), so a late, slow
 * or endless derived step takes CPU time only from the idle task and the timer service task (no
 * software timer exists; none may ever carry supervised work). It is therefore not supervised:
 * the IWDG1 must not reset the safety-frame path because a QM computation stalled. A stall shows
 * in its probe count (rt_stats) and as ride records that stop changing. What separation by
 * priority does NOT cover (one core, no MPU task isolation): a fault or a stack overflow in this
 * task resets the node like one in any other task; the safety MCU then falls back to its own IMU
 * (D-042, D-118). So a boot that follows an unplanned reset does not create this task at all
 * (reset_loop_qm_allowed()): a recurring fault in it costs one reset, not a loop. Its stack and data
 * sit in AXI SRAM, away from the safety tasks (User/axi_sram.ld).
 *
 * The log task (D-154, only with RTCORE_LOG_CARD) is QM as well and the lowest task: it waits on the
 * microSD card for up to seconds. The same rules hold for it: not supervised, left out after an
 * unplanned reset (then log_init() does not run either and the derived task's records go nowhere),
 * stack and ring in AXI SRAM. It shares data only with the derived and comms tasks, through the
 * lock-free ring and flag of services/log.
 *
 * The vibration task (T88, D-156, only with RTCORE_VIB) is QM too: 10 ms, above the derived task and below
 * the supervisor, so it can neither starve the watchdog refresh nor delay the safety tasks. Not
 * supervised, left out after an unplanned reset (D-155: then vib_task_init() does not run either), stack
 * and data (features/vibration/vib_task.c) in AXI SRAM. It reads two SPI sensors and one capture ring
 * and writes only its own snapshot; no CAN frame, no watchdog counter, no safety-path state.
 *
 * Each step is bracketed by the DWT probe of its task (rt_stats, budgets in
 * services/wcet_budgets.h). The periods use osDelayUntil on the kernel tick; a task that overran
 * its period resynchronises to the current tick instead of running a burst of catch-up passes.
 * Every other static object lives in .bss (DTCM): no allocation at run time (invariant 5).
 */
#include "rt_tasks.h"

#include "app/rt_app.h"
#include "axi_sram.h"
#include "boot_checks.h"
#include "can_port_fdcan.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "features/derived/derived.h"
#include "hal/reset_loop.h"
#include "main.h"
#include "platform.h"
#include "rt_stats.h"
#if defined(RTCORE_LOG_CARD)
#include "sd_block_sdmmc.h"
#include "services/log.h"
#endif
#if defined(RTCORE_VIB)
#include "features/vibration/vib_task.h"
#endif
#include "watchdog.h"

/* PROVISIONAL stack sizes, deliberately generous for the -O0 Debug image: the first H743 run reads the
 * high-water marks (rt_stats_collect) and the sizes are trimmed by a recorded change. */
#define EKF_TASK_STACK_WORDS 768u
#define COMMS_TASK_STACK_WORDS 2048u
#define DERIVED_TASK_STACK_WORDS 1024u
/* The vehicle port refuses every write until the tester slice (can_port_fdcan.c, D-021, D-037). */
#define RT_TASKS_VEHICLE_TX_CAPABLE 0
#define EKF_PERIOD_TICKS PLATFORM_EKF_LEAN_CYCLE_TIME_MS
#define COMMS_PERIOD_TICKS RT_APP_COMMS_PERIOD_MS
/* PROVISIONAL: the fastest derived grid is the 110 ms speed poll (gen/ period_ms), so a step every
 * 10 ms evaluates a tick at most 10 ms late and never skips one. */
#define DERIVED_PERIOD_TICKS 10u
#if defined(RTCORE_LOG_CARD)
#define LOG_TASK_STACK_WORDS 1024u
#define LOG_PERIOD_TICKS 20u
#define LOG_RING_SLOTS 16u /* 64 KiB: a few seconds of a stalled card (src/hal/README.md) */
#endif
#if defined(RTCORE_VIB)
/* PROVISIONAL: the first run reads the high-water mark. 1024 words = the 0x1000 that axi_sram.ld asserts. */
#define VIB_TASK_STACK_WORDS 1024u
#define VIB_PERIOD_TICKS VIB_TASK_PERIOD_MS /* the ADXL345 FIFO holds 20 ms of samples: drain every 10 ms */
#define VIB_SELF_TEST true                   /* sensor self-test at every sensor start (about 100 ms) */
#endif

_Static_assert(WATCHDOG_EXPECTED_TASKS == RT_TASKS_SUPERVISED, "supervised task count mismatch");
extern osThreadId_t defaultTaskHandle; /* the watchdog supervisor, Src/main.c */
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

static osThreadId_t ekf_handle;
static osThreadId_t comms_handle;
static osThreadId_t derived_handle;
static uint32_t ekf_stack[EKF_TASK_STACK_WORDS];
static uint32_t comms_stack[COMMS_TASK_STACK_WORDS];
RTCORE_AXI_STACK static uint32_t derived_stack[DERIVED_TASK_STACK_WORDS];
static StaticTask_t ekf_tcb;
static StaticTask_t comms_tcb;
static StaticTask_t derived_tcb;
#if defined(RTCORE_LOG_CARD)
static osThreadId_t log_handle;
RTCORE_AXI_LOG_STACK static uint32_t log_stack[LOG_TASK_STACK_WORDS];
RTCORE_AXI_DATA static log_slot_t log_ring[LOG_RING_SLOTS];
static StaticTask_t log_tcb;
#endif
#if defined(RTCORE_VIB)
static osThreadId_t vib_handle;
RTCORE_AXI_VIB_STACK static uint32_t vib_stack[VIB_TASK_STACK_WORDS];
static StaticTask_t vib_tcb;
#endif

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

static void derived_task(void *argument)
{
    (void)argument;
    uint32_t next = osKernelGetTickCount();
    for (;;) {
        rt_stats_begin(RT_PROBE_DERIVED);
        derived_step(osKernelGetTickCount()); /* the same 1 ms kernel time base as the sample stamps */
        (void)rt_stats_end(RT_PROBE_DERIVED);
        sleep_until_next(&next, DERIVED_PERIOD_TICKS);
    }
}

#if defined(RTCORE_VIB)
static void vib_task(void *argument)
{
    (void)argument;
    uint32_t next = osKernelGetTickCount();
    for (;;) {
        rt_stats_begin(RT_PROBE_VIB);
        vib_task_step(osKernelGetTickCount());
        (void)rt_stats_end(RT_PROBE_VIB);
        sleep_until_next(&next, VIB_PERIOD_TICKS);
    }
}
#endif

#if defined(RTCORE_LOG_CARD)
static void log_task(void *argument)
{
    (void)argument;
    for (;;) {
        while (log_writer_step(osKernelGetTickCount())) {
            /* one block per step until the ring is empty */
        }
        (void)osDelay(LOG_PERIOD_TICKS);
    }
}
#endif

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

/* The order the interference argument above rests on. The supervisor's priority comes from the .ioc,
 * so a CubeMX regeneration could change it without touching this file. */
static bool priorities_in_order(void)
{
    const osPriority_t supervisor = osThreadGetPriority(defaultTaskHandle);
    const osPriority_t comms = osThreadGetPriority(comms_handle);
    bool ok = (osThreadGetPriority(ekf_handle) > comms) && (comms > supervisor);
    if (derived_handle != NULL) {
        ok = ok && (supervisor > osThreadGetPriority(derived_handle));
    }
#if defined(RTCORE_LOG_CARD)
    if (log_handle != NULL) {
        ok = ok && (osThreadGetPriority(derived_handle) > osThreadGetPriority(log_handle));
    }
#endif
#if defined(RTCORE_VIB)
    /* QM: above the derived task (its FIFO deadline is 20 ms), below the supervisor (an unsupervised
     * task above it could starve the watchdog refresh). */
    if (vib_handle != NULL) {
        ok = ok && (supervisor > osThreadGetPriority(vib_handle)) &&
             (osThreadGetPriority(vib_handle) > osThreadGetPriority(derived_handle));
    }
#endif
    return ok;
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
    /* The vehicle-bus tester stays off (a) for the whole boot while the reset-loop latch
     * holds: a node in a reset loop must not talk to the ECU; and (b) while this image's vehicle port
     * cannot transmit (RT_TASKS_VEHICLE_TX_CAPABLE 0, tester slice not done): an open tester whose
     * requests never leave would read the ECU as silent and let the KL15 software bound (60 s) start
     * a key-off sequence on every boot (safety review MAJOR-1). Closed, the tester reads NOT_RUNNING. */
    ok = ok && rt_app_boot(boot_reset_loop_latched() || (RT_TASKS_VEHICLE_TX_CAPABLE == 0));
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
    /* QM, below the supervisor (osPriorityNormal), deliberately not registered with the watchdog.
     * Left out after an unplanned reset; the ride records then stay "no ride". */
    derived_init();
    if (reset_loop_qm_allowed(boot_reset_loop_count())) {
        ok = ok && create_task(&derived_handle, derived_task, "derivedTask", &derived_tcb, derived_stack,
                               (uint32_t)sizeof(derived_stack), osPriorityBelowNormal);
#if defined(RTCORE_LOG_CARD)
        sd_block_sdmmc_boot();
        ok = ok && log_init(log_ring, LOG_RING_SLOTS, VEHICLE_RTCORE_VERSION);
        ok = ok && create_task(&log_handle, log_task, "logTask", &log_tcb, log_stack, (uint32_t)sizeof(log_stack),
                               osPriorityLow);
#endif
#if defined(RTCORE_VIB)
        /* D-155: only after a planned boot, like the derived task: a recurring fault in this QM code
         * costs one reset, not a loop. */
        vib_task_init(VIB_SELF_TEST);
        ok = ok && create_task(&vib_handle, vib_task, "vibTask", &vib_tcb, vib_stack, (uint32_t)sizeof(vib_stack),
                               osPriorityBelowNormal1);
#endif
    }
    return ok && priorities_in_order();
}
