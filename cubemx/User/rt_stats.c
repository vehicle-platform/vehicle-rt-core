/**
 * @file rt_stats.c
 * @brief DWT cycle counter, WCET probes, run-time stats clock and stack high-water marks.
 *
 * DWT CYCCNT is 32 bit: at the board's 400 MHz it wraps every 10.7 s, which the probes tolerate
 * (unsigned difference of one step). The FreeRTOS run-time clock is CYCCNT >> 8 (1.5625 MHz),
 * which wraps after about 46 minutes; run-time percentages are therefore meaningful for bench sessions
 * shorter than that, the per-step WCET maxima and the stack marks are not affected.
 * uxTaskGetSystemState() fills a caller array (static here): no heap (invariant 5).
 */
#include "rt_stats.h"

#include "boot_checks.h"
#include "FreeRTOS.h"
#include "main.h"
#include "services/wcet_budgets.h"
#include "task.h"

static wcet_probe_t probe[RT_PROBE_COUNT];
static uint32_t budget[RT_PROBE_COUNT]; /* cycles, computed once in rt_stats_init: no division in the probe end */
static TaskStatus_t task_status[RT_STATS_MAX_TASKS];
static rt_stats_snapshot_t snapshot; /* static: the default task's stack is only 512 B */

void rt_stats_init(void)
{
    /* TRCENA gates the DWT block; on the M7 the lock access register must be unlocked
     * before CYCCNT can be configured (RM0433 / ARM DDI0489). */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    for (uint32_t i = 0u; i < (uint32_t)RT_PROBE_COUNT; i++) {
        wcet_probe_init(&probe[i]);
        budget[i] = 0u; /* 0 = no budget */
    }
    budget[RT_PROBE_EKF] = wcet_us_to_cycles(WCET_BUDGET_EKF_US, SystemCoreClock);
    budget[RT_PROBE_COMMS] = wcet_us_to_cycles(WCET_BUDGET_COMMS_US, SystemCoreClock);
    budget[RT_PROBE_DERIVED] = wcet_us_to_cycles(WCET_BUDGET_DERIVED_US, SystemCoreClock);
    budget[RT_PROBE_VIB] = wcet_us_to_cycles(WCET_BUDGET_VIB_US, SystemCoreClock);
}

uint32_t rt_stats_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t rt_stats_runtime_counter(void)
{
    return DWT->CYCCNT >> RT_STATS_RUNTIME_SHIFT;
}

void rt_stats_begin(rt_probe_id_t id)
{
    if ((uint32_t)id < (uint32_t)RT_PROBE_COUNT) {
        wcet_begin(&probe[id], rt_stats_cycles());
    }
}

bool rt_stats_end(rt_probe_id_t id)
{
    bool over = false;

    if ((uint32_t)id < (uint32_t)RT_PROBE_COUNT) {
        over = wcet_end(&probe[id], rt_stats_cycles(), budget[id]);
    }
    return over;
}

const rt_stats_snapshot_t *rt_stats_collect(void)
{
    uint32_t total = 0u;
    const UBaseType_t n = uxTaskGetSystemState(&task_status[0], (UBaseType_t)RT_STATS_MAX_TASKS, &total);

    /* uxTaskGetSystemState() returns 0 and fills nothing when the array is too small. */
    snapshot.task_overflow = (n == 0u) && (uxTaskGetNumberOfTasks() > (UBaseType_t)RT_STATS_MAX_TASKS);
    snapshot.core_clock_hz = SystemCoreClock;
    snapshot.reset_loop_count = boot_reset_loop_count();
    snapshot.total_run_time = total;
    snapshot.task_count = (uint32_t)n;
    for (uint32_t i = 0u; i < (uint32_t)n; i++) {
        uint32_t c = 0u;
        const char *name = task_status[i].pcTaskName;

        while ((c < (RT_STATS_NAME_LEN - 1u)) && (name[c] != '\0')) {
            snapshot.task[i].name[c] = name[c];
            c++;
        }
        snapshot.task[i].name[c] = '\0';
        snapshot.task[i].stack_free_words = (uint32_t)task_status[i].usStackHighWaterMark;
        snapshot.task[i].run_time = (uint32_t)task_status[i].ulRunTimeCounter;
    }
    for (uint32_t i = 0u; i < (uint32_t)RT_PROBE_COUNT; i++) {
        snapshot.probe[i] = probe[i];
    }
    return &snapshot;
}
