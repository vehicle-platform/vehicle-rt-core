/**
 * @file rt_stats.c
 * @brief DWT cycle counter, WCET probes, run-time stats clock and stack high-water marks.
 *
 * DWT CYCCNT is 32 bit: at 480 MHz it wraps every 8.9 s, which the probes tolerate (unsigned
 * difference of one step). The FreeRTOS run-time clock is CYCCNT >> 8 (1.875 MHz), which wraps
 * after about 38 minutes; run-time percentages are therefore meaningful for bench sessions
 * shorter than that, the per-step WCET maxima and the stack marks are not affected.
 * uxTaskGetSystemState() fills a caller array (static here): no heap (invariant 5).
 */
#include "rt_stats.h"

#include "FreeRTOS.h"
#include "main.h"
#include "services/wcet_budgets.h"
#include "task.h"

static wcet_probe_t probe[RT_PROBE_COUNT];
static TaskStatus_t task_status[RT_STATS_MAX_TASKS];

static uint32_t budget_cycles(rt_probe_id_t id)
{
    uint32_t cycles = 0u;

    if (id == RT_PROBE_EKF) {
        cycles = wcet_us_to_cycles(WCET_BUDGET_EKF_US, SystemCoreClock);
    }
    return cycles;
}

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
    }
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
        over = wcet_end(&probe[id], rt_stats_cycles(), budget_cycles(id));
    }
    return over;
}

void rt_stats_collect(rt_stats_snapshot_t *out)
{
    uint32_t total = 0u;
    const UBaseType_t n = uxTaskGetSystemState(&task_status[0], (UBaseType_t)RT_STATS_MAX_TASKS, &total);

    out->core_clock_hz = SystemCoreClock;
    out->total_run_time = total;
    out->task_count = (uint32_t)n;
    for (uint32_t i = 0u; i < (uint32_t)n; i++) {
        uint32_t c = 0u;
        const char *name = task_status[i].pcTaskName;

        while ((c < (RT_STATS_NAME_LEN - 1u)) && (name[c] != '\0')) {
            out->task[i].name[c] = name[c];
            c++;
        }
        out->task[i].name[c] = '\0';
        out->task[i].stack_free_words = (uint32_t)task_status[i].usStackHighWaterMark;
        out->task[i].run_time = (uint32_t)task_status[i].ulRunTimeCounter;
    }
    for (uint32_t i = 0u; i < (uint32_t)RT_PROBE_COUNT; i++) {
        out->probe[i] = probe[i];
    }
}
