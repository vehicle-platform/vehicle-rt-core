/*
 * Run-time measurements of the image (T13b slice 2, T89): the DWT cycle counter, one WCET
 * probe per task step, the FreeRTOS run-time stats clock and the stack high-water marks.
 * Diagnostics only: no decision reads any of it. There is no UDS DID for these values yet
 * (vehicle-defs uds/dids.yaml has none; a /signal-change follow-up adds one), so the debug
 * struct rt_stats_snapshot_t is read with the debugger or the future DID provider.
 */
#ifndef RT_STATS_H
#define RT_STATS_H

#include "services/wcet_core.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RT_STATS_MAX_TASKS 8u
#define RT_STATS_NAME_LEN 16u

typedef enum {
    RT_PROBE_EKF = 0, /* budget WCET_BUDGET_EKF_US (services/wcet_budgets.h) */
    RT_PROBE_COMMS,   /* budget WCET_BUDGET_COMMS_US */
    RT_PROBE_DERIVED, /* first dispatch to end, preemption included; limit WCET_BUDGET_DERIVED_US */
    RT_PROBE_VIB,     /* vibration task step (RTCORE_VIB only, else 0 steps); limit WCET_BUDGET_VIB_US */
    RT_PROBE_COUNT
} rt_probe_id_t;

typedef struct {
    char name[RT_STATS_NAME_LEN];
    uint32_t stack_free_words; /* high-water mark: the least free stack ever, in 32-bit words */
    uint32_t run_time;         /* run-time clock ticks (rt_stats_runtime_counter units) */
} rt_stats_task_t;

typedef struct {
    uint32_t core_clock_hz;
    uint32_t reset_loop_count; /* boot_reset_loop_count(); above 0 the derived task was not created */
    uint32_t total_run_time;   /* same units as run_time */
    uint32_t task_count;
    bool task_overflow;        /* more tasks than RT_STATS_MAX_TASKS: task[] is empty */
    rt_stats_task_t task[RT_STATS_MAX_TASKS];
    wcet_probe_t probe[RT_PROBE_COUNT];
} rt_stats_snapshot_t;

/* Enables the DWT cycle counter (TRCENA, CYCCNT) and clears the probes. Boot, also called by
 * the kernel through portCONFIGURE_TIMER_FOR_RUN_TIME_STATS(); safe to call twice. */
void rt_stats_init(void);

/* Free-running cycle counter (DWT CYCCNT). */
uint32_t rt_stats_cycles(void);

/* FreeRTOS run-time stats clock: the cycle counter >> RT_STATS_RUNTIME_SHIFT (wraps after about 46 min at 400 MHz). */
#define RT_STATS_RUNTIME_SHIFT 8u
uint32_t rt_stats_runtime_counter(void);

/* Step bracket of a task: rt_stats_begin(id) at the start, rt_stats_end(id) at the end.
 * end returns true when the step exceeded its budget. */
void rt_stats_begin(rt_probe_id_t id);
bool rt_stats_end(rt_probe_id_t id);

/* Refreshes and returns the one static debug snapshot (task context, not reentrant). No heap. A caller
 * above the derived task can copy RT_PROBE_DERIVED half updated: settle that before a DID reads it. */
const rt_stats_snapshot_t *rt_stats_collect(void);

#ifdef __cplusplus
}
#endif

#endif /* RT_STATS_H */
