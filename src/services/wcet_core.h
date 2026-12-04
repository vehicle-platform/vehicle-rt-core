#ifndef SERVICES_WCET_CORE_H
#define SERVICES_WCET_CORE_H

/*
 * Pure bookkeeping of one execution-time probe (T13b slice 2, T89): the caller reads a free-
 * running 32-bit cycle counter (the DWT CYCCNT on the H7, cubemx/User/rt_stats.c) at the
 * start and at the end of a task step and passes both readings. No HAL, RTOS or clock
 * access here. Elapsed time is an unsigned subtraction, so one counter wrap between begin
 * and end is harmless; a step longer than a full counter period (10.7 s at the board's 400 MHz) is not
 * measurable and is far beyond every budget.
 *
 * Measured, not proven: `max` is the highest observation so far, not a static WCET bound.
 * A probe is written by the one task that owns the step; readers may see a torn pair of
 * fields (diagnostics only, nothing reads a probe for a decision).
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t start;      /* counter at wcet_begin() */
    uint32_t last;       /* cycles of the last completed step */
    uint32_t max;        /* highest cycles seen */
    uint32_t count;      /* completed steps (saturating) */
    uint32_t overruns;   /* steps above the budget (saturating) */
} wcet_probe_t;

void wcet_probe_init(wcet_probe_t* p);

/* Step start, with the counter reading taken by the caller. */
void wcet_begin(wcet_probe_t* p, uint32_t now_cycles);

/* Step end. budget_cycles 0 means "no budget": nothing is counted as an overrun.
 * Returns true when this step exceeded a non-zero budget. */
bool wcet_end(wcet_probe_t* p, uint32_t now_cycles, uint32_t budget_cycles);

/* Microseconds -> cycles for a core clock in Hz, saturating at UINT32_MAX (64-bit
 * intermediate, no division by zero: clock 0 gives 0). */
uint32_t wcet_us_to_cycles(uint32_t us, uint32_t clock_hz);

/* Cycles -> microseconds, rounded down; clock 0 gives 0. */
uint32_t wcet_cycles_to_us(uint32_t cycles, uint32_t clock_hz);

#ifdef __cplusplus
}
#endif

#endif /* SERVICES_WCET_CORE_H */
