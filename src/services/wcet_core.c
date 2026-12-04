#include "services/wcet_core.h"

#include <stddef.h>

#define WCET_US_PER_S 1000000u

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
void wcet_probe_init(wcet_probe_t* p)
{
    if (p != NULL) {
        p->start = 0u;
        p->last = 0u;
        p->max = 0u;
        p->count = 0u;
        p->overruns = 0u;
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
void wcet_begin(wcet_probe_t* p, uint32_t now_cycles)
{
    if (p != NULL) {
        p->start = now_cycles;
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
bool wcet_end(wcet_probe_t* p, uint32_t now_cycles, uint32_t budget_cycles)
{
    bool over = false;

    if (p != NULL) {
        const uint32_t elapsed = now_cycles - p->start; /* unsigned: wrap-safe */
        p->last = elapsed;
        if (elapsed > p->max) {
            p->max = elapsed;
        }
        if (p->count < UINT32_MAX) {
            p->count++;
        }
        over = (budget_cycles > 0u) && (elapsed > budget_cycles);
        if (over && (p->overruns < UINT32_MAX)) {
            p->overruns++;
        }
    }
    return over;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
uint32_t wcet_us_to_cycles(uint32_t us, uint32_t clock_hz)
{
    const uint64_t cycles = ((uint64_t)us * (uint64_t)clock_hz) / WCET_US_PER_S;

    return (cycles > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)cycles;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the firmware glue (cubemx/User) and the host tests
uint32_t wcet_cycles_to_us(uint32_t cycles, uint32_t clock_hz)
{
    return (clock_hz == 0u) ? 0u
                            : (uint32_t)(((uint64_t)cycles * (uint64_t)WCET_US_PER_S) / (uint64_t)clock_hz);
}
