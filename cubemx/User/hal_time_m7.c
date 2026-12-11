/**
 * @file hal_time_m7.c
 * @brief Cortex-M7 port of hal/hal_time.h (T13c): the FreeRTOS kernel tick as the 1 kHz
 *        millisecond time base of services/timebase.
 *
 * The kernel tick is the one the supervision ages on (a hung scheduler stops it), and
 * configTICK_RATE_HZ is 1000 with a 32-bit TickType_t (static-asserted below), so one tick is
 * one millisecond and the unsigned wrap arithmetic of services/timebase holds. One 32-bit read:
 * no torn value, no state callers write. An ISR caller gets the ISR-safe read.
 */
#include "hal/hal_time.h"

#include <stdbool.h>

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

_Static_assert(configTICK_RATE_HZ == 1000, "hal_time_ms needs a 1 kHz kernel tick");
_Static_assert(sizeof(TickType_t) == sizeof(uint32_t), "hal_time_ms needs a 32-bit TickType_t");

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/timebase (own scan unit) */
uint32_t hal_time_ms(void)
{
    const bool in_isr = (__get_IPSR() != 0u);
    return in_isr ? (uint32_t)xTaskGetTickCountFromISR() : (uint32_t)xTaskGetTickCount();
}
