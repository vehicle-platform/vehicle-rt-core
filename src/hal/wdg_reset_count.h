#ifndef HAL_WDG_RESET_COUNT_H
#define HAL_WDG_RESET_COUNT_H

/*
 * Consecutive-IWDG-reset counter (T13b slice 2, like safety-node T77), pure and HAL-free,
 * header-only static inline like hal/reset_cause.h. The record lives in a .noinit section
 * (cubemx/User/boot_checks.c) so it survives a watchdog reset; it is meaningful only when the
 * RAM is trusted (reset_fault_record_trusted()) and its check word matches.
 *
 * Per boot: a trusted RAM with a valid record and an IWDG reset counts one more; any other
 * reset (pin, software, fault) or an untrusted/invalid record starts again from 0 or 1.
 * After WDG_RESET_STABLE_MS of refreshed run time the glue clears the RECORD (for the next boot);
 * the value of the current boot, and so its latched state, never changes during the boot.
 * Only IWDG resets count: a loop that mixes HardFault/SYSRESETREQ (Error_Handler) resets with
 * IWDG resets restarts the count (T13c follow-up: count every unplanned reset). At
 * WDG_RESET_LATCH_COUNT consecutive IWDG resets the node reads "latched": a reset loop that a
 * further reset will not cure, reported through the health path; the consumers (T13c) keep
 * the vehicle-bus tester off while latched.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* PROVISIONAL (revisit with the first H743 reset-loop measurements). */
#define WDG_RESET_LATCH_COUNT 3u
#define WDG_RESET_STABLE_MS 60000u

#define WDG_RESET_COUNT_MAGIC 0x1D6C0DE5u

typedef struct {
    uint32_t count;
    uint32_t check; /* count XOR WDG_RESET_COUNT_MAGIC */
} wdg_reset_record_t;

static inline void wdg_reset_record_set(wdg_reset_record_t* rec, uint32_t count)
{
    rec->count = count;
    rec->check = count ^ WDG_RESET_COUNT_MAGIC;
}

/* Boot: returns the consecutive IWDG resets including this one (0 after another reset). */
static inline uint32_t wdg_reset_count_on_boot(wdg_reset_record_t* rec, bool ram_trusted, bool iwdg_reset)
{
    uint32_t count = 0u;

    if (iwdg_reset) {
        const bool valid = ram_trusted && ((rec->count ^ WDG_RESET_COUNT_MAGIC) == rec->check) &&
                           (rec->count < UINT32_MAX);
        count = valid ? (rec->count + 1u) : 1u;
    }
    wdg_reset_record_set(rec, count);
    return count;
}

/* After a stable refreshed run. */
static inline void wdg_reset_count_clear(wdg_reset_record_t* rec)
{
    wdg_reset_record_set(rec, 0u);
}

static inline bool wdg_reset_latched(uint32_t count)
{
    return count >= WDG_RESET_LATCH_COUNT;
}

#ifdef __cplusplus
}
#endif

#endif /* HAL_WDG_RESET_COUNT_H */
