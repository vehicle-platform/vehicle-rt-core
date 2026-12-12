#ifndef HAL_RESET_LOOP_H
#define HAL_RESET_LOOP_H

/*
 * Consecutive-unplanned-reset counter (T13b slice 2, every unplanned cause since T13c slice 2),
 * pure and HAL-free, header-only static inline like hal/reset_cause.h. The record lives in a
 * .noinit section (cubemx/User/boot_checks.c) so it survives a reset; it is meaningful only when
 * the RAM is trusted (reset_fault_record_trusted()) and its check word matches.
 *
 * Per boot: an unplanned reset (reset_cause_is_unplanned(): watchdog, fault handler,
 * Error_Handler, any cause that is not known to be external) counts one more on a trusted, valid
 * record and starts again from 1 on an untrusted or invalid one. An external reset (power-on,
 * brown-out, NRST pin, domain standby exit) starts again from 0. So a loop that mixes watchdog,
 * HardFault and Error_Handler resets latches like a loop of one cause.
 * After RESET_LOOP_STABLE_MS of refreshed run time the glue clears the RECORD (for the next boot);
 * the value of the current boot, and so its latched state, never changes during the boot.
 * At RESET_LOOP_LATCH_COUNT consecutive unplanned resets the node reads "latched": a reset loop
 * that a further reset will not cure; the vehicle-bus tester stays off while latched.
 * Limits (PROVISIONAL): a brown-out or NRST reset INSIDE a loop also starts again from 0, so a loop
 * mixed with supply dips or NRST glitches may not latch (cubemx/README.md, "Watchdog follow-ups").
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* PROVISIONAL (revisit with the first H743 reset-loop measurements). */
#define RESET_LOOP_LATCH_COUNT 3u
#define RESET_LOOP_STABLE_MS 60000u

#define RESET_LOOP_MAGIC 0x1D6C0DE5u

typedef struct {
    uint32_t count;
    uint32_t check; /* count XOR RESET_LOOP_MAGIC */
} reset_loop_record_t;

static inline void reset_loop_record_set(reset_loop_record_t* rec, uint32_t count)
{
    rec->count = count;
    rec->check = count ^ RESET_LOOP_MAGIC;
}

/* Boot: returns the consecutive unplanned resets including this one (0 after an external reset). */
static inline uint32_t reset_loop_count_on_boot(reset_loop_record_t* rec, bool ram_trusted, bool unplanned)
{
    uint32_t count = 0u;

    if (unplanned) {
        const bool valid = ram_trusted && ((rec->count ^ RESET_LOOP_MAGIC) == rec->check) &&
                           (rec->count < UINT32_MAX);
        count = valid ? (rec->count + 1u) : 1u;
    }
    reset_loop_record_set(rec, count);
    return count;
}

/* After a stable refreshed run. */
static inline void reset_loop_clear(reset_loop_record_t* rec)
{
    reset_loop_record_set(rec, 0u);
}

static inline bool reset_loop_latched(uint32_t count)
{
    return count >= RESET_LOOP_LATCH_COUNT;
}

/*
 * False for a boot that follows an unplanned reset: the image then leaves out its QM tasks for the
 * whole boot. The resetting task is not known (Error_Handler and the IWDG leave no record of it), so
 * a recurring fault in QM code costs one reset of the safety-frame path, not a loop. Cost: one
 * unplanned reset of any cause ends the QM functions until the next external reset (PROVISIONAL).
 */
static inline bool reset_loop_qm_allowed(uint32_t count)
{
    return count == 0u;
}

#ifdef __cplusplus
}
#endif

#endif /* HAL_RESET_LOOP_H */
