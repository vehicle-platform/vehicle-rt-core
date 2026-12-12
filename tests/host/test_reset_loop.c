/* L0 tests for hal/reset_loop (consecutive unplanned resets, T13b/T13c slice 2). */
#include "hal/reset_cause.h"
#include "hal/reset_loop.h"

#include <stdint.h>
#include <unity.h>

static reset_loop_record_t rec;

void setUp(void)
{
    reset_loop_record_set(&rec, 0u);
}

void tearDown(void) {}

static void test_consecutive_unplanned_resets_count_up_and_latch(void)
{
    TEST_ASSERT_EQUAL_UINT32(1u, reset_loop_count_on_boot(&rec, true, true));
    TEST_ASSERT_EQUAL_UINT32(2u, reset_loop_count_on_boot(&rec, true, true));
    TEST_ASSERT_FALSE(reset_loop_latched(2u));
    const uint32_t n = reset_loop_count_on_boot(&rec, true, true);
    TEST_ASSERT_EQUAL_UINT32(RESET_LOOP_LATCH_COUNT, n);
    TEST_ASSERT_TRUE(reset_loop_latched(n));
}

static void test_an_external_reset_starts_again(void)
{
    (void)reset_loop_count_on_boot(&rec, true, true);
    (void)reset_loop_count_on_boot(&rec, true, true);
    TEST_ASSERT_EQUAL_UINT32(0u, reset_loop_count_on_boot(&rec, true, false));
    TEST_ASSERT_EQUAL_UINT32(1u, reset_loop_count_on_boot(&rec, true, true));
}

static void test_untrusted_ram_or_a_bad_check_word_restarts_at_one(void)
{
    (void)reset_loop_count_on_boot(&rec, true, true);
    TEST_ASSERT_EQUAL_UINT32(1u, reset_loop_count_on_boot(&rec, false, true)); /* power-on RAM */
    rec.count = 5u;
    rec.check = 0u; /* random RAM */
    TEST_ASSERT_EQUAL_UINT32(1u, reset_loop_count_on_boot(&rec, true, true));
}

static void test_a_stable_run_clears_the_record(void)
{
    (void)reset_loop_count_on_boot(&rec, true, true);
    (void)reset_loop_count_on_boot(&rec, true, true);
    reset_loop_clear(&rec);
    TEST_ASSERT_EQUAL_UINT32(1u, reset_loop_count_on_boot(&rec, true, true));
}

static void test_an_out_of_range_count_restarts_at_one(void)
{
    reset_loop_record_set(&rec, UINT32_MAX);
    TEST_ASSERT_EQUAL_UINT32(1u, reset_loop_count_on_boot(&rec, true, true));
}

static void test_a_latched_boot_stays_latched_through_the_stable_run_clear(void)
{
    (void)reset_loop_count_on_boot(&rec, true, true);
    (void)reset_loop_count_on_boot(&rec, true, true);
    const uint32_t this_boot = reset_loop_count_on_boot(&rec, true, true);
    TEST_ASSERT_TRUE(reset_loop_latched(this_boot));
    reset_loop_clear(&rec); /* 60 s stable run: zeroes the record only */
    TEST_ASSERT_TRUE(reset_loop_latched(this_boot)); /* this boot's value is fixed */
    /* next boot after a clean power-up: not latched */
    TEST_ASSERT_FALSE(reset_loop_latched(reset_loop_count_on_boot(&rec, false, false)));
    /* next boot after another unplanned reset: the count starts again at 1 */
    reset_loop_clear(&rec);
    TEST_ASSERT_EQUAL_UINT32(1u, reset_loop_count_on_boot(&rec, true, true));
}

/* One boot as boot_reset_cause_capture() does it: raw RSR in, count out. */
static uint32_t boot_with(uint32_t rsr)
{
    return reset_loop_count_on_boot(&rec, reset_fault_record_trusted(rsr),
                                    reset_cause_is_unplanned(reset_cause_decode(rsr)));
}

#define RSR_SYSTEM (RESET_CAUSE_RSR_PINRSTF | RESET_CAUSE_RSR_CPURSTF) /* set by every system reset */

static void test_REQ_RESET_LOOP_LATCH_a_mixed_loop_latches(void)
{
    /* Before T13c slice 2 the software reset in the middle restarted the count. */
    TEST_ASSERT_EQUAL_UINT32(1u, boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_IWDG1RSTF));
    TEST_ASSERT_EQUAL_UINT32(2u, boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_SFTRSTF));
    const uint32_t n = boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_IWDG1RSTF);
    TEST_ASSERT_EQUAL_UINT32(3u, n);
    TEST_ASSERT_TRUE(reset_loop_latched(n));
}

static void test_power_on_brown_out_and_pin_leave_the_latch(void)
{
    static const uint32_t external[] = {
        RSR_SYSTEM | RESET_CAUSE_RSR_PORRSTF | RESET_CAUSE_RSR_BORRSTF | RESET_CAUSE_RSR_D1RSTF | RESET_CAUSE_RSR_D2RSTF,
        RSR_SYSTEM | RESET_CAUSE_RSR_BORRSTF,
        RSR_SYSTEM,
    };
    for (uint32_t i = 0u; i < (sizeof external / sizeof external[0]); i++) {
        reset_loop_record_set(&rec, RESET_LOOP_LATCH_COUNT);
        TEST_ASSERT_EQUAL_UINT32(0u, boot_with(external[i]));
    }
}

static void test_every_unplanned_source_counts_and_a_latched_loop_stays_latched(void)
{
    static const uint32_t unplanned[] = {
        RSR_SYSTEM | RESET_CAUSE_RSR_WWDG1RSTF,
        RSR_SYSTEM | RESET_CAUSE_RSR_LPWRRSTF,
        RESET_CAUSE_RSR_CPURSTF, /* bare CPU reset */
        0u,                      /* undecodable */
    };
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < (sizeof unplanned / sizeof unplanned[0]); i++) {
        n = boot_with(unplanned[i]);
        TEST_ASSERT_EQUAL_UINT32(i + 1u, n);
    }
    TEST_ASSERT_TRUE(reset_loop_latched(n)); /* the 4th: above the latch count, still latched */
}

static void test_an_external_reset_inside_a_loop_restarts_it(void)
{
    /* The documented limit: one supply dip or NRST glitch in the middle. */
    static const uint32_t dip[] = {RSR_SYSTEM | RESET_CAUSE_RSR_BORRSTF, RSR_SYSTEM};
    for (uint32_t i = 0u; i < (sizeof dip / sizeof dip[0]); i++) {
        TEST_ASSERT_EQUAL_UINT32(1u, boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_IWDG1RSTF));
        TEST_ASSERT_EQUAL_UINT32(0u, boot_with(dip[i]));
        TEST_ASSERT_EQUAL_UINT32(1u, boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_IWDG1RSTF));
        reset_loop_clear(&rec);
    }
}

static void test_flags_accumulated_over_a_power_on_never_extend_random_ram(void)
{
    reset_loop_record_set(&rec, 7u); /* a valid-looking record in untrusted RAM */
    TEST_ASSERT_EQUAL_UINT32(1u, boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_PORRSTF | RESET_CAUSE_RSR_SFTRSTF));
}

static void test_only_the_external_causes_are_planned(void)
{
    /* Deny by default: every cause outside the list counts, the undecodable one included. */
    for (int c = (int)RESET_CAUSE_UNKNOWN; c <= (int)RESET_CAUSE_CPU_RESET; c++) {
        const bool external = (c == (int)RESET_CAUSE_POWER_ON) || (c == (int)RESET_CAUSE_BROWN_OUT) ||
                              (c == (int)RESET_CAUSE_PIN) || (c == (int)RESET_CAUSE_DOMAIN_STANDBY);
        TEST_ASSERT_EQUAL_INT(!external, reset_cause_is_unplanned((reset_cause_t)c));
    }
}

static void test_REQ_QM_SHED_only_a_boot_after_an_external_reset_runs_qm_tasks(void)
{
    TEST_ASSERT_TRUE(reset_loop_qm_allowed(boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_PORRSTF)));
    TEST_ASSERT_FALSE(reset_loop_qm_allowed(boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_SFTRSTF)));
    reset_loop_clear(&rec); /* a stable run clears the record for the next boot only */
    TEST_ASSERT_FALSE(reset_loop_qm_allowed(boot_with(RSR_SYSTEM | RESET_CAUSE_RSR_IWDG1RSTF)));
    TEST_ASSERT_TRUE(reset_loop_qm_allowed(boot_with(RSR_SYSTEM))); /* NRST */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_consecutive_unplanned_resets_count_up_and_latch);
    RUN_TEST(test_an_external_reset_starts_again);
    RUN_TEST(test_untrusted_ram_or_a_bad_check_word_restarts_at_one);
    RUN_TEST(test_a_stable_run_clears_the_record);
    RUN_TEST(test_an_out_of_range_count_restarts_at_one);
    RUN_TEST(test_a_latched_boot_stays_latched_through_the_stable_run_clear);
    RUN_TEST(test_REQ_RESET_LOOP_LATCH_a_mixed_loop_latches);
    RUN_TEST(test_power_on_brown_out_and_pin_leave_the_latch);
    RUN_TEST(test_every_unplanned_source_counts_and_a_latched_loop_stays_latched);
    RUN_TEST(test_an_external_reset_inside_a_loop_restarts_it);
    RUN_TEST(test_flags_accumulated_over_a_power_on_never_extend_random_ram);
    RUN_TEST(test_only_the_external_causes_are_planned);
    RUN_TEST(test_REQ_QM_SHED_only_a_boot_after_an_external_reset_runs_qm_tasks);
    return UNITY_END();
}
