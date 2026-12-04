/* L0 tests for hal/wdg_reset_count (consecutive IWDG resets, T13b slice 2). */
#include "hal/wdg_reset_count.h"

#include <stdint.h>
#include <unity.h>

static wdg_reset_record_t rec;

void setUp(void)
{
    wdg_reset_record_set(&rec, 0u);
}

void tearDown(void) {}

static void test_consecutive_iwdg_resets_count_up_and_latch(void)
{
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_reset_count_on_boot(&rec, true, true));
    TEST_ASSERT_EQUAL_UINT32(2u, wdg_reset_count_on_boot(&rec, true, true));
    TEST_ASSERT_FALSE(wdg_reset_latched(2u));
    const uint32_t n = wdg_reset_count_on_boot(&rec, true, true);
    TEST_ASSERT_EQUAL_UINT32(WDG_RESET_LATCH_COUNT, n);
    TEST_ASSERT_TRUE(wdg_reset_latched(n));
}

static void test_another_reset_cause_starts_again(void)
{
    (void)wdg_reset_count_on_boot(&rec, true, true);
    (void)wdg_reset_count_on_boot(&rec, true, true);
    TEST_ASSERT_EQUAL_UINT32(0u, wdg_reset_count_on_boot(&rec, true, false));
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_reset_count_on_boot(&rec, true, true));
}

static void test_untrusted_ram_or_a_bad_check_word_restarts_at_one(void)
{
    (void)wdg_reset_count_on_boot(&rec, true, true);
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_reset_count_on_boot(&rec, false, true)); /* power-on RAM */
    rec.count = 5u;
    rec.check = 0u; /* random RAM */
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_reset_count_on_boot(&rec, true, true));
}

static void test_a_stable_run_clears_the_record(void)
{
    (void)wdg_reset_count_on_boot(&rec, true, true);
    (void)wdg_reset_count_on_boot(&rec, true, true);
    wdg_reset_count_clear(&rec);
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_reset_count_on_boot(&rec, true, true));
}

static void test_an_out_of_range_count_restarts_at_one(void)
{
    wdg_reset_record_set(&rec, UINT32_MAX);
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_reset_count_on_boot(&rec, true, true));
}

static void test_a_latched_boot_stays_latched_through_the_stable_run_clear(void)
{
    (void)wdg_reset_count_on_boot(&rec, true, true);
    (void)wdg_reset_count_on_boot(&rec, true, true);
    const uint32_t this_boot = wdg_reset_count_on_boot(&rec, true, true);
    TEST_ASSERT_TRUE(wdg_reset_latched(this_boot));
    wdg_reset_count_clear(&rec); /* 60 s stable run: zeroes the record only */
    TEST_ASSERT_TRUE(wdg_reset_latched(this_boot)); /* this boot's value is fixed */
    /* next boot after a clean power-up: not latched */
    TEST_ASSERT_FALSE(wdg_reset_latched(wdg_reset_count_on_boot(&rec, false, false)));
    /* next boot after another IWDG reset: the count starts again at 1 */
    wdg_reset_count_clear(&rec);
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_reset_count_on_boot(&rec, true, true));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_consecutive_iwdg_resets_count_up_and_latch);
    RUN_TEST(test_another_reset_cause_starts_again);
    RUN_TEST(test_untrusted_ram_or_a_bad_check_word_restarts_at_one);
    RUN_TEST(test_a_stable_run_clears_the_record);
    RUN_TEST(test_an_out_of_range_count_restarts_at_one);
    RUN_TEST(test_a_latched_boot_stays_latched_through_the_stable_run_clear);
    return UNITY_END();
}
