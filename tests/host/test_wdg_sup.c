/*
 * L0 tests for the watchdog supervision (T13b slice 2): the refresh decision of
 * services/wdg_sup on top of the alive monitor.
 */
#include "services/alive.h"
#include "services/wdg_sup.h"

#include <stdint.h>
#include <unity.h>

#define WINDOW_A 60u
#define WINDOW_B 200u

static wdg_sup_t sup;
static alive_counter_t a;
static alive_counter_t b;

void setUp(void)
{
    alive_init(&a);
    alive_init(&b);
    wdg_sup_init(&sup, 2u);
}

void tearDown(void) {}

static void test_no_registered_task_never_refreshes(void)
{
    wdg_sup_init(&sup, 0u);
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 0u));
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 1000u));
}

static void test_fewer_tasks_than_expected_never_refreshes(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    alive_bump(&a);
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 10u)); /* b never registered */
    TEST_ASSERT_EQUAL_UINT32(0u, wdg_sup_stalled_mask(&sup));
}

static void test_a_task_that_never_ran_blocks_the_refresh_at_once(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &b, WINDOW_B));
    alive_bump(&a);
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 10u));
    TEST_ASSERT_EQUAL_UINT32(2u, wdg_sup_stalled_mask(&sup)); /* only slot 1 */
}

static void test_all_tasks_checking_in_allow_the_refresh(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &b, WINDOW_B));
    alive_bump(&a);
    alive_bump(&b);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, 10u));
    TEST_ASSERT_EQUAL_UINT32(0u, wdg_sup_stalled_mask(&sup));
}

static void test_each_task_uses_its_own_window(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &b, WINDOW_B));
    alive_bump(&a);
    alive_bump(&b);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, 0u));
    /* a keeps running, b stops: b is still inside its longer window at 150 ms ... */
    for (uint32_t t = 50u; t <= 150u; t += 50u) {
        alive_bump(&a);
        TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, t));
    }
    /* ... and stalled once more than WINDOW_B passed since its last change */
    alive_bump(&a);
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, WINDOW_B + 1u));
    TEST_ASSERT_EQUAL_UINT32(2u, wdg_sup_stalled_mask(&sup));
}

static void test_a_stalled_task_recovers_when_its_counter_moves_again(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &b, WINDOW_B));
    alive_bump(&a);
    alive_bump(&b);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, 0u));
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, WINDOW_A + 1u)); /* a silent */
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_sup_stalled_mask(&sup));
    alive_bump(&a);
    alive_bump(&b);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, WINDOW_A + 2u));
}

static void test_every_slot_is_evaluated_so_the_mask_is_complete(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &b, WINDOW_B));
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 5u)); /* neither ever ran */
    TEST_ASSERT_EQUAL_UINT32(3u, wdg_sup_stalled_mask(&sup));
}

static void test_registration_is_refused_for_bad_input_and_after_the_first_check(void)
{
    TEST_ASSERT_FALSE(wdg_sup_register(NULL, &a, WINDOW_A));
    TEST_ASSERT_FALSE(wdg_sup_register(&sup, NULL, WINDOW_A));
    TEST_ASSERT_FALSE(wdg_sup_register(&sup, &a, 0u));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    (void)wdg_sup_all_alive(&sup, 0u);
    TEST_ASSERT_FALSE(wdg_sup_register(&sup, &b, WINDOW_B)); /* closed */
    TEST_ASSERT_EQUAL_UINT32(1u, sup.count);
}

static void test_the_table_is_bounded(void)
{
    static alive_counter_t many[WDG_SUP_MAX_TASKS + 1u];

    wdg_sup_init(&sup, 99u);
    TEST_ASSERT_EQUAL_UINT32(WDG_SUP_MAX_TASKS, sup.expected); /* clamped */
    for (uint32_t i = 0u; i < WDG_SUP_MAX_TASKS; i++) {
        alive_init(&many[i]);
        TEST_ASSERT_TRUE(wdg_sup_register(&sup, &many[i], WINDOW_A));
    }
    TEST_ASSERT_FALSE(wdg_sup_register(&sup, &many[WDG_SUP_MAX_TASKS], WINDOW_A));
    for (uint32_t i = 0u; i < WDG_SUP_MAX_TASKS; i++) {
        alive_bump(&many[i]);
    }
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, 1u));
}

static void test_null_reads_as_not_alive(void)
{
    TEST_ASSERT_FALSE(wdg_sup_all_alive(NULL, 0u));
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFFFFu, wdg_sup_stalled_mask(NULL));
    wdg_sup_init(NULL, 1u); /* must not crash */
}

static void test_a_zeroed_supervisor_never_refreshes(void)
{
    wdg_sup_t z = {0};
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&z, 0u));
}

static void test_expected_zero_never_refreshes_even_with_a_live_task(void)
{
    wdg_sup_init(&sup, 0u);
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    alive_bump(&a);
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 10u));
    alive_bump(&a);
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 20u));
}

static void test_a_frozen_time_base_never_refreshes_after_the_first_pass(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &b, WINDOW_B));
    alive_bump(&a);
    alive_bump(&b);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, 100u));
    alive_bump(&a);
    alive_bump(&b);
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, 100u)); /* time did not advance */
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, 101u));  /* advancing again recovers */
    /* the very first pass at time 0 is valid */
    wdg_sup_init(&sup, 1u);
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    alive_bump(&a);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, 0u));
}

static void test_close_ends_registration_and_the_count_is_readable(void)
{
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, &a, WINDOW_A));
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_sup_registered(&sup));
    wdg_sup_close(&sup);
    TEST_ASSERT_FALSE(wdg_sup_register(&sup, &b, WINDOW_B));
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_sup_registered(&sup));
    TEST_ASSERT_EQUAL_UINT32(0u, wdg_sup_registered(NULL));
    wdg_sup_close(NULL); /* must not crash */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_registered_task_never_refreshes);
    RUN_TEST(test_fewer_tasks_than_expected_never_refreshes);
    RUN_TEST(test_a_task_that_never_ran_blocks_the_refresh_at_once);
    RUN_TEST(test_all_tasks_checking_in_allow_the_refresh);
    RUN_TEST(test_each_task_uses_its_own_window);
    RUN_TEST(test_a_stalled_task_recovers_when_its_counter_moves_again);
    RUN_TEST(test_every_slot_is_evaluated_so_the_mask_is_complete);
    RUN_TEST(test_registration_is_refused_for_bad_input_and_after_the_first_check);
    RUN_TEST(test_the_table_is_bounded);
    RUN_TEST(test_null_reads_as_not_alive);
    RUN_TEST(test_a_zeroed_supervisor_never_refreshes);
    RUN_TEST(test_expected_zero_never_refreshes_even_with_a_live_task);
    RUN_TEST(test_a_frozen_time_base_never_refreshes_after_the_first_pass);
    RUN_TEST(test_close_ends_registration_and_the_count_is_readable);
    return UNITY_END();
}
