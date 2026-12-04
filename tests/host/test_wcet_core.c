/* L0 tests for the execution-time probe (T13b slice 2, T89). */
#include "services/wcet_budgets.h"
#include "services/wcet_core.h"

#include <stdint.h>
#include <unity.h>

static wcet_probe_t p;

void setUp(void)
{
    wcet_probe_init(&p);
}

void tearDown(void) {}

static void test_a_step_records_last_max_and_count(void)
{
    wcet_begin(&p, 1000u);
    TEST_ASSERT_FALSE(wcet_end(&p, 1500u, 0u));
    TEST_ASSERT_EQUAL_UINT32(500u, p.last);
    TEST_ASSERT_EQUAL_UINT32(500u, p.max);
    wcet_begin(&p, 2000u);
    (void)wcet_end(&p, 2100u, 0u);
    TEST_ASSERT_EQUAL_UINT32(100u, p.last);
    TEST_ASSERT_EQUAL_UINT32(500u, p.max); /* max keeps the highest */
    TEST_ASSERT_EQUAL_UINT32(2u, p.count);
    TEST_ASSERT_EQUAL_UINT32(0u, p.overruns);
}

static void test_one_counter_wrap_inside_a_step_is_harmless(void)
{
    wcet_begin(&p, 0xFFFFFF00u);
    (void)wcet_end(&p, 0x00000100u, 0u);
    TEST_ASSERT_EQUAL_UINT32(0x200u, p.last);
}

static void test_the_budget_counts_overruns_only_above_it(void)
{
    wcet_begin(&p, 0u);
    TEST_ASSERT_FALSE(wcet_end(&p, 100u, 100u)); /* at the budget is not over */
    wcet_begin(&p, 0u);
    TEST_ASSERT_TRUE(wcet_end(&p, 101u, 100u));
    TEST_ASSERT_EQUAL_UINT32(1u, p.overruns);
    wcet_begin(&p, 0u);
    TEST_ASSERT_FALSE(wcet_end(&p, 1000000u, 0u)); /* budget 0 = none */
    TEST_ASSERT_EQUAL_UINT32(1u, p.overruns);
}

static void test_counters_saturate(void)
{
    p.count = UINT32_MAX;
    p.overruns = UINT32_MAX;
    wcet_begin(&p, 0u);
    TEST_ASSERT_TRUE(wcet_end(&p, 10u, 1u));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, p.count);
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, p.overruns);
}

static void test_null_is_ignored(void)
{
    wcet_probe_init(NULL);
    wcet_begin(NULL, 1u);
    TEST_ASSERT_FALSE(wcet_end(NULL, 2u, 1u));
}

static void test_unit_conversions(void)
{
    TEST_ASSERT_EQUAL_UINT32(480000u, wcet_us_to_cycles(1000u, 480000000u));
    TEST_ASSERT_EQUAL_UINT32(1000u, wcet_cycles_to_us(480000u, 480000000u));
    TEST_ASSERT_EQUAL_UINT32(0u, wcet_cycles_to_us(480000u, 0u));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, wcet_us_to_cycles(UINT32_MAX, 480000000u)); /* saturates */
}

static void test_the_ekf_budget_is_five_percent_of_its_period(void)
{
    TEST_ASSERT_EQUAL_UINT32(20u, WCET_PERIOD_EKF_US / WCET_BUDGET_EKF_US);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_step_records_last_max_and_count);
    RUN_TEST(test_one_counter_wrap_inside_a_step_is_harmless);
    RUN_TEST(test_the_budget_counts_overruns_only_above_it);
    RUN_TEST(test_counters_saturate);
    RUN_TEST(test_null_is_ignored);
    RUN_TEST(test_unit_conversions);
    RUN_TEST(test_the_ekf_budget_is_five_percent_of_its_period);
    return UNITY_END();
}
