/*
 * L0 tests for the state behind DID 0xFD04 RESET_STATUS (D-155 item 4). Every position, mask
 * and value comes from gen/.
 */
#include "services/reset_status.h"

#include "platform_uds.h"

#include <string.h>
#include <unity.h>

#define LEN PLATFORM_UDS_DID_RESET_STATUS_LENGTH
#define VALID PLATFORM_UDS_RESET_STATUS_RECORD_VALID_MASK
#define HELD_OFF PLATFORM_UDS_RESET_STATUS_TESTER_HELD_OFF_MASK
#define QM_OFF PLATFORM_UDS_RESET_STATUS_QM_TASKS_OFF_MASK

static uint8_t rec[LEN];

void setUp(void)
{
    reset_status_init();
    (void)memset(rec, 0xA5, sizeof rec);
}

void tearDown(void)
{
}

static uint8_t flags_for(uint32_t count, bool held_off, bool qm_off)
{
    const reset_status_t status = {RESET_CAUSE_IWDG, RESET_FAULT_NONE, count, held_off, qm_off};
    reset_status_set(&status);
    TEST_ASSERT_TRUE(reset_status_read(rec, LEN));
    return rec[PLATFORM_UDS_RESET_STATUS_RECORD_VALID_BYTE];
}

static uint32_t count_read(void)
{
    const uint32_t at = PLATFORM_UDS_RESET_STATUS_UNPLANNED_RESETS_BYTE;
    return ((uint32_t)rec[at] << 8u) | rec[at + 1u];
}

static void test_without_a_boot_record_everything_reads_zero_and_not_valid(void)
{
    const uint8_t zeros[LEN] = {0u};
    TEST_ASSERT_TRUE(reset_status_read(rec, LEN));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(zeros, rec, LEN);
}

static void test_cause_and_fault_are_reported(void)
{
    const reset_status_t status = {RESET_CAUSE_SOFTWARE, RESET_FAULT_BUS, 1u, false, true};
    reset_status_set(&status);
    reset_status_set(NULL); /* ignored */
    TEST_ASSERT_TRUE(reset_status_read(rec, LEN));
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_UDS_RESET_STATUS_CAUSE_SOFTWARE, rec[PLATFORM_UDS_RESET_STATUS_CAUSE_BYTE]);
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_UDS_RESET_STATUS_FAULT_BUS, rec[PLATFORM_UDS_RESET_STATUS_FAULT_BYTE]);
    TEST_ASSERT_EQUAL_UINT32(1u, count_read());
}

static void test_each_flag_reports_its_own_decision(void)
{
    TEST_ASSERT_EQUAL_HEX8(VALID, flags_for(0u, false, false));
    TEST_ASSERT_EQUAL_HEX8(VALID | QM_OFF, flags_for(1u, false, true));
    TEST_ASSERT_EQUAL_HEX8(VALID | HELD_OFF, flags_for(3u, true, false));
    TEST_ASSERT_EQUAL_HEX8(VALID | QM_OFF | HELD_OFF, flags_for(3u, true, true));
}

static void test_the_count_saturates_and_never_wraps(void)
{
    const uint32_t max = PLATFORM_UDS_RESET_STATUS_UNPLANNED_RESETS_MAX;
    (void)flags_for(max - 1u, true, true);
    TEST_ASSERT_EQUAL_UINT32(max - 1u, count_read());
    (void)flags_for(max + 1u, true, true);
    TEST_ASSERT_EQUAL_UINT32(max, count_read());
    (void)flags_for(UINT32_MAX, true, true);
    TEST_ASSERT_EQUAL_UINT32(max, count_read());
}

static void test_a_wrong_length_or_null_is_refused(void)
{
    TEST_ASSERT_FALSE(reset_status_read(rec, LEN - 1u));
    TEST_ASSERT_FALSE(reset_status_read(rec, LEN + 1u));
    TEST_ASSERT_FALSE(reset_status_read(NULL, LEN));
    TEST_ASSERT_EQUAL_HEX8(0xA5, rec[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_without_a_boot_record_everything_reads_zero_and_not_valid);
    RUN_TEST(test_cause_and_fault_are_reported);
    RUN_TEST(test_each_flag_reports_its_own_decision);
    RUN_TEST(test_the_count_saturates_and_never_wraps);
    RUN_TEST(test_a_wrong_length_or_null_is_refused);
    return UNITY_END();
}
