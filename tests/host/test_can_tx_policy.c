/*
 * L0 tests for hal/can_tx_policy (T13b): dedicated replace-on-new, the one-element Tx FIFO
 * rule (reject, never drop-oldest), the stale-frame sweep, completion accounting and the
 * argument checks. CAN IDs come from the generated platform header.
 */
#include "hal/can_tx_policy.h"
#include "platform.h"

#include <stdint.h>
#include <unity.h>

#define SPEED_ID PLATFORM_VEHICLE_SPEED_FRAME_ID
#define HB_ID PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID
#define ENGINE_ID PLATFORM_VEHICLE_ENGINE_FRAME_ID
#define FIFO0_BIT (1u << CAN_TX_POLICY_DEDICATED_MAX)

static can_tx_policy_t pol;
static const can_port_tx_id_t ded[2] = {{SPEED_ID, false}, {HB_ID, false}};

void setUp(void)
{
    TEST_ASSERT_TRUE(can_tx_policy_init(&pol, 4u, 100u));
    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_tx_policy_set_dedicated(&pol, ded, 2u));
}
void tearDown(void) {}

static void test_dedicated_empty_buffer_is_written(void)
{
    const can_tx_decision_t d = can_tx_policy_decide(&pol, HB_ID, false, 0u);
    TEST_ASSERT_EQUAL(CAN_TX_ACT_WRITE_DEDICATED, d.action);
    TEST_ASSERT_EQUAL_UINT32(1u, d.buffer);
}

static void test_dedicated_pending_buffer_is_replaced_not_written(void)
{
    const can_tx_decision_t d = can_tx_policy_decide(&pol, SPEED_ID, false, 1u);
    TEST_ASSERT_EQUAL(CAN_TX_ACT_REPLACE_CANCEL, d.action);
    TEST_ASSERT_EQUAL_UINT32(0u, d.buffer);
    TEST_ASSERT_EQUAL_UINT32(1u, pol.counters.replaced);
}

static void test_dedicated_ignores_a_busy_fifo(void)
{
    const can_tx_decision_t d = can_tx_policy_decide(&pol, SPEED_ID, false, FIFO0_BIT);
    TEST_ASSERT_EQUAL(CAN_TX_ACT_WRITE_DEDICATED, d.action);
}

static void test_fifo_free_is_written(void)
{
    /* A pending dedicated buffer does not block the FIFO. */
    const can_tx_decision_t d = can_tx_policy_decide(&pol, ENGINE_ID, false, 0x3u);
    TEST_ASSERT_EQUAL(CAN_TX_ACT_WRITE_FIFO, d.action);
}

static void test_fifo_busy_rejects_with_any_element_pending(void)
{
    uint32_t i;
    for (i = 0u; i < 4u; i++) {
        const can_tx_decision_t d = can_tx_policy_decide(&pol, ENGINE_ID, false, FIFO0_BIT << i);
        TEST_ASSERT_EQUAL(CAN_TX_ACT_REJECT_FIFO_BUSY, d.action);
    }
    TEST_ASSERT_EQUAL_UINT32(4u, pol.counters.rejected_fifo_busy);
    /* A bit beyond the FIFO area is not a FIFO element. */
    TEST_ASSERT_EQUAL(CAN_TX_ACT_WRITE_FIFO,
                      can_tx_policy_decide(&pol, ENGINE_ID, false, FIFO0_BIT << 4).action);
}

static void test_extended_id_does_not_match_a_standard_slot(void)
{
    TEST_ASSERT_EQUAL(CAN_TX_ACT_WRITE_FIFO, can_tx_policy_decide(&pol, SPEED_ID, true, 0u).action);
}

static void test_queued_counts_and_stamps(void)
{
    can_tx_policy_queued(&pol, 0u, false, 10u);
    can_tx_policy_queued(&pol, 9u, true, 11u);
    TEST_ASSERT_EQUAL_UINT32(1u, pol.counters.accepted_dedicated);
    TEST_ASSERT_EQUAL_UINT32(1u, pol.counters.accepted_fifo);
    can_tx_policy_queued(&pol, 99u, true, 0u); /* out of range: ignored */
    TEST_ASSERT_EQUAL_UINT32(1u, pol.counters.accepted_fifo);
}

static void test_stale_frames_are_cancelled_after_the_bound(void)
{
    can_tx_policy_queued(&pol, 0u, false, 1000u);
    can_tx_policy_queued(&pol, 8u, true, 1050u);
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(&pol, 0x101u, 1100u)); /* age 100, 50 */
    TEST_ASSERT_EQUAL_HEX32(1u, can_tx_policy_stale_mask(&pol, 0x101u, 1101u)); /* age 101 */
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(&pol, 0x100u, 1151u)); /* FIFO: can_sm's */
    TEST_ASSERT_EQUAL_UINT32(1u, pol.counters.stale_cancelled);
    /* A buffer that is no longer pending is never reported. */
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(&pol, 0u, 5000u));
}

static void test_stale_sweep_never_touches_fifo_frames(void)
{
    /* A FIFO frame far past the bound while a dedicated write arrives: not cancelled. */
    can_tx_policy_queued(&pol, 8u, true, 0u);
    TEST_ASSERT_EQUAL(CAN_TX_ACT_WRITE_DEDICATED, can_tx_policy_decide(&pol, HB_ID, false, FIFO0_BIT).action);
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(&pol, FIFO0_BIT, 100000u));
    TEST_ASSERT_EQUAL_UINT32(0u, pol.counters.stale_cancelled);
    /* ... while a stale dedicated frame next to it is. */
    can_tx_policy_queued(&pol, 1u, false, 0u);
    TEST_ASSERT_EQUAL_HEX32(2u, can_tx_policy_stale_mask(&pol, FIFO0_BIT | 2u, 100000u));
    TEST_ASSERT_EQUAL_HEX32(0xF00u, can_tx_policy_fifo_mask(&pol));
}

static void test_stale_is_wrap_safe_and_restamps(void)
{
    can_tx_policy_queued(&pol, 1u, false, 0xFFFFFFF0u);
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(&pol, 2u, 50u)); /* age 66 */
    TEST_ASSERT_EQUAL_HEX32(2u, can_tx_policy_stale_mask(&pol, 2u, 120u));
    /* Restamped at 120: the same slow cancel is not counted again at once. */
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(&pol, 2u, 130u));
    TEST_ASSERT_EQUAL_UINT32(1u, pol.counters.stale_cancelled);
}

static void test_stale_rule_can_be_disabled(void)
{
    TEST_ASSERT_TRUE(can_tx_policy_init(&pol, 1u, 0u));
    can_tx_policy_queued(&pol, 0u, false, 0u);
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(&pol, 1u, 0x7FFFFFFFu));
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_stale_mask(NULL, 1u, 5u));
}

static void test_completion_counts_new_txbto_bits_only(void)
{
    TEST_ASSERT_EQUAL_UINT32(2u, can_tx_policy_complete(&pol, 0x3u));
    TEST_ASSERT_EQUAL_UINT32(0u, can_tx_policy_complete(&pol, 0x3u));
    TEST_ASSERT_EQUAL_UINT32(1u, can_tx_policy_complete(&pol, 0x7u));
    /* A new request on buffer 0 clears its TXBTO bit: the next completion counts again. */
    can_tx_policy_queued(&pol, 0u, false, 0u);
    TEST_ASSERT_EQUAL_UINT32(1u, can_tx_policy_complete(&pol, 0x7u));
    TEST_ASSERT_EQUAL_UINT32(4u, pol.counters.completed);
    TEST_ASSERT_EQUAL_UINT32(0u, can_tx_policy_complete(NULL, 1u));
}

static void test_set_dedicated_validation(void)
{
    const can_port_tx_id_t dup[2] = {{SPEED_ID, false}, {SPEED_ID, false}};
    const can_port_tx_id_t bad[1] = {{0x800u, false}};
    const can_port_tx_id_t ext[1] = {{0x800u, true}};
    can_port_tx_id_t nine[CAN_TX_POLICY_DEDICATED_MAX + 1u];
    uint32_t i;

    for (i = 0u; i <= CAN_TX_POLICY_DEDICATED_MAX; i++) {
        nine[i].id = 0x100u + i;
        nine[i].extended = false;
    }
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_tx_policy_set_dedicated(&pol, dup, 2u));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_tx_policy_set_dedicated(&pol, bad, 1u));
    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_tx_policy_set_dedicated(&pol, ext, 1u));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG,
                      can_tx_policy_set_dedicated(&pol, nine, CAN_TX_POLICY_DEDICATED_MAX + 1u));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_tx_policy_set_dedicated(&pol, NULL, 1u));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_tx_policy_set_dedicated(NULL, ded, 1u));
    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_tx_policy_set_dedicated(&pol, nine, CAN_TX_POLICY_DEDICATED_MAX));
    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_tx_policy_set_dedicated(&pol, NULL, 0u));
    TEST_ASSERT_EQUAL(CAN_TX_ACT_WRITE_FIFO, can_tx_policy_decide(&pol, SPEED_ID, false, 0u).action);
}

static void test_init_validation(void)
{
    TEST_ASSERT_FALSE(can_tx_policy_init(NULL, 1u, 0u));
    TEST_ASSERT_FALSE(can_tx_policy_init(&pol, 0u, 0u));
    TEST_ASSERT_FALSE(can_tx_policy_init(&pol, 25u, 0u));
    TEST_ASSERT_TRUE(can_tx_policy_init(&pol, 24u, 0u));
    TEST_ASSERT_EQUAL_HEX32(0xFFFFFF00u, can_tx_policy_fifo_mask(&pol));
    TEST_ASSERT_EQUAL_HEX32(0u, can_tx_policy_fifo_mask(NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_dedicated_empty_buffer_is_written);
    RUN_TEST(test_dedicated_pending_buffer_is_replaced_not_written);
    RUN_TEST(test_dedicated_ignores_a_busy_fifo);
    RUN_TEST(test_fifo_free_is_written);
    RUN_TEST(test_fifo_busy_rejects_with_any_element_pending);
    RUN_TEST(test_extended_id_does_not_match_a_standard_slot);
    RUN_TEST(test_queued_counts_and_stamps);
    RUN_TEST(test_stale_frames_are_cancelled_after_the_bound);
    RUN_TEST(test_stale_sweep_never_touches_fifo_frames);
    RUN_TEST(test_stale_is_wrap_safe_and_restamps);
    RUN_TEST(test_stale_rule_can_be_disabled);
    RUN_TEST(test_completion_counts_new_txbto_bits_only);
    RUN_TEST(test_set_dedicated_validation);
    RUN_TEST(test_init_validation);
    return UNITY_END();
}
