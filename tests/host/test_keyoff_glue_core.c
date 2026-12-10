/*
 * L0 tests for the pure key-off glue (features/power/keyoff_glue_core, D-138 README items
 * 2, 3 and 4): the acknowledgement checks and timeout, the input mapping (engine speed
 * STALE/NONE is neither running nor stopped), the software bound on HOLD on-time and the
 * ShutdownRequest frame through the generated pack.
 */
#include "features/power/keyoff_glue_core.h"
#include "keyoff_peer.h"
#include "platform.h"

#include <string.h>
#include <unity.h>

#define ACK_LEN ((uint8_t)PLATFORM_SHUTDOWN_ACK_LENGTH)
#define HALTING PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_HALTING_CHOICE
#define READY PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_READY_TO_CUT_CHOICE

void setUp(void) {}
void tearDown(void) {}

static void ack_frame(uint8_t state, uint8_t id, uint8_t data[PLATFORM_SHUTDOWN_ACK_LENGTH])
{
    keyoff_peer_ack(data, state, id);
}

static vehicle_signal_sample_t sample(vehicle_signal_state_t st, uint32_t raw, float phys)
{
    vehicle_signal_sample_t s;
    (void)memset(&s, 0, sizeof s);
    s.state = st;
    s.raw = raw;
    s.physical = phys;
    return s;
}

static void test_ack_is_fresh_for_three_cycles_then_not(void)
{
    keyoff_ack_t a;
    uint8_t d[PLATFORM_SHUTDOWN_ACK_LENGTH];
    keyoff_ack_init(&a);
    TEST_ASSERT_FALSE(keyoff_ack_fresh(&a, 0u));
    ack_frame((uint8_t)READY, 5u, d);
    TEST_ASSERT_TRUE(keyoff_ack_rx(&a, d, ACK_LEN, 1000u));
    TEST_ASSERT_TRUE(keyoff_ack_fresh(&a, 1000u + KEYOFF_ACK_TIMEOUT_MS));
    TEST_ASSERT_FALSE(keyoff_ack_fresh(&a, 1000u + KEYOFF_ACK_TIMEOUT_MS + 1u));
    TEST_ASSERT_EQUAL_UINT32(3u * PLATFORM_SHUTDOWN_ACK_CYCLE_TIME_MS, KEYOFF_ACK_TIMEOUT_MS);
    TEST_ASSERT_FALSE(keyoff_ack_fresh(NULL, 0u));
}

static void test_ack_freshness_is_wrap_safe(void)
{
    keyoff_ack_t a;
    uint8_t d[PLATFORM_SHUTDOWN_ACK_LENGTH];
    keyoff_ack_init(&a);
    ack_frame((uint8_t)HALTING, 1u, d);
    TEST_ASSERT_TRUE(keyoff_ack_rx(&a, d, ACK_LEN, UINT32_MAX - 50u));
    TEST_ASSERT_TRUE(keyoff_ack_fresh(&a, 100u));
    TEST_ASSERT_FALSE(keyoff_ack_fresh(&a, 400u));
}

static void test_wrong_dlc_is_ignored_and_keeps_the_old_ack(void)
{
    keyoff_ack_t a;
    uint8_t d[PLATFORM_SHUTDOWN_ACK_LENGTH];
    keyoff_ack_init(&a);
    ack_frame((uint8_t)READY, 2u, d);
    TEST_ASSERT_TRUE(keyoff_ack_rx(&a, d, ACK_LEN, 100u));
    TEST_ASSERT_FALSE(keyoff_ack_rx(&a, d, ACK_LEN - 1u, 150u));
    TEST_ASSERT_FALSE(keyoff_ack_rx(&a, d, 0u, 150u));
    TEST_ASSERT_FALSE(keyoff_ack_rx(&a, d, (uint8_t)(ACK_LEN + 1u), 150u));
    TEST_ASSERT_FALSE(keyoff_ack_rx(&a, NULL, ACK_LEN, 150u));
    TEST_ASSERT_FALSE(keyoff_ack_rx(NULL, d, ACK_LEN, 150u));
    TEST_ASSERT_EQUAL_UINT32(100u, a.rx_ms); /* a rejected frame never refreshes */
}

static void test_reserved_state_reads_as_none(void)
{
    keyoff_ack_t a;
    uint8_t d[PLATFORM_SHUTDOWN_ACK_LENGTH];
    keyoff_ack_init(&a);
    ack_frame((uint8_t)PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_RESERVED_CHOICE, 3u, d);
    TEST_ASSERT_TRUE(keyoff_ack_rx(&a, d, ACK_LEN, 10u));
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_NONE_CHOICE, a.state);
}

static void test_inputs_carry_a_fresh_ack_and_drop_a_stale_one(void)
{
    keyoff_ack_t a;
    keyoff_bound_t b;
    keyoff_in_t in;
    uint8_t d[PLATFORM_SHUTDOWN_ACK_LENGTH];
    keyoff_ack_init(&a);
    keyoff_bound_init(&b);
    ack_frame((uint8_t)READY, 7u, d);
    (void)keyoff_ack_rx(&a, d, ACK_LEN, 1000u);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, NULL, &a, true, 1100u);
    TEST_ASSERT_TRUE(in.ack_fresh);
    TEST_ASSERT_EQUAL_UINT8(READY, in.ack_state);
    TEST_ASSERT_EQUAL_UINT8(7u, in.ack_id);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, NULL, &a, true, 1000u + KEYOFF_ACK_TIMEOUT_MS + 1u);
    TEST_ASSERT_FALSE(in.ack_fresh);
    TEST_ASSERT_EQUAL_UINT8(0u, in.ack_state);
}

/* README item 3: engine_running turns false once the engine speed DID is STALE. */
static void test_engine_flags_follow_the_sample_state(void)
{
    keyoff_ack_t a;
    keyoff_bound_t b;
    keyoff_in_t in;
    keyoff_ack_init(&a);
    keyoff_bound_init(&b);
    vehicle_signal_sample_t s = sample(VEHICLE_SIGNAL_VALID, 4000u, 1000.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_OFF, &s, NULL, &a, true, 0u);
    TEST_ASSERT_TRUE(in.engine_running);
    TEST_ASSERT_FALSE(in.engine_stopped);
    s = sample(VEHICLE_SIGNAL_STALE, 4000u, 1000.0f); /* the ECU lost power at key-off */
    keyoff_glue_inputs(&in, &b, HAL_KL15_OFF, &s, NULL, &a, true, 0u);
    TEST_ASSERT_FALSE(in.engine_running);
    TEST_ASSERT_FALSE(in.engine_stopped); /* unknown: no low-voltage trip */
    s = sample(VEHICLE_SIGNAL_NONE, 0u, 0.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_OFF, &s, NULL, &a, true, 0u);
    TEST_ASSERT_FALSE(in.engine_running);
    TEST_ASSERT_FALSE(in.engine_stopped);
    s = sample(VEHICLE_SIGNAL_VALID, 0u, 0.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_OFF, &s, NULL, &a, true, 0u);
    TEST_ASSERT_FALSE(in.engine_running);
    TEST_ASSERT_TRUE(in.engine_stopped);
    keyoff_glue_inputs(&in, &b, HAL_KL15_OFF, NULL, NULL, &a, true, 0u);
    TEST_ASSERT_FALSE(in.engine_running);
    TEST_ASSERT_FALSE(in.engine_stopped);
}

static void test_battery_is_valid_only_for_a_valid_plausible_sample(void)
{
    keyoff_ack_t a;
    keyoff_bound_t b;
    keyoff_in_t in;
    keyoff_ack_init(&a);
    keyoff_bound_init(&b);
    vehicle_signal_sample_t s = sample(VEHICLE_SIGNAL_VALID, 0u, 12.345f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, &s, &a, true, 0u);
    TEST_ASSERT_TRUE(in.battery_valid);
    TEST_ASSERT_EQUAL_UINT16(12345u, in.battery_mv);
    s = sample(VEHICLE_SIGNAL_STALE, 0u, 12.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, &s, &a, true, 0u);
    TEST_ASSERT_FALSE(in.battery_valid);
    s = sample(VEHICLE_SIGNAL_VALID, 0u, -1.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, &s, &a, true, 0u);
    TEST_ASSERT_FALSE(in.battery_valid);
    s = sample(VEHICLE_SIGNAL_VALID, 0u, 1000.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, &s, &a, true, 0u);
    TEST_ASSERT_FALSE(in.battery_valid);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, NULL, &a, true, 0u);
    TEST_ASSERT_FALSE(in.battery_valid);
}

static void test_kl15_levels_map_and_unknown_is_invalid(void)
{
    keyoff_ack_t a;
    keyoff_bound_t b;
    keyoff_in_t in;
    keyoff_ack_init(&a);
    keyoff_bound_init(&b);
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, NULL, &a, true, 0u);
    TEST_ASSERT_TRUE(in.kl15_valid && in.kl15_on);
    keyoff_glue_inputs(&in, &b, HAL_KL15_OFF, NULL, NULL, &a, true, 0u);
    TEST_ASSERT_TRUE(in.kl15_valid && !in.kl15_on);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, NULL, NULL, &a, true, 0u);
    TEST_ASSERT_FALSE(in.kl15_valid);
}

/* README item 2: an unreadable KL15 sense cannot hold the supply forever. */
static void test_unreadable_sense_becomes_key_off_after_the_bound(void)
{
    keyoff_ack_t a;
    keyoff_bound_t b;
    keyoff_in_t in;
    keyoff_ack_init(&a);
    keyoff_bound_init(&b);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, NULL, NULL, &a, true, 1000u);
    TEST_ASSERT_FALSE(in.kl15_valid);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, NULL, NULL, &a, true, 1000u + KEYOFF_KL15_INVALID_MAX_MS - 1u);
    TEST_ASSERT_FALSE(in.kl15_valid);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, NULL, NULL, &a, true, 1000u + KEYOFF_KL15_INVALID_MAX_MS);
    TEST_ASSERT_TRUE(in.kl15_valid);
    TEST_ASSERT_FALSE(in.kl15_on);
    /* a readable sense restarts the bound */
    keyoff_glue_inputs(&in, &b, HAL_KL15_ON, NULL, NULL, &a, true, 1000u + KEYOFF_KL15_INVALID_MAX_MS + 1u);
    TEST_ASSERT_TRUE(in.kl15_on);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, NULL, NULL, &a, true, 1000u + KEYOFF_KL15_INVALID_MAX_MS + 2u);
    TEST_ASSERT_FALSE(in.kl15_valid);
}

static void test_a_running_engine_holds_the_bound_off(void)
{
    keyoff_ack_t a;
    keyoff_bound_t b;
    keyoff_in_t in;
    keyoff_ack_init(&a);
    keyoff_bound_init(&b);
    const vehicle_signal_sample_t run = sample(VEHICLE_SIGNAL_VALID, 4000u, 1000.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, &run, NULL, &a, true, 0u);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, &run, NULL, &a, true, 5u * KEYOFF_KL15_INVALID_MAX_MS);
    TEST_ASSERT_FALSE(in.kl15_valid);
    /* the engine stops (or its DID goes STALE): the bound starts only now */
    const vehicle_signal_sample_t stale = sample(VEHICLE_SIGNAL_STALE, 4000u, 1000.0f);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, &stale, NULL, &a, true, 5u * KEYOFF_KL15_INVALID_MAX_MS + 10u);
    TEST_ASSERT_FALSE(in.kl15_valid);
    keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, &stale, NULL, &a, true,
                       5u * KEYOFF_KL15_INVALID_MAX_MS + 10u + KEYOFF_KL15_INVALID_MAX_MS);
    TEST_ASSERT_TRUE(in.kl15_valid);
}

static void test_a_valid_engine_speed_or_a_noisy_ecu_never_counts_toward_the_bound(void)
{
    keyoff_ack_t a;
    keyoff_bound_t b;
    keyoff_in_t in;
    keyoff_ack_init(&a);
    keyoff_bound_init(&b);
    const vehicle_signal_sample_t idle = sample(VEHICLE_SIGNAL_VALID, 0u, 0.0f); /* key on, engine off */
    for (uint32_t t = 0u; t <= 20u * KEYOFF_KL15_INVALID_MAX_MS; t += 1000u) {
        keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, &idle, NULL, &a, true, t);
        TEST_ASSERT_FALSE(in.kl15_valid);
    }
    /* a latched or stopped tester: silence is not proof of key off */
    for (uint32_t t = 0u; t <= 20u * KEYOFF_KL15_INVALID_MAX_MS; t += 1000u) {
        keyoff_glue_inputs(&in, &b, HAL_KL15_UNKNOWN, NULL, NULL, &a, false, t);
        TEST_ASSERT_FALSE(in.kl15_valid);
    }
    keyoff_glue_inputs(&in, NULL, HAL_KL15_UNKNOWN, NULL, NULL, &a, true, 0u); /* NULL: no-op */
    keyoff_glue_inputs(NULL, &b, HAL_KL15_UNKNOWN, NULL, NULL, &a, true, 0u);
    keyoff_ack_init(NULL);
    keyoff_bound_init(NULL);
}

static void test_request_frame_packs_the_out_fields(void)
{
    keyoff_out_t out;
    uint8_t d[PLATFORM_SHUTDOWN_REQUEST_LENGTH];
    struct platform_shutdown_request_t m;
    (void)memset(&out, 0, sizeof out);
    out.request = (uint8_t)PLATFORM_SHUTDOWN_REQUEST_SHUTDOWN_REQUEST_SHUTDOWN_CHOICE;
    out.reason = (uint8_t)PLATFORM_SHUTDOWN_REQUEST_SHUTDOWN_REASON_LOW_VOLTAGE_CHOICE;
    out.request_id = 9u;
    out.deadline_s = 25u;
    TEST_ASSERT_TRUE(keyoff_request_frame(&out, d));
    keyoff_peer_decode_request(d, &m);
    TEST_ASSERT_EQUAL_UINT8(out.request, m.shutdown_request);
    TEST_ASSERT_EQUAL_UINT8(out.reason, m.shutdown_reason);
    TEST_ASSERT_EQUAL_UINT8(9u, m.shutdown_request_id);
    TEST_ASSERT_EQUAL_UINT8(25u, m.shutdown_deadline);
    out.request_id = 16u; /* out of the 4 bit range: refused, never masked */
    TEST_ASSERT_FALSE(keyoff_request_frame(&out, d));
    TEST_ASSERT_FALSE(keyoff_request_frame(NULL, d));
    TEST_ASSERT_FALSE(keyoff_request_frame(&out, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_ack_is_fresh_for_three_cycles_then_not);
    RUN_TEST(test_ack_freshness_is_wrap_safe);
    RUN_TEST(test_wrong_dlc_is_ignored_and_keeps_the_old_ack);
    RUN_TEST(test_reserved_state_reads_as_none);
    RUN_TEST(test_inputs_carry_a_fresh_ack_and_drop_a_stale_one);
    RUN_TEST(test_engine_flags_follow_the_sample_state);
    RUN_TEST(test_battery_is_valid_only_for_a_valid_plausible_sample);
    RUN_TEST(test_kl15_levels_map_and_unknown_is_invalid);
    RUN_TEST(test_unreadable_sense_becomes_key_off_after_the_bound);
    RUN_TEST(test_a_running_engine_holds_the_bound_off);
    RUN_TEST(test_a_valid_engine_speed_or_a_noisy_ecu_never_counts_toward_the_bound);
    RUN_TEST(test_request_frame_packs_the_out_fields);
    return UNITY_END();
}
