/*
 * L0 tests for the key-off glue (features/power/keyoff, D-138) on the host CAN port bound to
 * the in-process bus, the host power pins and a manual clock: a peer plays the Pi 5's
 * ShutdownAck 0x122 and reads rt-core's ShutdownRequest 0x121. Checked: HOLD is asserted
 * from open on, the request sequence and its id, release on READY_TO_CUT or at the timeout,
 * the DLC and 3-cycle freshness of the acknowledgement, engine_running dropping once the
 * engine-speed DID is STALE (item 3) and the bound on an unreadable KL15 sense (item 2).
 */
#include "features/power/keyoff.h"
#include "keyoff_peer.h"
#include "hal/host/can_port_host.h"
#include "hal/host/hal_time_host.h"
#include "hal/host/power_io_host.h"
#include "hal/host/vbus.h"
#include "platform.h"
#include "services/can_if.h"
#include "platform_uds.h"
#include "services/can_sm.h"
#include "services/diag.h"
#include "services/power_io.h"
#include "services/timebase.h"
#include "services/vehicle_signals.h"
#include "vehicle_cl250.h"

#include <string.h>
#include <unity.h>

#define START_MS 5000u
#define REQ_NONE PLATFORM_SHUTDOWN_REQUEST_SHUTDOWN_REQUEST_NONE_CHOICE
#define REQ_SHUTDOWN PLATFORM_SHUTDOWN_REQUEST_SHUTDOWN_REQUEST_SHUTDOWN_CHOICE
#define ACK_HALTING PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_HALTING_CHOICE
#define ACK_READY PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_READY_TO_CUT_CHOICE
#define SPEED_IDX ((uint32_t)VEHICLE_CL250_IDX_ENGINE_SPEED)
#define BATT_IDX ((uint32_t)VEHICLE_CL250_IDX_BATTERY_VOLTAGE)

static vbus_t bus_p;
static vbus_t bus_v;
static uint8_t node_dut;
static uint8_t node_peer;
static uint8_t node_vehicle;
static keyoff_glue_t g;
static struct platform_shutdown_request_t last_req;
static uint32_t req_frames;
static uint32_t last_req_ms;
static bool tester_latched;

void setUp(void)
{
    hal_time_host_use_manual(START_MS);
    power_io_host_reset();
    vehicle_signals_init();
    vbus_init(&bus_p);
    vbus_init(&bus_v);
    TEST_ASSERT_TRUE(vbus_attach(&bus_p, &node_dut));
    TEST_ASSERT_TRUE(vbus_attach(&bus_p, &node_peer));
    TEST_ASSERT_TRUE(vbus_attach(&bus_v, &node_vehicle));
    TEST_ASSERT_TRUE(can_port_host_bind_vbus(CAN_PORT_PLATFORM, &bus_p, node_dut));
    TEST_ASSERT_TRUE(can_port_host_bind_vbus(CAN_PORT_VEHICLE, &bus_v, node_vehicle));
    can_if_init();
    diag_init(timebase_now_ms());
    tester_latched = false;
    TEST_ASSERT_TRUE(keyoff_glue_open(&g));
    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_if_apply_filters(CAN_PORT_PLATFORM));
    can_sm_step(CAN_PORT_VEHICLE);
    can_sm_step(CAN_PORT_PLATFORM);
    (void)memset(&last_req, 0, sizeof last_req);
    req_frames = 0u;
    last_req_ms = 0u;
}

void tearDown(void)
{
    can_port_host_unbind_all();
    hal_time_host_use_monotonic();
}

/* The engine-speed / battery DIDs written "now" by the (absent) UDS client. */
static void write_signals(uint32_t rpm_raw, float rpm, float volts)
{
    const uint32_t now = timebase_now_ms();
    TEST_ASSERT_TRUE(vehicle_signals_write(SPEED_IDX, rpm_raw, rpm, now));
    TEST_ASSERT_TRUE(vehicle_signals_write(BATT_IDX, 0u, volts, now));
}

static void peer_drain(void)
{
    can_frame_t f;
    while (vbus_recv(&bus_p, node_peer, &f) == CAN_PORT_OK) {
        if (f.id == PLATFORM_SHUTDOWN_REQUEST_FRAME_ID) {
            TEST_ASSERT_EQUAL_UINT8(PLATFORM_SHUTDOWN_REQUEST_LENGTH, f.dlc);
            keyoff_peer_decode_request(f.data, &last_req);
            req_frames++;
            last_req_ms = timebase_now_ms();
        }
    }
}

static void pass(void)
{
    const diag_vehicle_tester_t st = {false, true, tester_latched,
                                      (uint8_t)PLATFORM_UDS_VEHICLE_TESTER_STATUS_FAULT_NONE};
    diag_set_vehicle_tester(&st, timebase_now_ms());
    can_sm_step(CAN_PORT_PLATFORM);
    (void)can_if_dispatch(CAN_PORT_PLATFORM, 32u);
    keyoff_glue_step(&g);
    peer_drain();
}

/* Runs ms of time in dt-ms passes, refreshing the signals each pass while refresh is set. */
static void run(uint32_t ms, uint32_t dt, bool refresh, uint32_t rpm_raw, float volts)
{
    for (uint32_t t = 0u; t < ms; t += dt) {
        if (refresh) {
            write_signals(rpm_raw, (float)rpm_raw / 4.0f, volts);
        }
        vehicle_signals_expire(timebase_now_ms());
        pass();
        hal_time_host_advance(dt);
    }
}

static void peer_ack_raw(uint8_t state, uint8_t id, uint8_t dlc)
{
    can_frame_t f;
    (void)memset(&f, 0, sizeof f);
    keyoff_peer_ack(f.data, state, id);
    f.id = PLATFORM_SHUTDOWN_ACK_FRAME_ID;
    f.extended = PLATFORM_SHUTDOWN_ACK_IS_EXTENDED != 0;
    f.dlc = dlc;
    TEST_ASSERT_EQUAL(CAN_PORT_OK, vbus_send(&bus_p, node_peer, &f));
}

static void peer_ack(uint8_t state, uint8_t id)
{
    peer_ack_raw(state, id, (uint8_t)PLATFORM_SHUTDOWN_ACK_LENGTH);
}

/* Riding with the key on, then the key turns off and the engine stopped. */
static void start_key_off(void)
{
    power_io_host_set_kl15(HAL_KL15_ON);
    run(1000u, 10u, true, 4000u, 13.5f);
    TEST_ASSERT_TRUE(power_io_host_hold());
    power_io_host_set_kl15(HAL_KL15_OFF);
    run(1000u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE(keyoff_glue_close_logs(&g));
}

static void test_open_asserts_hold_and_registers_0x122_on_the_platform_bus(void)
{
    TEST_ASSERT_TRUE(g.opened);
    TEST_ASSERT_TRUE(power_io_host_hold());
    TEST_ASSERT_TRUE(power_io_hold_commanded());
    run(500u, 10u, true, 4000u, 13.5f);
    TEST_ASSERT_EQUAL_UINT32(0u, can_if_unrouted_count(CAN_PORT_PLATFORM));
}

static void test_open_after_the_filters_are_sealed_is_refused_but_hold_stays_bounded(void)
{
    /* safety review MAJOR-2: a refused receiver must not make HOLD unbounded */
    keyoff_glue_t late;
    TEST_ASSERT_FALSE(keyoff_glue_open(&late));
    TEST_ASSERT_TRUE(late.active);
    TEST_ASSERT_TRUE(power_io_host_hold());
    power_io_host_set_kl15(HAL_KL15_ON);
    for (uint32_t t = 0u; t < 1000u; t += 10u) {
        write_signals(0u, 0.0f, 13.5f);
        keyoff_glue_step(&late);
        hal_time_host_advance(10u);
    }
    power_io_host_set_kl15(HAL_KL15_OFF);
    for (uint32_t t = 0u; t < KEYOFF_TIMEOUT_MS + 2000u; t += 10u) {
        write_signals(0u, 0.0f, 13.5f);
        keyoff_glue_step(&late);
        hal_time_host_advance(10u);
    }
    TEST_ASSERT_FALSE(power_io_host_hold());
    TEST_ASSERT_FALSE(keyoff_glue_open(NULL));
    keyoff_glue_step(NULL);
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(NULL));
}

static void test_a_glue_that_never_opened_does_nothing(void)
{
    keyoff_glue_t never;
    (void)memset(&never, 0, sizeof never);
    const uint32_t writes = power_io_host_hold_writes();
    keyoff_glue_step(&never);
    TEST_ASSERT_EQUAL_UINT32(writes, power_io_host_hold_writes());
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(&never));
}

static void test_request_none_goes_out_every_cycle_while_running(void)
{
    power_io_host_set_kl15(HAL_KL15_ON);
    run(1000u, 5u, true, 4000u, 13.5f);
    TEST_ASSERT_TRUE(req_frames >= 9u && req_frames <= 11u);
    TEST_ASSERT_EQUAL_UINT8(REQ_NONE, last_req.shutdown_request);
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(&g));
}

static void test_key_off_sends_a_request_and_ready_to_cut_releases_hold(void)
{
    start_key_off();
    TEST_ASSERT_TRUE(power_io_host_hold()); /* no acknowledgement yet */
    TEST_ASSERT_EQUAL_UINT8(REQ_SHUTDOWN, last_req.shutdown_request);
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_SHUTDOWN_REQUEST_SHUTDOWN_REASON_KEY_OFF_CHOICE, last_req.shutdown_reason);
    TEST_ASSERT_EQUAL_UINT8(1u, last_req.shutdown_request_id);
    TEST_ASSERT_TRUE(last_req.shutdown_deadline > 0u);
    peer_ack((uint8_t)ACK_HALTING, 1u);
    run(100u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE(power_io_host_hold());
    peer_ack((uint8_t)ACK_READY, 1u);
    run(20u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_FALSE(power_io_host_hold());
    TEST_ASSERT_FALSE(power_io_hold_commanded());
    TEST_ASSERT_EQUAL_UINT8(0u, last_req.shutdown_deadline); /* DONE: no further deadline */
}

static void test_ack_for_another_request_id_is_ignored(void)
{
    start_key_off();
    peer_ack((uint8_t)ACK_READY, 7u);
    run(200u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE(power_io_host_hold());
}

static void test_ack_with_a_wrong_dlc_is_ignored(void)
{
    start_key_off();
    peer_ack_raw((uint8_t)ACK_READY, 1u, (uint8_t)(PLATFORM_SHUTDOWN_ACK_LENGTH - 1u));
    run(200u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE(power_io_host_hold());
    peer_ack_raw((uint8_t)ACK_READY, 1u, 4u);
    run(200u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE(power_io_host_hold());
}

static void test_a_stale_ack_is_not_fresh_after_three_cycles(void)
{
    start_key_off();
    peer_ack((uint8_t)ACK_READY, 1u);
    /* the frame is received in the next pass: the step is delayed past the timeout, so the
     * receive stamp is the delayed dispatch; to age it the glue must see no pass for a while */
    hal_time_host_advance(0u);
    can_sm_step(CAN_PORT_PLATFORM);
    (void)can_if_dispatch(CAN_PORT_PLATFORM, 32u); /* stamped now, no keyoff step yet */
    hal_time_host_advance(KEYOFF_ACK_TIMEOUT_MS + 1u);
    pass();
    TEST_ASSERT_TRUE(power_io_host_hold());
}

static void test_without_an_ack_the_supply_is_cut_at_the_timeout(void)
{
    start_key_off();
    run(KEYOFF_TIMEOUT_MS - 1000u - 100u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE(power_io_host_hold());
    run(1500u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_FALSE(power_io_host_hold());
}

/* README item 3: a held VALID engine speed would veto the key-off forever. */
static void test_stale_engine_speed_stops_vetoing_the_key_off(void)
{
    power_io_host_set_kl15(HAL_KL15_ON);
    run(1000u, 10u, true, 4000u, 13.5f);
    power_io_host_set_kl15(HAL_KL15_OFF);
    run(2000u, 10u, true, 4000u, 13.5f); /* the engine still reads running: vetoed */
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(&g));
    /* the ECU loses power with the key: the DID stops being refreshed and turns STALE */
    run(5000u, 10u, false, 0u, 0.0f);
    TEST_ASSERT_TRUE(keyoff_glue_close_logs(&g));
    TEST_ASSERT_EQUAL_UINT8(REQ_SHUTDOWN, last_req.shutdown_request);
}

static void test_unreadable_sense_is_bounded_by_the_software_timer(void)
{
    /* KL15 never becomes readable (pin unconfigured): HOLD is asserted, then bounded */
    run(KEYOFF_KL15_INVALID_MAX_MS - 1000u, 100u, false, 0u, 0.0f);
    TEST_ASSERT_TRUE(power_io_host_hold());
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(&g));
    run(2000u, 100u, false, 0u, 0.0f);
    TEST_ASSERT_TRUE(keyoff_glue_close_logs(&g));
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_SHUTDOWN_REQUEST_SHUTDOWN_REASON_KEY_OFF_CHOICE, last_req.shutdown_reason);
    run(KEYOFF_TIMEOUT_MS, 100u, false, 0u, 0.0f);
    TEST_ASSERT_FALSE(power_io_host_hold());
}

static void test_valid_idle_engine_speed_with_an_unreadable_sense_never_halts_the_pi(void)
{
    /* key on, engine off, pin unconfigured (UNKNOWN): the ECU answers 0 rpm for 10 minutes */
    run(600000u, 100u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE(power_io_host_hold());
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(&g));
    TEST_ASSERT_EQUAL_UINT8(REQ_NONE, last_req.shutdown_request);
}

static void test_a_latched_tester_with_an_unreadable_sense_never_halts_the_pi(void)
{
    /* riding with the vehicle port latched: the engine speed turns STALE but the engine runs */
    run(1000u, 100u, true, 4000u, 13.5f);
    tester_latched = true;
    run(600000u, 100u, false, 0u, 0.0f);
    TEST_ASSERT_TRUE(power_io_host_hold());
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(&g));
}

static void test_a_key_cycle_before_halting_returns_to_running(void)
{
    start_key_off();
    power_io_host_set_kl15(HAL_KL15_ON);
    run(1000u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_FALSE(keyoff_glue_close_logs(&g));
    TEST_ASSERT_TRUE(power_io_host_hold());
    run(300u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_EQUAL_UINT8(REQ_NONE, last_req.shutdown_request);
}

static void test_request_frames_keep_their_cycle(void)
{
    start_key_off();
    const uint32_t before = req_frames;
    run(1000u, 10u, true, 0u, 13.5f);
    TEST_ASSERT_TRUE((req_frames - before) >= 9u && (req_frames - before) <= 11u);
    TEST_ASSERT_TRUE((timebase_now_ms() - last_req_ms) <= PLATFORM_SHUTDOWN_REQUEST_CYCLE_TIME_MS + 10u);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_open_asserts_hold_and_registers_0x122_on_the_platform_bus);
    RUN_TEST(test_open_after_the_filters_are_sealed_is_refused_but_hold_stays_bounded);
    RUN_TEST(test_a_glue_that_never_opened_does_nothing);
    RUN_TEST(test_valid_idle_engine_speed_with_an_unreadable_sense_never_halts_the_pi);
    RUN_TEST(test_a_latched_tester_with_an_unreadable_sense_never_halts_the_pi);
    RUN_TEST(test_request_none_goes_out_every_cycle_while_running);
    RUN_TEST(test_key_off_sends_a_request_and_ready_to_cut_releases_hold);
    RUN_TEST(test_ack_for_another_request_id_is_ignored);
    RUN_TEST(test_ack_with_a_wrong_dlc_is_ignored);
    RUN_TEST(test_a_stale_ack_is_not_fresh_after_three_cycles);
    RUN_TEST(test_without_an_ack_the_supply_is_cut_at_the_timeout);
    RUN_TEST(test_stale_engine_speed_stops_vetoing_the_key_off);
    RUN_TEST(test_unreadable_sense_is_bounded_by_the_software_timer);
    RUN_TEST(test_a_key_cycle_before_halting_returns_to_running);
    RUN_TEST(test_request_frames_keep_their_cycle);
    return UNITY_END();
}
