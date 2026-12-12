/*
 * L0 tests for the portable body of the H7 supervised tasks (app/rt_app, T13c slice 1): the
 * boot order, the comms step with its single key-off glue call every 100 ms, the EKF step,
 * the alive counters under the real watchdog supervision (services/wdg_sup) and the
 * vehicle-bus tester kept off while the reset-loop latch is set. Host CAN ports on in-process
 * buses, the host IMU and power pins, a manual clock.
 */
#include "app/rt_app.h"
#include "app/host/sim_ecu.h"
#include "keyoff_peer.h"
#include "features/derived/derived.h"
#include "hal/host/can_port_host.h"
#include "hal/host/hal_time_host.h"
#include "hal/host/imu_host.h"
#include "hal/host/power_io_host.h"
#include "hal/host/vbus.h"
#include "platform.h"
#include "platform_uds.h"
#include "services/alive.h"
#include "services/derived_inputs.h"
#include "services/log.h"
#include "services/reset_status.h"
#include "services/wdg_sup.h"
#include "services/timebase.h"

#include <string.h>
#include <unity.h>

#define START_MS 1000u
#define EKF_CYCLE_MS PLATFORM_EKF_LEAN_CYCLE_TIME_MS

static vbus_t bus_v;
static vbus_t bus_p;
static uint8_t node_vehicle;
static uint8_t node_vspy;
static uint8_t node_platform;
static uint8_t node_pspy;
static sim_ecu_t ecu;

typedef struct {
    uint32_t vehicle_frames; /* anything rt-core put on the vehicle bus */
    uint32_t shutdown_requests; /* 0x121 on the platform bus */
    uint32_t heartbeats;     /* 0x081 on the platform bus */
    uint32_t shutdown_active; /* 0x121 frames asking for a shutdown */
} seen_t;

void setUp(void)
{
    hal_time_host_use_manual(START_MS);
    power_io_host_reset();
    imu_host_reset();
    vbus_init(&bus_v);
    vbus_init(&bus_p);
    TEST_ASSERT_TRUE(vbus_attach(&bus_v, &node_vehicle));
    TEST_ASSERT_TRUE(vbus_attach(&bus_v, &node_vspy));
    TEST_ASSERT_TRUE(vbus_attach(&bus_p, &node_platform));
    TEST_ASSERT_TRUE(vbus_attach(&bus_p, &node_pspy));
    TEST_ASSERT_TRUE(can_port_host_bind_vbus(CAN_PORT_VEHICLE, &bus_v, node_vehicle));
    TEST_ASSERT_TRUE(can_port_host_bind_vbus(CAN_PORT_PLATFORM, &bus_p, node_platform));
    TEST_ASSERT_TRUE(sim_ecu_init(&ecu, &bus_v));
    ecu.require_session = true;
}

void tearDown(void)
{
    can_port_host_unbind_all();
    hal_time_host_use_monotonic();
}

static void feed_imu(void)
{
    for (uint32_t i = 0u; i < 16u; i++) {
        const int16_t noise = ((i % 2u) == 0u) ? -1 : 1;
        const hal_imu_sample_t s = {{noise, noise, (int16_t)(8 + noise)}};
        (void)imu_host_push(&s);
    }
}

/* ms of 1 ms comms passes; the EKF task runs every EKF cycle (higher priority: first). */
static seen_t run(uint32_t ms, bool ekf_runs, bool imu_feeds)
{
    seen_t seen;
    memset(&seen, 0, sizeof seen);
    for (uint32_t i = 0u; i < ms; i++) {
        const uint32_t now = timebase_now_ms();
        sim_ecu_step(&ecu, now);
        if (ekf_runs && ((now % EKF_CYCLE_MS) == 0u)) {
            if (imu_feeds) {
                feed_imu();
            }
            rt_app_ekf_step(now);
        }
        rt_app_comms_step();
        can_frame_t got;
        while (vbus_recv(&bus_v, node_vspy, &got) == CAN_PORT_OK) {
            seen.vehicle_frames++;
        }
        while (vbus_recv(&bus_p, node_pspy, &got) == CAN_PORT_OK) {
            if (got.id == PLATFORM_SHUTDOWN_REQUEST_FRAME_ID) {
                seen.shutdown_requests++;
                struct platform_shutdown_request_t r;
                keyoff_peer_decode_request(got.data, &r);
                if (r.shutdown_request != PLATFORM_SHUTDOWN_REQUEST_SHUTDOWN_REQUEST_NONE_CHOICE) {
                    seen.shutdown_active++;
                }
            } else if (got.id == PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID) {
                seen.heartbeats++;
            } else {
                /* other platform traffic */
            }
        }
        hal_time_host_advance(1u);
    }
    return seen;
}

static void test_boot_opens_everything_and_the_tester(void)
{
    TEST_ASSERT_TRUE(rt_app_boot(false));
    const rt_app_status_t* st = rt_app_status();
    TEST_ASSERT_TRUE(st->booted);
    TEST_ASSERT_TRUE(st->filters_ok);
    TEST_ASSERT_TRUE(st->tester_open);
    TEST_ASSERT_FALSE(st->tester_inhibited);
    TEST_ASSERT_TRUE(st->keyoff_rx_ok);
}

static void test_the_tester_talks_on_the_vehicle_bus_when_not_inhibited(void)
{
    TEST_ASSERT_TRUE(rt_app_boot(false));
    const seen_t s = run(1000u, true, true);
    TEST_ASSERT_GREATER_THAN_UINT32(0u, s.vehicle_frames);
}

static void test_REQ_RESET_LOOP_LATCH_tester_stays_off_while_the_latch_holds(void)
{
    TEST_ASSERT_TRUE(rt_app_boot(true));
    const rt_app_status_t* st = rt_app_status();
    TEST_ASSERT_TRUE(st->booted);
    TEST_ASSERT_TRUE(st->tester_inhibited);
    TEST_ASSERT_FALSE(st->tester_open);
    /* The whole boot: nothing is ever sent on the vehicle bus, in every phase of the run
     * (65 s: past the 60 s point where the glue's KL15 bound would count). */
    const seen_t s = run(65000u, true, true);
    TEST_ASSERT_EQUAL_UINT32(0u, s.vehicle_frames);
    /* the rest of the node keeps running: heartbeat and the key-off request cycle */
    TEST_ASSERT_GREATER_THAN_UINT32(10u, s.heartbeats);
    TEST_ASSERT_GREATER_THAN_UINT32(600u, s.shutdown_requests);
    /* KL15 unknown for 65 s with the tester closed: the ECU is not provably silent, so the 60 s
     * software bound never counts and no sequence starts (safety review MAJOR-1). */
    TEST_ASSERT_EQUAL_UINT32(0u, s.shutdown_active);
}

/* DID 0xFD04: the image writes the reset record before rt_app_boot(), which must not clear it. */
static void test_the_boot_keeps_the_reset_record(void)
{
    const reset_status_t status = {RESET_CAUSE_IWDG, RESET_FAULT_NONE, 3u, true, true};
    uint8_t rec[PLATFORM_UDS_DID_RESET_STATUS_LENGTH] = {0u};
    reset_status_set(&status);
    TEST_ASSERT_TRUE(rt_app_boot(true));
    TEST_ASSERT_TRUE(reset_status_read(rec, (uint16_t)sizeof rec));
    TEST_ASSERT_BITS_HIGH(PLATFORM_UDS_RESET_STATUS_RECORD_VALID_MASK,
                          rec[PLATFORM_UDS_RESET_STATUS_RECORD_VALID_BYTE]);
    reset_status_init();
}

static void test_the_keyoff_glue_steps_every_100_ms_not_every_pass(void)
{
    TEST_ASSERT_TRUE(rt_app_boot(true));
    /* 1050 ms of 1 ms passes: the request cycle (100 ms) shows 10 or 11 frames. A glue that
     * stepped every pass would still send at 100 ms, so also check the glue is paced by the
     * HOLD write count: the host fake counts every hal_power_set_hold() call. */
    const uint32_t holds0 = power_io_host_hold_writes();
    const seen_t s = run(1050u, true, true);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(10u, s.shutdown_requests);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(11u, s.shutdown_requests);
    const uint32_t holds = power_io_host_hold_writes() - holds0;
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(10u, holds);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(11u, holds);
}

static void test_the_alive_counters_move_and_the_supervision_reads_alive(void)
{
    TEST_ASSERT_TRUE(rt_app_boot(true));
    wdg_sup_t sup;
    wdg_sup_init(&sup, 2u);
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_ekf_alive(), RT_APP_EKF_WDG_WINDOW_MS));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_comms_alive(), RT_APP_COMMS_WDG_WINDOW_MS));
    wdg_sup_close(&sup);
    /* First cycle: one EKF step and one comms pass make both alive at once (README follow-up:
     * far below 400 ms). */
    feed_imu();
    rt_app_ekf_step(timebase_now_ms());
    rt_app_comms_step();
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, timebase_now_ms()));
    for (uint32_t t = 0u; t < 1000u; t += 100u) {
        (void)run(100u, true, true);
        TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, timebase_now_ms()));
    }
}

static void test_a_stalled_ekf_task_withholds_the_refresh(void)
{
    TEST_ASSERT_TRUE(rt_app_boot(true));
    wdg_sup_t sup;
    wdg_sup_init(&sup, 2u);
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_ekf_alive(), RT_APP_EKF_WDG_WINDOW_MS));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_comms_alive(), RT_APP_COMMS_WDG_WINDOW_MS));
    wdg_sup_close(&sup);
    (void)run(200u, true, true);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, timebase_now_ms()));
    (void)run(RT_APP_EKF_WDG_WINDOW_MS + 50u, false, false); /* the EKF task stops */
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, timebase_now_ms()));
    TEST_ASSERT_EQUAL_UINT32(1u, wdg_sup_stalled_mask(&sup)); /* slot 0: the EKF */
}

static void test_a_stalled_comms_task_withholds_the_refresh(void)
{
    TEST_ASSERT_TRUE(rt_app_boot(true));
    wdg_sup_t sup;
    wdg_sup_init(&sup, 2u);
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_ekf_alive(), RT_APP_EKF_WDG_WINDOW_MS));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_comms_alive(), RT_APP_COMMS_WDG_WINDOW_MS));
    wdg_sup_close(&sup);
    (void)run(200u, true, true);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, timebase_now_ms()));
    for (uint32_t i = 0u; i < RT_APP_COMMS_WDG_WINDOW_MS + 50u; i++) { /* only the EKF runs */
        if ((i % EKF_CYCLE_MS) == 0u) {
            feed_imu();
            rt_app_ekf_step(timebase_now_ms());
        }
        hal_time_host_advance(1u);
    }
    TEST_ASSERT_FALSE(wdg_sup_all_alive(&sup, timebase_now_ms()));
    TEST_ASSERT_EQUAL_UINT32(2u, wdg_sup_stalled_mask(&sup)); /* slot 1: comms */
}

static void test_a_missing_imu_does_not_stall_the_ekf_task(void)
{
    /* The H7 IMU port is not wired yet (hal/imu.h stub reports ERR): the EKF task still
     * completes its cycles (INVALID outputs), so the supervision stays alive and the safety
     * node falls back to its own IMU (D-042). */
    TEST_ASSERT_TRUE(rt_app_boot(true));
    imu_host_set_error(true);
    const uint32_t before = alive_count(rt_app_ekf_alive());
    (void)run(1000u, true, false);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(before + 40u, alive_count(rt_app_ekf_alive()));
}

static uint32_t valid_derived_signals(void)
{
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < VEHICLE_CL250_DERIVED_COUNT; i++) {
        derived_out_t o;
        if (derived_get(i, &o) && (o.status == DERIVED_VALID)) {
            n++;
        }
    }
    return n;
}

static void test_the_boot_opens_the_derived_hand_over(void)
{
    /* The H7 derived task (rt_tasks.c): derived_init() at boot, derived_step() every 10 ms. The
     * boot must have initialised the hand-over, or every comms pass only counts a skip. */
    TEST_ASSERT_TRUE(rt_app_boot(false));
    const uint32_t skipped = derived_inputs_skipped_count();
    derived_init();
    TEST_ASSERT_EQUAL_UINT32(0u, valid_derived_signals());
    for (uint32_t t = 0u; t < 5000u; t += 10u) {
        (void)run(10u, true, true);
        derived_step(timebase_now_ms());
    }
    TEST_ASSERT_EQUAL_UINT32(skipped, derived_inputs_skipped_count());
    TEST_ASSERT_GREATER_THAN_UINT32(0u, valid_derived_signals());
}

/* 5 s of passes with a derived step every 10 ms; preempted: the step's time was read before the
 * 10 passes ran, as when the comms task preempts derivedTask between its clock read and its
 * snapshot read (the samples are then stamped after the step's own "now"). */
static uint32_t valid_after_5_s(bool preempted)
{
    TEST_ASSERT_TRUE(rt_app_boot(false));
    derived_init();
    for (uint32_t t = 0u; t < 5000u; t += 10u) {
        const uint32_t before = timebase_now_ms();
        (void)run(10u, true, true);
        derived_step(preempted ? before : timebase_now_ms());
    }
    return valid_derived_signals();
}

static void test_samples_newer_than_the_derived_step_are_not_stale(void)
{
    const uint32_t in_order = valid_after_5_s(false);
    tearDown(); /* a fresh clock, buses and ECU for the second run */
    setUp();
    TEST_ASSERT_GREATER_THAN_UINT32(0u, in_order);
    TEST_ASSERT_EQUAL_UINT32(in_order, valid_after_5_s(true));
}

static void test_a_derived_task_that_never_runs_disturbs_nothing(void)
{
    /* QM (D-070 item 5): the task is not supervised and nothing waits for it. Without one
     * derived_step() the safety-frame work and the supervision are unchanged. */
    TEST_ASSERT_TRUE(rt_app_boot(false));
    wdg_sup_t sup;
    wdg_sup_init(&sup, 2u);
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_ekf_alive(), RT_APP_EKF_WDG_WINDOW_MS));
    TEST_ASSERT_TRUE(wdg_sup_register(&sup, rt_app_comms_alive(), RT_APP_COMMS_WDG_WINDOW_MS));
    wdg_sup_close(&sup);
    const seen_t s = run(2000u, true, true);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(19u, s.heartbeats);
    TEST_ASSERT_TRUE(wdg_sup_all_alive(&sup, timebase_now_ms()));
    TEST_ASSERT_FALSE(derived_inputs_producer_fault());
}

/* D-138 item 2, D-154: the key-off sequence closes the ride log, a real key cycle opens a new session. */
static void test_REQ_LOG_CLOSE_the_key_off_closes_the_log_and_a_key_cycle_reopens_it(void)
{
    static log_slot_t ring[2];
    TEST_ASSERT_TRUE(rt_app_boot(true));
    TEST_ASSERT_TRUE(log_init(ring, 2u, "test"));
    power_io_host_set_kl15(HAL_KL15_ON);
    (void)run(1000u, true, true);
    TEST_ASSERT_EQUAL_INT(LOG_OPEN, log_producer_step(timebase_now_ms()));
    power_io_host_set_kl15(HAL_KL15_OFF);
    const seen_t off = run(1000u, true, true);
    TEST_ASSERT_GREATER_THAN_UINT32(0u, off.shutdown_active);
    TEST_ASSERT_EQUAL_INT(LOG_CLOSING, log_producer_step(timebase_now_ms()));
    log_producer_finish();
    power_io_host_set_kl15(HAL_KL15_ON);
    (void)run(1000u, true, true);
    TEST_ASSERT_EQUAL_INT(LOG_OPEN, log_producer_step(timebase_now_ms()));
    (void)log_init(NULL, 0u, NULL); /* off again for the other tests */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_boot_opens_everything_and_the_tester);
    RUN_TEST(test_the_tester_talks_on_the_vehicle_bus_when_not_inhibited);
    RUN_TEST(test_REQ_RESET_LOOP_LATCH_tester_stays_off_while_the_latch_holds);
    RUN_TEST(test_the_boot_keeps_the_reset_record);
    RUN_TEST(test_the_keyoff_glue_steps_every_100_ms_not_every_pass);
    RUN_TEST(test_REQ_LOG_CLOSE_the_key_off_closes_the_log_and_a_key_cycle_reopens_it);
    RUN_TEST(test_the_alive_counters_move_and_the_supervision_reads_alive);
    RUN_TEST(test_a_stalled_ekf_task_withholds_the_refresh);
    RUN_TEST(test_a_stalled_comms_task_withholds_the_refresh);
    RUN_TEST(test_a_missing_imu_does_not_stall_the_ekf_task);
    RUN_TEST(test_the_boot_opens_the_derived_hand_over);
    RUN_TEST(test_samples_newer_than_the_derived_step_are_not_stale);
    RUN_TEST(test_a_derived_task_that_never_runs_disturbs_nothing);
    return UNITY_END();
}
