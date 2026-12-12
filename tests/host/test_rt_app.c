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
#include "hal/host/can_port_host.h"
#include "hal/host/hal_time_host.h"
#include "hal/host/imu_host.h"
#include "hal/host/power_io_host.h"
#include "hal/host/vbus.h"
#include "platform.h"
#include "services/alive.h"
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

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_boot_opens_everything_and_the_tester);
    RUN_TEST(test_the_tester_talks_on_the_vehicle_bus_when_not_inhibited);
    RUN_TEST(test_REQ_RESET_LOOP_LATCH_tester_stays_off_while_the_latch_holds);
    RUN_TEST(test_the_keyoff_glue_steps_every_100_ms_not_every_pass);
    RUN_TEST(test_the_alive_counters_move_and_the_supervision_reads_alive);
    RUN_TEST(test_a_stalled_ekf_task_withholds_the_refresh);
    RUN_TEST(test_a_stalled_comms_task_withholds_the_refresh);
    RUN_TEST(test_a_missing_imu_does_not_stall_the_ekf_task);
    return UNITY_END();
}
