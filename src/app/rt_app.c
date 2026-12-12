#include "app/rt_app.h"

#include "app/comms.h"
#include "features/cornering/lean.h"
#include "features/cornering/lean_tx.h"
#include "features/heartbeat/heartbeat.h"
#include "features/power/keyoff.h"
#include "features/safety_hb/safety_hb.h"
#include "features/uds/uds_client.h"
#include "features/uds/uds_server.h"
#include "features/vehicle_republish/vehicle_republish.h"
#include "platform.h"
#include "services/can_if.h"
#include "services/derived_inputs.h"
#include "services/diag.h"
#include "services/log.h"
#include "services/ride_records.h"
#include "services/timebase.h"
#include "services/vehicle_signals.h"

#include <string.h>

/* The watchdog windows must cover a late cycle of their task (a window below that would reset a healthy
 * node), and the key-off pacing cannot be faster than the comms period. */
_Static_assert(RT_APP_EKF_WDG_WINDOW_MS >= (2u * PLATFORM_EKF_LEAN_CYCLE_TIME_MS),
               "the EKF watchdog window must cover a late cycle");
_Static_assert(RT_APP_COMMS_WDG_WINDOW_MS >= (10u * RT_APP_COMMS_PERIOD_MS),
               "the comms watchdog window must cover a late pass");
_Static_assert(RT_APP_KEYOFF_PERIOD_MS >= RT_APP_COMMS_PERIOD_MS,
               "the key-off glue cannot be paced faster than the comms task runs");

/* Static storage only (invariant 5). Zero-initialised .bss; rt_app_boot() resets every object. */
static uds_client_t client;
static uds_server_t server;
static vehicle_republish_t republisher;
static heartbeat_t heartbeat;
static safety_hb_t safety_hb;
static comms_ekf_t ekf;
static lean_link_t lean_link;
static lean_ekf_t lean_ekf;
static lean_tx_t lean_tx;
static keyoff_glue_t keyoff;
static alive_counter_t comms_alive;
static rt_app_status_t status;
static uint32_t keyoff_last_ms;
static bool keyoff_started;

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 task setup (cubemx/User/rt_tasks.c) and the tests
bool rt_app_boot(bool tester_inhibited)
{
    (void)memset(&status, 0, sizeof status);
    (void)memset(&client, 0, sizeof client);
    (void)memset(&server, 0, sizeof server);
    (void)memset(&lean_tx, 0, sizeof lean_tx);
    keyoff_started = false;
    keyoff_last_ms = 0u;
    alive_init(&comms_alive);
    status.tester_inhibited = tester_inhibited;

    can_if_init();
    diag_init(timebase_now_ms());
    vehicle_signals_init();
    /* The vehicle-bus tester stays closed while the reset-loop latch holds: uds_client_step()
     * does nothing on a client that is not open, so no frame is ever queued on the vehicle port. */
    if (!tester_inhibited) {
        status.tester_open = (uds_client_open(&client) == ISOTP_OK);
    }
    bool ok = tester_inhibited || status.tester_open;
    ok = ok && (uds_server_open(&server) == ISOTP_OK);
    ok = ok && vehicle_republish_open(&republisher);
    comms_ekf_init(&ekf);
    ok = ok && heartbeat_open(&heartbeat);
    ok = ok && safety_hb_open(&safety_hb);
    /* EKF boot order (cornering README): link, EKF state, alive registration, 0x020. */
    lean_link_init(&lean_link);
    lean_ekf_init(&lean_ekf, &lean_link);
    ok = ok && comms_ekf_register(&ekf, lean_link_alive(&lean_link));
    ok = ok && comms_open_lean(&ekf, &lean_tx, &lean_link);
    /* HOLD is asserted by the open; a refused 0x122 receiver does not stop the glue (the
     * bounded timeout still ends HOLD), it only reads in the status. */
    status.keyoff_rx_ok = keyoff_glue_open(&keyoff);
    /* Both hand-overs with the derived task (D-070, D-098), before either task runs. */
    derived_inputs_init();
    ride_records_init();
    status.filters_ok = comms_apply_filters();
    status.booted = ok;
    return ok;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 task setup and the tests
const rt_app_status_t* rt_app_status(void)
{
    return &status;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 task setup and the tests
const alive_counter_t* rt_app_comms_alive(void)
{
    return &comms_alive;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 task setup and the tests
const alive_counter_t* rt_app_ekf_alive(void)
{
    return lean_link_alive(&lean_link);
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 comms task and the tests
void rt_app_comms_step(void)
{
    if (!status.booted) {
        return;
    }
    comms_pass(&client, &server, &republisher, &heartbeat, &ekf, &lean_tx, &safety_hb);
    /* The only call of the key-off glue step in the image (CI greps for a second one). */
    const uint32_t now = timebase_now_ms();
    if (!keyoff_started || timebase_expired(now, keyoff_last_ms, RT_APP_KEYOFF_PERIOD_MS)) {
        keyoff_glue_step(&keyoff);
        log_request_close(keyoff_glue_close_logs(&keyoff)); /* one atomic store, never waits */
        keyoff_last_ms = now;
        keyoff_started = true;
    }
    alive_bump(&comms_alive); /* last: only a complete pass counts */
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 EKF task and the tests
void rt_app_ekf_step(uint32_t now_ms)
{
    if (status.booted) {
        lean_ekf_step(&lean_ekf, now_ms);
    }
}
