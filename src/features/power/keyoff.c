#include "features/power/keyoff.h"

#include "services/can_if.h"
#include "services/diag.h"
#include "platform_uds.h"
#include "services/power_io.h"
#include "services/timebase.h"
#include "services/vehicle_signals.h"
#include "vehicle_cl250.h"

#include <stddef.h>
#include <string.h>

_Static_assert(PLATFORM_SHUTDOWN_REQUEST_CYCLE_TIME_MS > 0u, "a zero cycle time would send every pass");

static void keyoff_on_rx(void* ctx, const can_frame_t* frame)
{
    // cppcheck-suppress misra-c2012-11.5 ; DEV-003: ctx is the glue this file registered
    keyoff_glue_t* const g = (keyoff_glue_t*)ctx;
    if ((g != NULL) && (frame != NULL)) {
        (void)keyoff_ack_rx(&g->ack, frame->data, frame->dlc, timebase_now_ms());
    }
}

static void send_request(keyoff_glue_t* g, uint32_t now)
{
    uint8_t data[PLATFORM_SHUTDOWN_REQUEST_LENGTH];
    const bool built = keyoff_request_frame(&g->out, data);
    can_port_status_t st = CAN_PORT_ERR_ARG;
    if (com_send(PLATFORM_SHUTDOWN_REQUEST_FRAME_ID, PLATFORM_SHUTDOWN_REQUEST_IS_EXTENDED != 0,
                 built ? data : NULL, (uint8_t)PLATFORM_SHUTDOWN_REQUEST_LENGTH, &g->stats, &st)) {
        com_cycle_done(&g->cycle, now, PLATFORM_SHUTDOWN_REQUEST_CYCLE_TIME_MS);
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the host program and the H7 setup
bool keyoff_glue_open(keyoff_glue_t* g)
{
    if (g == NULL) {
        return false;
    }
    (void)memset(g, 0, sizeof *g);
    keyoff_init(&g->core);
    keyoff_ack_init(&g->ack);
    keyoff_bound_init(&g->bound);
    power_io_set_hold(true); /* fail-safe: the supply stays on until a bounded sequence ends */
    /* The core is bounded by its own timeout without the receiver, so a refused registration
     * still steps (acknowledgements are then never fresh) and HOLD is still released. */
    g->active = true;
    g->opened = (can_if_register_rx(CAN_PORT_PLATFORM, PLATFORM_SHUTDOWN_ACK_FRAME_ID,
                                    PLATFORM_SHUTDOWN_ACK_IS_EXTENDED != 0, keyoff_on_rx,
                                    g) == CAN_IF_OK);
    return g->opened;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the host program and the H7 comms task
void keyoff_glue_step(keyoff_glue_t* g)
{
    if ((g == NULL) || !g->active) {
        return;
    }
    const uint32_t now = timebase_now_ms();
    vehicle_signal_sample_t speed;
    vehicle_signal_sample_t battery;
    (void)memset(&speed, 0, sizeof speed); /* NONE: neither running nor stopped */
    (void)memset(&battery, 0, sizeof battery);
    (void)vehicle_signals_get((uint32_t)VEHICLE_CL250_IDX_ENGINE_SPEED, now, &speed);
    (void)vehicle_signals_get((uint32_t)VEHICLE_CL250_IDX_BATTERY_VOLTAGE, now, &battery);

    const diag_vehicle_tester_t tester = diag_vehicle_tester(now);
    const bool ecu_silent = !tester.latched && !tester.ecu_present &&
                            (tester.fault != (uint8_t)PLATFORM_UDS_VEHICLE_TESTER_STATUS_FAULT_NOT_RUNNING);
    keyoff_in_t in;
    keyoff_glue_inputs(&in, &g->bound, power_io_kl15(), &speed, &battery, &g->ack, ecu_silent, now);
    keyoff_step(&g->core, &in, now, &g->out);
    power_io_set_hold(g->out.hold);
    if (com_cycle_due(&g->cycle, now)) {
        send_request(g, now);
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: the log writer (T13c) and the tests
bool keyoff_glue_close_logs(const keyoff_glue_t* g)
{
    return (g != NULL) && g->active && g->out.close_logs;
}
