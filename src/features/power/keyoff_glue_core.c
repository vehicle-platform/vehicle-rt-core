#include "features/power/keyoff_glue_core.h"

#include <string.h>

#define MV_PER_V 1000.0f
#define BATTERY_MAX_V 65.0f

void keyoff_ack_init(keyoff_ack_t* ack)
{
    if (ack == NULL) {
        return;
    }
    (void)memset(ack, 0, sizeof *ack);
}

bool keyoff_ack_rx(keyoff_ack_t* ack, const uint8_t* data, uint8_t dlc, uint32_t now_ms)
{
    struct platform_shutdown_ack_t msg;
    bool stored = false;
    if ((ack != NULL) && (data != NULL) &&
        (platform_shutdown_ack_unpack_checked(&msg, data, dlc) == 0)) {
        /* the reserved state value is read as NONE, so it never reads as an acknowledgement */
        const bool defined = (msg.shutdown_ack_state ==
                              (uint8_t)PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_HALTING_CHOICE) ||
                             (msg.shutdown_ack_state ==
                              (uint8_t)PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_READY_TO_CUT_CHOICE);
        ack->state = defined ? msg.shutdown_ack_state
                             : (uint8_t)PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_NONE_CHOICE;
        ack->id = msg.shutdown_ack_id;
        ack->rx_ms = now_ms;
        ack->have = true;
        stored = true;
    }
    return stored;
}

bool keyoff_ack_fresh(const keyoff_ack_t* ack, uint32_t now_ms)
{
    return (ack != NULL) && ack->have && ((now_ms - ack->rx_ms) <= KEYOFF_ACK_TIMEOUT_MS);
}

void keyoff_bound_init(keyoff_bound_t* b)
{
    if (b == NULL) {
        return;
    }
    b->active = false;
    b->since_ms = 0u;
}

static uint16_t battery_mv(const vehicle_signal_sample_t* s, bool* valid)
{
    uint16_t mv = 0u;
    *valid = false;
    if ((s != NULL) && (s->state == VEHICLE_SIGNAL_VALID) && (s->physical >= 0.0f) &&
        (s->physical <= BATTERY_MAX_V)) {
        const float scaled = (s->physical * MV_PER_V) + 0.5f;
        mv = (uint16_t)scaled;
        *valid = true;
    }
    return mv;
}

/* True once the sense has been unreadable with the engine not running for the bound. */
static bool kl15_bound_expired(keyoff_bound_t* b, bool unreadable, uint32_t now_ms)
{
    bool expired = false;
    if (unreadable) {
        if (!b->active) {
            b->active = true;
            b->since_ms = now_ms;
        }
        expired = (now_ms - b->since_ms) >= KEYOFF_KL15_INVALID_MAX_MS;
    } else {
        b->active = false;
    }
    return expired;
}

void keyoff_glue_inputs(keyoff_in_t* in, keyoff_bound_t* bound, hal_kl15_t kl15,
                        const vehicle_signal_sample_t* engine_speed,
                        const vehicle_signal_sample_t* battery, const keyoff_ack_t* ack,
                        bool ecu_silent, uint32_t now_ms)
{
    if ((in == NULL) || (bound == NULL)) {
        return;
    }
    const bool speed_valid = (engine_speed != NULL) && (engine_speed->state == VEHICLE_SIGNAL_VALID);
    in->engine_running = speed_valid && (engine_speed->raw != 0u);
    in->engine_stopped = speed_valid && (engine_speed->raw == 0u);
    in->battery_mv = battery_mv(battery, &in->battery_valid);
    in->kl15_valid = (kl15 != HAL_KL15_UNKNOWN);
    in->kl15_on = (kl15 == HAL_KL15_ON);
    /* Only a silent ECU proves the key is off: any VALID engine speed (0 rpm too) means the ECU is
     * powered, and a latched or stopped tester cannot tell silence from a broken link. */
    if (kl15_bound_expired(bound, !in->kl15_valid && !speed_valid && ecu_silent, now_ms)) {
        in->kl15_valid = true; /* bounded HOLD: an unreadable sense counts as key off */
        in->kl15_on = false;
    }
    const bool fresh = keyoff_ack_fresh(ack, now_ms);
    in->ack_fresh = fresh;
    in->ack_state = fresh ? ack->state : 0u;
    in->ack_id = fresh ? ack->id : 0u;
}

bool keyoff_request_frame(const keyoff_out_t* out, uint8_t data[PLATFORM_SHUTDOWN_REQUEST_LENGTH])
{
    struct platform_shutdown_request_t msg;
    bool built = false;
    if ((out != NULL) && (data != NULL)) {
        (void)memset(&msg, 0, sizeof msg);
        msg.shutdown_request = out->request;
        msg.shutdown_reason = out->reason;
        msg.shutdown_request_id = out->request_id;
        msg.shutdown_deadline = out->deadline_s;
        (void)memset(data, 0, PLATFORM_SHUTDOWN_REQUEST_LENGTH);
        built = platform_shutdown_request_pack_checked(data, &msg, PLATFORM_SHUTDOWN_REQUEST_LENGTH) ==
                (int)PLATFORM_SHUTDOWN_REQUEST_LENGTH;
    }
    return built;
}
