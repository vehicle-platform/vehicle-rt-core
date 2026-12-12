#include "features/derived/derived_log.h"

#include "services/log.h"
#include "services/vehicle_signals.h"
#include "vehicle_cl250.h"

#include <stddef.h>

typedef struct {
    uint32_t stamp_ms;
    uint8_t state;
} did_mark_t;

typedef struct {
    uint32_t seq;
    derived_status_t status;
    derived_flag_t flag;
} derived_mark_t;

/* Derived task only. The marks inside the functions below are what the open session already has; they
 * are not read while fresh_session is true. */
static bool fresh_session; /* nothing of the current state is in the log yet */
static uint32_t logged_closed;

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by derived_init() (derived.c, own scan unit)
void derived_log_init(void)
{
    fresh_session = true;
    logged_closed = 0u; /* a new core has closed no ride */
}

static void log_dids(const derived_inputs_record_t* in)
{
    static did_mark_t did_mark[VEHICLE_CL250_DID_COUNT];
    for (uint32_t i = 0u; i < VEHICLE_CL250_DID_COUNT; i++) {
        const derived_input_entry_t* const e = &in->did[i];
        const bool changed = fresh_session || (e->stamp_ms != did_mark[i].stamp_ms) || (e->state != did_mark[i].state);
        if (changed) {
            if (e->state != (uint8_t)VEHICLE_SIGNAL_NONE) {
                (void)log_put_did(vehicle_cl250_dids[i].did, e->state, e->value, e->stamp_ms);
            }
            did_mark[i].stamp_ms = e->stamp_ms;
            did_mark[i].state = e->state;
        }
    }
}

static void log_class_a(const derived_core_t* c)
{
    static derived_mark_t derived_mark[VEHICLE_CL250_DERIVED_COUNT];
    for (uint32_t i = 0u; i < (uint32_t)VEHICLE_CL250_DERIVED_COUNT; i++) {
        const derived_out_t* const o = derived_core_out(c, i);
        if ((o != NULL) && (vehicle_cl250_derived[i].derived_class == VEHICLE_CL250_DERIVED_CLASS_LIVE) &&
            (o->status != DERIVED_NOT_COMPUTED)) {
            derived_mark_t* const m = &derived_mark[i];
            const bool verdict = fresh_session || (o->status != m->status) || (o->flag != m->flag);
            if (verdict || ((o->status == DERIVED_VALID) && (o->seq != m->seq))) {
                (void)log_put_derived((uint16_t)i, (uint8_t)o->status, (uint8_t)o->flag, o->value, o->stamp_ms);
            }
            m->seq = o->seq;
            m->status = o->status;
            m->flag = o->flag;
        }
    }
}

static void log_epoch(const derived_inputs_record_t* in, uint32_t now_ms)
{
    static uint16_t epoch_counter;
    static uint8_t epoch_open;
    if (fresh_session || (in->epoch_counter != epoch_counter) || (in->epoch_open != epoch_open)) {
        (void)log_put_epoch(in->epoch_counter, in->epoch_open != 0u, now_ms);
        epoch_counter = in->epoch_counter;
        epoch_open = in->epoch_open;
    }
}

static void log_ride(const derived_core_t* c, derived_ride_which_t which, uint32_t now_ms)
{
    for (uint32_t i = 0u; i < (uint32_t)VEHICLE_CL250_DERIVED_COUNT; i++) {
        derived_out_t o;
        if (derived_core_ride_out(c, which, i, &o) && (o.status != DERIVED_NOT_COMPUTED) && (o.status != DERIVED_NO_DATA)) {
            (void)log_put_ride((uint16_t)i, which == DERIVED_RIDE_PREVIOUS, (uint8_t)o.status, (uint8_t)o.flag, o.value,
                               now_ms);
        }
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by derived_step() (derived.c, own scan unit)
void derived_log_step(const derived_core_t* c, const derived_inputs_record_t* in, uint32_t now_ms)
{
    const log_phase_t phase = log_producer_step(now_ms);
    if ((phase == LOG_OPEN) || (phase == LOG_CLOSING)) {
        log_epoch(in, now_ms);
        log_dids(in);
        log_class_a(c);
        fresh_session = false;
        if (c->ride.closed_count != logged_closed) {
            log_ride(c, DERIVED_RIDE_PREVIOUS, now_ms);
            logged_closed = c->ride.closed_count;
        }
        if (phase == LOG_CLOSING) {
            log_ride(c, DERIVED_RIDE_CURRENT, now_ms);
            log_producer_finish();
            fresh_session = true; /* the next session starts with the full state */
        }
    }
}
