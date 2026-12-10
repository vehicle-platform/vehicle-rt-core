#ifndef FEATURES_POWER_KEYOFF_H
#define FEATURES_POWER_KEYOFF_H

/*
 * Key-off glue (D-138, T13b slice 3): feeds keyoff_core from the KL15 sense (services/power_io),
 * the EngineSpeed and BatteryVoltage samples (services/vehicle_signals) and the Pi 5's
 * ShutdownAck 0x122 (received on the platform bus), applies the HOLD pin, and sends
 * ShutdownRequest 0x121 every 100 ms (QM, no E2E) through services/com.
 *
 * The comms task calls keyoff_glue_step() once per pass after comms_pass() (it is not in
 * comms_pass(): no logs exist yet, and the H7 task does not exist until T13c). open before
 * comms_apply_filters(). HOLD is asserted by open and never released before a bounded
 * sequence ends: a module that is not open or not stepped leaves it asserted. Main loop only.
 */

#include "features/power/keyoff_core.h"
#include "features/power/keyoff_glue_core.h"
#include "services/com.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    keyoff_t core;
    keyoff_ack_t ack;
    keyoff_bound_t bound;
    keyoff_out_t out;
    com_cycle_t cycle;
    com_msg_stats_t stats;
    bool opened; /* the 0x122 receiver is registered */
    bool active; /* open ran: steps even if the receiver was refused (HOLD stays bounded) */
} keyoff_glue_t;

/* Resets g, asserts HOLD and registers the 0x122 receiver on the platform port. False if can_if
 * refused the receiver: the glue still steps and the bounded timeout still releases HOLD, but
 * no acknowledgement is ever seen (the setup code must report it). */
bool keyoff_glue_open(keyoff_glue_t* g);

/* One pass: inputs, keyoff_core, HOLD, and 0x121 when its cycle is due. Nothing before open. */
void keyoff_glue_step(keyoff_glue_t* g);

/* The sequence has started: the log writer must close its files (none exists yet, T13c+). */
bool keyoff_glue_close_logs(const keyoff_glue_t* g);

#ifdef __cplusplus
}
#endif

#endif /* FEATURES_POWER_KEYOFF_H */
