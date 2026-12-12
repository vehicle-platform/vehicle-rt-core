#ifndef FEATURES_DERIVED_DERIVED_LOG_H
#define FEATURES_DERIVED_DERIVED_LOG_H

/*
 * What the derived task writes to the ride log (D-070 item 4, D-154): the one producer of
 * services/log. Internal to features/derived (derived.c calls it at the end of its step).
 *
 *  - DID samples: one record per new sample or state change (the vehicle raw data, D-069 item 6).
 *  - Class-A signals: one record per VALID evaluation, and one per change to another status or flag
 *    (an invalid signal is not repeated at its rate).
 *  - Epoch changes (the ride boundary), and every class-B summary when a ride closes, or of the open
 *    ride when the log closes at key-off.
 * Each new log session starts with the full current state, so a file can be read alone.
 * While the log is off or closed it only checks the log's phase.
 */

#include "features/derived/derived_core.h"
#include "services/derived_inputs.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void derived_log_init(void);
void derived_log_step(const derived_core_t* c, const derived_inputs_record_t* in, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* FEATURES_DERIVED_DERIVED_LOG_H */
