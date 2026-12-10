#ifndef FEATURES_POWER_KEYOFF_GLUE_CORE_H
#define FEATURES_POWER_KEYOFF_GLUE_CORE_H

/*
 * Pure part of the key-off glue (D-138, T13b slice 3): building keyoff_core's inputs from the
 * pin level, the vehicle signals and the Pi 5 acknowledgement, the ShutdownRequest (0x121)
 * frame, and the software bound on HOLD on-time. No HAL, RTOS, CAN port or heap. Frame
 * layouts come from gen/ (platform.h); this file names no CAN literal.
 */

#include "features/power/keyoff_core.h"
#include "services/power_io.h"
#include "services/vehicle_signals.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ShutdownAck (0x122) has no E2E: a frame older than three cycles is not fresh (README item 4). */
#define KEYOFF_ACK_TIMEOUT_MS (3u * PLATFORM_SHUTDOWN_ACK_CYCLE_TIME_MS)

/* Software bound on HOLD on-time (README item 2): the KL15 sense unreadable for this long with
 * the ECU silent is treated as key off, so a stuck or unconfigured sense cannot hold
 * the supply forever. PROVISIONAL (T73). A stuck-on sense is not detectable in software: the
 * hardware cap (item 1/Board A) covers it. */
#define KEYOFF_KL15_INVALID_MAX_MS 60000u

/* The last acknowledgement that passed its checks. */
typedef struct {
    bool have;
    uint8_t state; /* PLATFORM_SHUTDOWN_ACK_SHUTDOWN_ACK_STATE_*_CHOICE; reserved reads as NONE */
    uint8_t id;
    uint32_t rx_ms;
} keyoff_ack_t;

/* How long the KL15 sense has been unreadable with the engine not running. */
typedef struct {
    bool active;
    uint32_t since_ms;
} keyoff_bound_t;

void keyoff_ack_init(keyoff_ack_t* ack);

/* A received 0x122: an exact-length frame whose signals decode through the generated
 * unpack_checked is stored with its receive time; anything else is ignored (it neither
 * refreshes nor clears the last acknowledgement). Returns true if stored. */
bool keyoff_ack_rx(keyoff_ack_t* ack, const uint8_t* data, uint8_t dlc, uint32_t now_ms);

/* True while a stored acknowledgement is at most KEYOFF_ACK_TIMEOUT_MS old (wrap-safe). */
bool keyoff_ack_fresh(const keyoff_ack_t* ack, uint32_t now_ms);

void keyoff_bound_init(keyoff_bound_t* b);

/* Fills in for keyoff_core. engine_speed: EngineSpeed DID sample; NONE/STALE/zero-state give
 * neither engine_running nor engine_stopped (README item 3). battery: BatteryVoltage DID
 * sample, valid only while VALID and in a plausible range. ecu_silent: the vehicle tester runs, is
 * not latched and reports the ECU absent (so its silence is real). The KL15 sense unreadable for
 * KEYOFF_KL15_INVALID_MAX_MS with no VALID engine speed (0 rpm is VALID: the ECU is powered) and
 * a silent ECU is presented as a valid, low KL15; a latched tester or a powered ECU never counts
 * (the hardware HOLD timer bounds those cases). */
void keyoff_glue_inputs(keyoff_in_t* in, keyoff_bound_t* bound, hal_kl15_t kl15,
                        const vehicle_signal_sample_t* engine_speed,
                        const vehicle_signal_sample_t* battery, const keyoff_ack_t* ack,
                        bool ecu_silent, uint32_t now_ms);

/* The 0x121 payload for out through the generated pack_checked; false if it refuses. */
bool keyoff_request_frame(const keyoff_out_t* out, uint8_t data[PLATFORM_SHUTDOWN_REQUEST_LENGTH]);

#ifdef __cplusplus
}
#endif

#endif /* FEATURES_POWER_KEYOFF_GLUE_CORE_H */
