#include "services/log.h"

#include "hal/hal_atomic.h"
#include "hal/log_store.h"
#include "services/log_block.h"
#include "services/timebase.h"
#include "vehicle_cl250.h"
#include "vehicle_cl250_derived.h"

#include <stddef.h>
#include <string.h>

_Static_assert(((LOG_BLOCK_BYTES % LOG_SLOT_ALIGN) == 0u) && ((sizeof(log_slot_t) % LOG_SLOT_ALIGN) == 0u),
               "a block and a slot must fill whole cache lines");

/* The table id of the block header (services/log_format.h). */
#define LOG_TABLE_ID (((uint32_t)VEHICLE_CL250_DERIVED_COUNT << 16) | (uint32_t)VEHICLE_CL250_DID_COUNT)

/* Shared. head: blocks handed over (producer writes), tail: blocks taken (writer writes); both
 * count up and wrap, the slot is the count modulo the ring size (a power of two). */
static hal_atomic_u32_t ring_head;
static hal_atomic_u32_t ring_tail;
static hal_atomic_u32_t close_request;

/* Set at boot, constant afterwards. */
static log_slot_t* ring;
static uint32_t ring_count; /* 0: off */
static const char* meta_version;

/* Producer task only. */
static log_phase_t phase;
static uint32_t ordinal;       /* this session's ordinal */
static uint32_t dropped;
static bool filling;           /* slot head is begun */
static uint32_t filling_since_ms;
static uint32_t producer_now_ms;
static bool meta_done;         /* this session has its META record, so it has at least one block */
static bool last_pending;      /* finished, but the ring was full: the last block is still owed */

/* Writer task only. */
static log_writer_stats_t stats;
static uint32_t file_session;
static uint32_t file_seq;
static uint32_t file_ordinal;
static bool backing_off;
static uint32_t backoff_since_ms;

static uint32_t version_length(const char* s)
{
    uint32_t n = 0u;
    while ((n < LOG_REC_PAYLOAD_MAX) && (s[n] != '\0')) {
        n++;
    }
    return n;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the boot setup (H7, host program) and the tests
bool log_init(log_slot_t* slots, uint32_t count, const char* fw_version)
{
    const bool ok = (slots != NULL) && (fw_version != NULL) && (count >= LOG_RING_MIN) && (count <= LOG_RING_MAX) &&
                    ((count & (count - 1u)) == 0u);
    hal_atomic_u32_store(&ring_head, 0u);
    hal_atomic_u32_store(&ring_tail, 0u);
    hal_atomic_u32_store(&close_request, 0u);
    ring = ok ? slots : NULL;
    ring_count = ok ? count : 0u;
    meta_version = fw_version;
    phase = ok ? LOG_OPEN : LOG_OFF;
    ordinal = 1u;
    dropped = 0u;
    filling = false;
    filling_since_ms = 0u;
    producer_now_ms = 0u;
    meta_done = false;
    last_pending = false;
    (void)memset(&stats, 0, sizeof stats);
    file_session = 0u;
    file_seq = 0u;
    file_ordinal = 0u;
    backing_off = false;
    backoff_since_ms = 0u;
    return ok;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the comms task and the tests
void log_request_close(bool close)
{
    hal_atomic_u32_store(&close_request, close ? 1u : 0u);
}

/* ---- producer ------------------------------------------------------------------------------------ */

static log_slot_t* head_slot(void)
{
    return &ring[hal_atomic_u32_load(&ring_head) & (ring_count - 1u)];
}

/* Makes the head slot ready for records. False while the ring is full. */
static bool begin_block(void)
{
    if (!filling) {
        const uint32_t in_ring = hal_atomic_u32_load(&ring_head) - hal_atomic_u32_load(&ring_tail);
        if (in_ring < ring_count) {
            log_block_begin(head_slot()->data, producer_now_ms, LOG_TABLE_ID);
            filling = true;
            filling_since_ms = producer_now_ms;
        }
    }
    return filling;
}

static void hand_over(bool last)
{
    log_slot_t* const s = head_slot();
    s->ordinal = ordinal;
    s->dropped = dropped;
    s->last = last;
    filling = false;
    hal_atomic_u32_store(&ring_head, hal_atomic_u32_load(&ring_head) + 1u); /* release: the slot is the writer's */
}

static bool store_record(uint8_t type, uint32_t stamp_ms, const uint8_t* payload, uint32_t len)
{
    bool ok = begin_block() && log_block_append(head_slot()->data, type, stamp_ms, payload, len);
    if ((!ok) && filling) { /* it did not fit: this block is full */
        hand_over(false);
        ok = begin_block() && log_block_append(head_slot()->data, type, stamp_ms, payload, len);
    }
    return ok;
}

static bool put(uint8_t type, uint32_t stamp_ms, const uint8_t* payload, uint32_t len)
{
    bool ok = false;
    if ((phase == LOG_OPEN) || (phase == LOG_CLOSING)) {
        if (!meta_done) {
            uint8_t version[LOG_REC_PAYLOAD_MAX];
            const uint32_t n = version_length(meta_version);
            (void)memcpy(version, meta_version, n);
            meta_done = store_record(LOG_REC_META, producer_now_ms, version, n);
        }
        ok = store_record(type, stamp_ms, payload, len);
        if ((!ok) && (dropped < UINT32_MAX)) {
            dropped++;
        }
    }
    return ok;
}

static void try_last_block(void)
{
    if (last_pending && begin_block()) {
        hand_over(true);
        last_pending = false;
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the derived task and the tests
log_phase_t log_producer_step(uint32_t now_ms)
{
    if (phase != LOG_OFF) {
        producer_now_ms = now_ms;
        try_last_block();
        const bool close = hal_atomic_u32_load(&close_request) != 0u;
        if ((phase == LOG_OPEN) && close) {
            phase = LOG_CLOSING;
        } else if ((phase == LOG_CLOSED) && !close && !last_pending) {
            phase = LOG_OPEN;
            ordinal++;
            meta_done = false;
        } else {
            /* no change; a withdrawn request still ends the old session first */
        }
        if ((phase == LOG_OPEN) && filling && timebase_expired(now_ms, filling_since_ms, LOG_FLUSH_MS)) {
            hand_over(false);
        }
    }
    return phase;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the derived task and the tests
void log_producer_finish(void)
{
    if (phase == LOG_CLOSING) {
        last_pending = meta_done; /* a session without a record has no file to close */
        try_last_block();
        phase = LOG_CLOSED;
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the derived task and the tests
bool log_put_did(uint16_t did, uint8_t state, float value, uint32_t stamp_ms)
{
    uint8_t p[LOG_REC_DID_BYTES];
    log_put_u16(&p[0], did);
    p[2] = state;
    log_put_f32(&p[3], value);
    return put(LOG_REC_DID, stamp_ms, p, sizeof p);
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the derived task and the tests
bool log_put_derived(uint16_t index, uint8_t status, uint8_t flag, float value, uint32_t stamp_ms)
{
    uint8_t p[LOG_REC_DERIVED_BYTES];
    log_put_u16(&p[0], index);
    p[2] = status;
    p[3] = flag;
    log_put_f32(&p[4], value);
    return put(LOG_REC_DERIVED, stamp_ms, p, sizeof p);
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the derived task and the tests
bool log_put_ride(uint16_t index, bool closed_ride, uint8_t status, uint8_t flag, float value, uint32_t stamp_ms)
{
    uint8_t p[LOG_REC_RIDE_BYTES];
    log_put_u16(&p[0], index);
    p[2] = closed_ride ? 1u : 0u;
    p[3] = status;
    p[4] = flag;
    log_put_f32(&p[5], value);
    return put(LOG_REC_RIDE, stamp_ms, p, sizeof p);
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the derived task and the tests
bool log_put_epoch(uint16_t counter, bool open, uint32_t stamp_ms)
{
    uint8_t p[LOG_REC_EPOCH_BYTES];
    log_put_u16(&p[0], counter);
    p[2] = open ? 1u : 0u;
    return put(LOG_REC_EPOCH, stamp_ms, p, sizeof p);
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: diagnostics and the tests
uint32_t log_dropped_count(void)
{
    return dropped;
}

/* ---- writer -------------------------------------------------------------------------------------- */

static void close_file(void)
{
    if (stats.file_open) {
        hal_log_store_close();
        stats.file_open = false;
    }
}

static void back_off(uint32_t now_ms)
{
    close_file();
    backing_off = true;
    backoff_since_ms = now_ms;
}

/* A file for this block's session. False while the card is unusable. */
static bool ensure_file(const log_slot_t* s, uint32_t now_ms)
{
    if (stats.file_open && (file_ordinal != s->ordinal)) {
        close_file(); /* the previous session ended without its last block being written */
    }
    if (stats.file_open && hal_log_store_full()) {
        close_file(); /* the ride goes on in the next file, without a lost block */
    }
    if (backing_off && timebase_expired(now_ms, backoff_since_ms, LOG_RETRY_MS)) {
        backing_off = false;
    }
    if ((!stats.file_open) && !backing_off) {
        if (hal_log_store_open(&file_session)) {
            stats.file_open = true;
            stats.sessions++;
            file_seq = 0u;
            file_ordinal = s->ordinal;
        } else {
            stats.open_errors++;
            back_off(now_ms);
        }
    }
    return stats.file_open;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the log task (H7, host program) and the tests
bool log_writer_step(uint32_t now_ms)
{
    const uint32_t taken = hal_atomic_u32_load(&ring_tail);
    const bool have = (ring_count != 0u) && (hal_atomic_u32_load(&ring_head) != taken);
    if (have) {
        log_slot_t* const s = &ring[taken & (ring_count - 1u)];
        bool written = false;
        if (ensure_file(s, now_ms)) {
            log_block_seal(s->data, file_session, file_seq, s->dropped, s->last);
            written = hal_log_store_write(s->data, LOG_BLOCK_BYTES);
            if (written) {
                file_seq++;
                stats.blocks_written++;
            } else {
                stats.write_errors++;
                back_off(now_ms);
            }
        }
        if (!written) {
            stats.blocks_lost++;
        }
        if (s->last) {
            close_file();
        }
        hal_atomic_u32_store(&ring_tail, taken + 1u); /* release: the slot is the producer's again */
    }
    return have;
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: the log task's diagnostics and the tests
const log_writer_stats_t* log_writer_stats(void)
{
    return &stats;
}
