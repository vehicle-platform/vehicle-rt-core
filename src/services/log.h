#ifndef SERVICES_LOG_H
#define SERVICES_LOG_H

/*
 * The ride log of rt-core (D-045, D-070 item 4, D-154): records in, 4096-byte blocks out
 * (services/log_format.h). QM information; nothing safety-relevant reads or waits for it.
 *
 *   producer  log_put_*(), log_producer_step()   ONE task (the derived task), never blocks
 *   writer    log_writer_step()                  ONE task (the log task, lowest priority): CRC
 *                                                and the only calls of hal/log_store.h
 *   control   log_request_close()                the comms task, from keyoff_glue_close_logs()
 *
 * Producer and writer share a ring of whole blocks (single producer, single consumer, two
 * monotonic counters behind hal/hal_atomic.h, no lock, no wait). A full ring (slow or missing
 * card) drops records and counts them; it never holds the producer back.
 *
 * Close (key-off, D-138): the producer sees the request in its next log_producer_step(), which
 * returns LOG_CLOSING for that one cycle, so the caller can add the last records (the open ride's
 * summary) and call log_producer_finish(), which hands over the last block, flagged. The flag
 * travels in the ring behind every earlier block, so the writer closes the file after the last one
 * without a separate handshake. When the request is withdrawn (a real key cycle) the next record
 * starts a new session. Nothing in the key-off sequence waits for the log (D-138: the supply is
 * bounded by the Pi 5 or by KEYOFF_TIMEOUT_MS): a card slower than that loses the last blocks. A partly filled block is handed over after LOG_FLUSH_MS, so a power loss costs at
 * most about that much.
 *
 * Boot: log_init() before any of the three tasks runs. The caller owns the ring memory (the H7
 * needs it in AXI SRAM, where the SDMMC1 DMA can read it). Static storage, no heap.
 */

#include "services/log_format.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A partly filled block is handed to the writer at this age. PROVISIONAL. */
#define LOG_FLUSH_MS 1000u
/* After a failed open or write the writer waits this long before it tries the card again
 * (blocks that arrive meanwhile are lost and counted). PROVISIONAL. */
#define LOG_RETRY_MS 5000u
/* Ring size limits: a power of two (the counters wrap). */
#define LOG_RING_MIN 2u
#define LOG_RING_MAX 64u
/* A Cortex-M7 cache line. A slot fills whole lines, so every block of a ring that the caller aligns
 * to this starts on one, for the card's DMA. */
#define LOG_SLOT_ALIGN 32u

typedef struct {
    uint8_t data[LOG_BLOCK_BYTES];
    uint32_t ordinal;              /* producer's session count: a change starts a new file */
    uint32_t dropped;              /* records dropped since boot when the block was handed over */
    bool last;                     /* the last block of its session */
    uint8_t pad[LOG_SLOT_ALIGN - 9u]; /* the slot is whole cache lines (checked in log.c) */
} log_slot_t;

typedef enum {
    LOG_OFF = 0, /* not initialised */
    LOG_OPEN,    /* records are accepted */
    LOG_CLOSING, /* close requested: add the last records, then log_producer_finish() */
    LOG_CLOSED   /* finished; records are refused (not counted as dropped) */
} log_phase_t;

typedef struct {
    uint32_t blocks_written;
    uint32_t blocks_lost; /* no card, card full or a write error */
    uint32_t open_errors;
    uint32_t write_errors;
    uint32_t sessions;    /* files opened since boot */
    bool file_open;
} log_writer_stats_t;

/* Boot only. count: a power of two in [LOG_RING_MIN, LOG_RING_MAX]. fw_version: static string.
 * False (the log stays off) on a bad argument. */
bool log_init(log_slot_t* slots, uint32_t count, const char* fw_version);

/* Any task: asks for the log to close (true) or to run again (false). One writer: comms. */
void log_request_close(bool close);

/* Producer, once per cycle before its records: flushes by age and follows the close request. */
log_phase_t log_producer_step(uint32_t now_ms);
/* Producer, after the last records of a LOG_CLOSING cycle. With a full ring the last block is handed
 * over by a later log_producer_step(). */
void log_producer_finish(void);

/* Producer: one record. False when it was not stored (closed, off, or dropped and counted). */
bool log_put_did(uint16_t did, uint8_t state, float value, uint32_t stamp_ms);
bool log_put_derived(uint16_t index, uint8_t status, uint8_t flag, float value, uint32_t stamp_ms);
bool log_put_ride(uint16_t index, bool closed_ride, uint8_t status, uint8_t flag, float value, uint32_t stamp_ms);
bool log_put_epoch(uint16_t counter, bool open, uint32_t stamp_ms);

/* Producer: records dropped since boot because the ring was full (saturates). */
uint32_t log_dropped_count(void);

/* Writer: handles at most one block. True if there was one (call again without sleeping). */
bool log_writer_step(uint32_t now_ms);
/* Writer task only. */
const log_writer_stats_t* log_writer_stats(void);

#ifdef __cplusplus
}
#endif

#endif /* SERVICES_LOG_H */
