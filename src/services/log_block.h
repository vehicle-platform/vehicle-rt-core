#ifndef SERVICES_LOG_BLOCK_H
#define SERVICES_LOG_BLOCK_H

/*
 * Pure builder and checker of one log block (services/log_format.h): no HAL, no RTOS, no clock.
 * The producer task begins a block and appends records; the writer task seals it (session,
 * sequence, CRC) just before the write, so the CRC cost sits in the lowest-priority task.
 */

#include "services/log_format.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* CRC-32/ISO-HDLC over len bytes. */
uint32_t log_crc32(const uint8_t* data, uint32_t len);

/* Clears the block and writes the producer's header fields. */
void log_block_begin(uint8_t* block, uint32_t now_ms, uint32_t table_id);

/* Appends one record. False (block unchanged) if it does not fit, is longer than
 * LOG_REC_PAYLOAD_MAX, or is of the padding type. */
bool log_block_append(uint8_t* block, uint8_t type, uint32_t stamp_ms, const uint8_t* payload, uint32_t len);

/* Record bytes used so far. */
uint32_t log_block_used(const uint8_t* block);

/* Writer: fills session, sequence, dropped count and flags, then the CRC. */
void log_block_seal(uint8_t* block, uint32_t session, uint32_t seq, uint32_t dropped, bool last);

/* True if magic, header length, used length and CRC are right. */
bool log_block_valid(const uint8_t* block);

/* Little-endian fields, shared with the record encoders. */
void log_put_u16(uint8_t* p, uint16_t v);
void log_put_u32(uint8_t* p, uint32_t v);
void log_put_f32(uint8_t* p, float v);
uint32_t log_get_u32(const uint8_t* p);

#ifdef __cplusplus
}
#endif

#endif /* SERVICES_LOG_BLOCK_H */
