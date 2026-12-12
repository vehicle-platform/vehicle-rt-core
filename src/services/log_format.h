#ifndef SERVICES_LOG_FORMAT_H
#define SERVICES_LOG_FORMAT_H

/*
 * On-card layout of the rt-core ride log (D-045: microSD session files on rt-core), version 1.
 * PROVISIONAL: vehicle-defs docs/DECISIONS.md D-154 is the decision, this header the definition
 * until the layout moves into vehicle-defs with its first reader.
 *
 * A session is a sequence of fixed 4096-byte blocks. Every block is decodable on its own: it has
 * its own header and CRC, and a record never crosses a block. So a file cut at any byte (power
 * loss) loses at most the block being written, and a reader drops a block with a bad CRC and
 * goes on with the next one.
 *
 * All integers are little-endian, floats IEEE 754 binary32, times the rt-core timebase in ms
 * (uint32, wraps after 49.7 days). Offsets in bytes.
 *
 *   block:   0 magic "RLG1"        4 header length (u16)   6 used: record bytes (u16)
 *            8 session (u32)      12 block sequence (u32)  16 block start time (u32)
 *           20 records dropped since boot (u32)            24 table id (u32, see below)
 *           28 flags (u8, bit 0: last block of the session) 29..31 zero
 *           32 records, then zero padding                4092 CRC-32 of bytes 0..4091 (u32)
 *   record:  0 type (u8, 0 = padding, end of the records)  1 payload length (u8)
 *            2 time stamp (u32)    6 payload
 *
 * The derived and ride records name a signal by its index in the generated table of the firmware's
 * vehicle-defs pin. The META record (first record of the first file after a boot or a key cycle)
 * has the firmware version, which gives that pin; the table id (derived count << 16 | DID count) is
 * only a cheap check that a reader has the right tables.
 *
 * A reader skips an unknown record type by its length, so a new type needs no new version.
 * The CRC is CRC-32/ISO-HDLC (the one of zip and Python's zlib.crc32).
 */

#define LOG_BLOCK_BYTES 4096u
#define LOG_HEADER_BYTES 32u
#define LOG_CRC_OFFSET (LOG_BLOCK_BYTES - 4u)
#define LOG_PAYLOAD_MAX_USED (LOG_CRC_OFFSET - LOG_HEADER_BYTES)

#define LOG_OFF_MAGIC 0u
#define LOG_OFF_HEADER_LEN 4u
#define LOG_OFF_USED 6u
#define LOG_OFF_SESSION 8u
#define LOG_OFF_SEQ 12u
#define LOG_OFF_FIRST_MS 16u
#define LOG_OFF_DROPPED 20u
#define LOG_OFF_TABLE_ID 24u
#define LOG_OFF_FLAGS 28u

#define LOG_MAGIC 0x31474C52u /* "RLG1" in file order */
#define LOG_FLAG_LAST 0x01u

#define LOG_REC_HEADER_BYTES 6u
#define LOG_REC_PAYLOAD_MAX 32u

/* Record types and their payloads. */
#define LOG_REC_PADDING 0u
#define LOG_REC_META 1u    /* firmware version, ASCII, no terminator */
#define LOG_REC_DID 2u     /* did u16, vehicle_signal_state_t u8, physical value f32 */
#define LOG_REC_DERIVED 3u /* gen/ derived index u16, derived_status_t u8, derived_flag_t u8, f32 */
#define LOG_REC_RIDE 4u    /* gen/ derived index u16, 0 = open ride / 1 = closed ride u8, status u8, flag u8, f32 */
#define LOG_REC_EPOCH 5u   /* ride (tester epoch) counter u16, open u8 */

#define LOG_REC_DID_BYTES 7u
#define LOG_REC_DERIVED_BYTES 8u
#define LOG_REC_RIDE_BYTES 9u
#define LOG_REC_EPOCH_BYTES 3u

#endif /* SERVICES_LOG_FORMAT_H */
