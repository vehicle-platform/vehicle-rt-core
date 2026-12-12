#include "services/log_block.h"

#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4u, "the log stores binary32 floats");
_Static_assert((LOG_REC_HEADER_BYTES + LOG_REC_PAYLOAD_MAX) <= LOG_PAYLOAD_MAX_USED, "a record must fit an empty block");

void log_put_u16(uint8_t* p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((uint32_t)v >> 8);
}

void log_put_u32(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

void log_put_f32(uint8_t* p, float v)
{
    uint32_t bits = 0u;
    (void)memcpy((uint8_t*)&bits, (const uint8_t*)&v, sizeof bits);
    log_put_u32(p, bits);
}

static uint32_t get_u16(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8);
}

uint32_t log_get_u32(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint32_t log_crc32(const uint8_t* data, uint32_t len)
{
    /* Reflected polynomial 0xEDB88320, four bits per step: 64 B of table instead of 1 KiB. */
    static const uint32_t nibble[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
    };
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0u; i < len; i++) {
        crc ^= (uint32_t)data[i];
        crc = (crc >> 4) ^ nibble[crc & 0xFu];
        crc = (crc >> 4) ^ nibble[crc & 0xFu];
    }
    return crc ^ 0xFFFFFFFFu;
}

void log_block_begin(uint8_t* block, uint32_t now_ms, uint32_t table_id)
{
    (void)memset(block, 0, LOG_BLOCK_BYTES);
    log_put_u32(&block[LOG_OFF_MAGIC], LOG_MAGIC);
    log_put_u16(&block[LOG_OFF_HEADER_LEN], (uint16_t)LOG_HEADER_BYTES);
    log_put_u32(&block[LOG_OFF_FIRST_MS], now_ms);
    log_put_u32(&block[LOG_OFF_TABLE_ID], table_id);
}

uint32_t log_block_used(const uint8_t* block)
{
    return get_u16(&block[LOG_OFF_USED]);
}

bool log_block_append(uint8_t* block, uint8_t type, uint32_t stamp_ms, const uint8_t* payload, uint32_t len)
{
    const uint32_t used = log_block_used(block);
    bool ok = false;
    if ((type != LOG_REC_PADDING) && (payload != NULL) && (len <= LOG_REC_PAYLOAD_MAX) &&
        ((used + LOG_REC_HEADER_BYTES + len) <= LOG_PAYLOAD_MAX_USED)) {
        uint8_t* const rec = &block[LOG_HEADER_BYTES + used];
        rec[0] = type;
        rec[1] = (uint8_t)len;
        log_put_u32(&rec[2], stamp_ms);
        (void)memcpy(&rec[LOG_REC_HEADER_BYTES], payload, len);
        log_put_u16(&block[LOG_OFF_USED], (uint16_t)(used + LOG_REC_HEADER_BYTES + len));
        ok = true;
    }
    return ok;
}

void log_block_seal(uint8_t* block, uint32_t session, uint32_t seq, uint32_t dropped, bool last)
{
    log_put_u32(&block[LOG_OFF_SESSION], session);
    log_put_u32(&block[LOG_OFF_SEQ], seq);
    log_put_u32(&block[LOG_OFF_DROPPED], dropped);
    block[LOG_OFF_FLAGS] = last ? LOG_FLAG_LAST : 0u;
    log_put_u32(&block[LOG_CRC_OFFSET], log_crc32(block, LOG_CRC_OFFSET));
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: the reference check of the format, called by the tests
bool log_block_valid(const uint8_t* block)
{
    return (log_get_u32(&block[LOG_OFF_MAGIC]) == LOG_MAGIC) &&
           (get_u16(&block[LOG_OFF_HEADER_LEN]) == LOG_HEADER_BYTES) &&
           (log_block_used(block) <= LOG_PAYLOAD_MAX_USED) &&
           (log_get_u32(&block[LOG_CRC_OFFSET]) == log_crc32(block, LOG_CRC_OFFSET));
}
