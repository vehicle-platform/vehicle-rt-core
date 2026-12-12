/* The block layout of the ride log (services/log_format.h, D-154). */
#include "services/log_block.h"

#include <string.h>
#include <unity.h>

static uint8_t block[LOG_BLOCK_BYTES];

void setUp(void)
{
    memset(block, 0xA5, sizeof block);
}
void tearDown(void) {}

static void test_crc32_is_the_zip_crc(void)
{
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, log_crc32((const uint8_t*)"123456789", 9u));
    TEST_ASSERT_EQUAL_HEX32(0u, log_crc32(block, 0u));
}

static void test_the_layout_is_the_documented_one(void)
{
    const uint8_t payload[3] = {0x11u, 0x22u, 0x33u};
    log_block_begin(block, 0x01020304u, 0x0A0B0C0Du);
    TEST_ASSERT_TRUE(log_block_append(block, LOG_REC_EPOCH, 0x55667788u, payload, 3u));
    log_block_seal(block, 7u, 9u, 5u, true);
    const uint8_t head[41] = {'R', 'L', 'G', '1', 32, 0, 9, 0, 7, 0, 0, 0, 9, 0, 0, 0, 4, 3, 2, 1, 5, 0, 0, 0,
                              0x0D, 0x0C, 0x0B, 0x0A, 1, 0, 0, 0, 5, 3, 0x88, 0x77, 0x66, 0x55, 0x11, 0x22, 0x33};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(head, block, sizeof head);
    for (uint32_t i = sizeof head; i < LOG_CRC_OFFSET; i++) {
        TEST_ASSERT_EQUAL_HEX8(0u, block[i]); /* zero padding */
    }
    TEST_ASSERT_TRUE(log_block_valid(block));
}

static void test_a_block_is_filled_to_the_last_byte_and_no_further(void)
{
    const uint8_t payload[LOG_REC_PAYLOAD_MAX] = {0u};
    log_block_begin(block, 0u, 0u);
    uint32_t n = 0u;
    while (log_block_append(block, LOG_REC_META, 0u, payload, LOG_REC_PAYLOAD_MAX)) {
        n++;
    }
    TEST_ASSERT_EQUAL_UINT32(LOG_PAYLOAD_MAX_USED / (LOG_REC_HEADER_BYTES + LOG_REC_PAYLOAD_MAX), n);
    const uint32_t left = LOG_PAYLOAD_MAX_USED - log_block_used(block);
    TEST_ASSERT_FALSE(log_block_append(block, LOG_REC_META, 0u, payload, left - LOG_REC_HEADER_BYTES + 1u));
    TEST_ASSERT_TRUE(log_block_append(block, LOG_REC_META, 0u, payload, left - LOG_REC_HEADER_BYTES));
    TEST_ASSERT_EQUAL_UINT32(LOG_PAYLOAD_MAX_USED, log_block_used(block));
    TEST_ASSERT_FALSE(log_block_append(block, LOG_REC_META, 0u, payload, 0u));
}

static void test_a_bad_record_is_refused_and_changes_nothing(void)
{
    const uint8_t payload[LOG_REC_PAYLOAD_MAX + 1u] = {0u};
    uint8_t before[LOG_BLOCK_BYTES];
    log_block_begin(block, 0u, 0u);
    memcpy(before, block, sizeof before);
    TEST_ASSERT_FALSE(log_block_append(block, LOG_REC_PADDING, 0u, payload, 1u));
    TEST_ASSERT_FALSE(log_block_append(block, LOG_REC_META, 0u, payload, LOG_REC_PAYLOAD_MAX + 1u));
    TEST_ASSERT_FALSE(log_block_append(block, LOG_REC_META, 0u, NULL, 1u));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(before, block, sizeof before);
}

static void test_any_flipped_bit_fails_the_check(void)
{
    log_block_begin(block, 1u, 2u);
    log_block_seal(block, 1u, 0u, 0u, false);
    for (uint32_t i = 0u; i < LOG_BLOCK_BYTES; i += 37u) {
        block[i] ^= 0x10u;
        TEST_ASSERT_FALSE(log_block_valid(block));
        block[i] ^= 0x10u;
    }
    TEST_ASSERT_TRUE(log_block_valid(block));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_crc32_is_the_zip_crc);
    RUN_TEST(test_the_layout_is_the_documented_one);
    RUN_TEST(test_a_block_is_filled_to_the_last_byte_and_no_further);
    RUN_TEST(test_a_bad_record_is_refused_and_changes_nothing);
    RUN_TEST(test_any_flipped_bit_fails_the_check);
    return UNITY_END();
}
