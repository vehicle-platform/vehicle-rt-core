/* services/log on the host file store: ring, close, faults and recovery (D-045, D-138, D-154). */
#include "services/log.h"

#include "hal/host/log_store_host.h"
#include "ride_log_files.h"
#include "services/log_block.h"

#include <unity.h>

#define RING 4u
#define DID_RECORDS_PER_BLOCK (LOG_PAYLOAD_MAX_USED / (LOG_REC_HEADER_BYTES + LOG_REC_DID_BYTES))

static log_slot_t ring[RING];
static uint8_t block[LOG_BLOCK_BYTES];

void setUp(void)
{
    ride_log_clean();
    log_store_host_use(RIDE_LOG_DIR);
    TEST_ASSERT_TRUE(log_init(ring, RING, "1.2.3"));
}
void tearDown(void)
{
    log_store_host_use(NULL);
}

static void drain(uint32_t now_ms)
{
    while (log_writer_step(now_ms)) {
    }
}

static uint32_t put_dids(uint32_t n, uint32_t now_ms)
{
    uint32_t stored = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        stored += log_put_did((uint16_t)i, 1u, (float)i, now_ms) ? 1u : 0u;
    }
    return stored;
}

static void close_log(uint32_t now_ms)
{
    log_request_close(true);
    TEST_ASSERT_EQUAL_INT(LOG_CLOSING, log_producer_step(now_ms));
    log_producer_finish();
    TEST_ASSERT_EQUAL_INT(LOG_CLOSED, log_producer_step(now_ms));
}

static void test_bad_arguments_leave_the_log_off(void)
{
    TEST_ASSERT_FALSE(log_init(NULL, RING, "1"));
    TEST_ASSERT_FALSE(log_init(ring, 3u, "1")); /* not a power of two */
    TEST_ASSERT_FALSE(log_init(ring, 1u, "1"));
    TEST_ASSERT_FALSE(log_init(ring, 2u * LOG_RING_MAX, "1"));
    TEST_ASSERT_FALSE(log_init(ring, RING, NULL));
    TEST_ASSERT_EQUAL_INT(LOG_OFF, log_producer_step(0u));
    TEST_ASSERT_FALSE(log_put_did(1u, 1u, 1.0f, 0u));
    TEST_ASSERT_EQUAL_UINT32(0u, log_dropped_count());
    TEST_ASSERT_FALSE(log_writer_step(0u));
}

static void test_a_partly_filled_block_is_written_after_the_flush_time(void)
{
    (void)log_producer_step(100u);
    TEST_ASSERT_EQUAL_UINT32(1u, put_dids(1u, 100u));
    (void)log_producer_step(100u + LOG_FLUSH_MS - 1u);
    TEST_ASSERT_FALSE(log_writer_step(0u));
    (void)log_producer_step(100u + LOG_FLUSH_MS);
    TEST_ASSERT_TRUE(log_writer_step(0u));
    TEST_ASSERT_TRUE(ride_log_block(1u, 0u, block));
    TEST_ASSERT_TRUE(log_block_valid(block));
    /* META first (version), then the sample */
    TEST_ASSERT_EQUAL_HEX8(LOG_REC_META, block[LOG_HEADER_BYTES]);
    TEST_ASSERT_EQUAL_UINT8(5u, block[LOG_HEADER_BYTES + 1u]);
    TEST_ASSERT_EQUAL_STRING_LEN("1.2.3", (const char*)&block[LOG_HEADER_BYTES + LOG_REC_HEADER_BYTES], 5);
    TEST_ASSERT_EQUAL_HEX8(LOG_REC_DID, block[LOG_HEADER_BYTES + LOG_REC_HEADER_BYTES + 5u]);
}

static void test_REQ_LOG_CLOSE_the_last_block_is_flagged_and_the_file_closed(void)
{
    (void)log_producer_step(0u);
    (void)put_dids(DID_RECORDS_PER_BLOCK + 10u, 0u);
    close_log(10u);
    TEST_ASSERT_FALSE(log_put_did(1u, 1u, 1.0f, 10u)); /* refused, not dropped */
    TEST_ASSERT_EQUAL_UINT32(0u, log_dropped_count());
    drain(10u);
    TEST_ASSERT_EQUAL_UINT32(0u, log_store_host_open_count());
    TEST_ASSERT_EQUAL_INT(2 * (int)LOG_BLOCK_BYTES, ride_log_size(1u));
    TEST_ASSERT_TRUE(ride_log_block(1u, 0u, block));
    TEST_ASSERT_EQUAL_HEX8(0u, block[LOG_OFF_FLAGS]);
    TEST_ASSERT_TRUE(ride_log_block(1u, 1u, block));
    TEST_ASSERT_TRUE(log_block_valid(block));
    TEST_ASSERT_EQUAL_HEX8(LOG_FLAG_LAST, block[LOG_OFF_FLAGS]);
    TEST_ASSERT_EQUAL_UINT32(1u, log_get_u32(&block[LOG_OFF_SEQ]));
}

static void test_a_withdrawn_close_starts_a_new_session(void)
{
    (void)log_producer_step(0u);
    (void)put_dids(1u, 0u);
    close_log(10u);
    log_request_close(false);
    TEST_ASSERT_EQUAL_INT(LOG_OPEN, log_producer_step(20u));
    (void)put_dids(1u, 20u);
    close_log(30u);
    drain(30u);
    for (unsigned n = 1u; n <= 2u; n++) {
        TEST_ASSERT_TRUE(ride_log_block(n, 0u, block));
        TEST_ASSERT_TRUE(log_block_valid(block));
        TEST_ASSERT_EQUAL_UINT32(n, log_get_u32(&block[LOG_OFF_SESSION]));
        TEST_ASSERT_EQUAL_UINT32(0u, log_get_u32(&block[LOG_OFF_SEQ]));
        TEST_ASSERT_EQUAL_HEX8(LOG_REC_META, block[LOG_HEADER_BYTES]);
    }
}

static void test_a_session_without_records_makes_no_file(void)
{
    (void)log_producer_step(0u);
    close_log(10u);
    drain(10u);
    TEST_ASSERT_EQUAL_INT(-1, ride_log_size(1u));
}

static void test_a_full_ring_drops_records_counts_them_and_still_closes(void)
{
    (void)log_producer_step(0u);
    const uint32_t stored = put_dids((RING + 1u) * DID_RECORDS_PER_BLOCK, 0u);
    TEST_ASSERT_EQUAL_UINT32((RING + 1u) * DID_RECORDS_PER_BLOCK - stored, log_dropped_count());
    TEST_ASSERT_GREATER_THAN_UINT32(0u, log_dropped_count());
    close_log(10u); /* the ring is full: the last block is owed */
    log_request_close(false);
    TEST_ASSERT_EQUAL_INT(LOG_CLOSED, log_producer_step(11u)); /* not before it is handed over */
    TEST_ASSERT_TRUE(log_writer_step(12u));
    TEST_ASSERT_EQUAL_INT(LOG_OPEN, log_producer_step(13u));
    drain(14u);
    TEST_ASSERT_EQUAL_UINT32(0u, log_store_host_open_count());
    TEST_ASSERT_EQUAL_INT((int)((RING + 1u) * LOG_BLOCK_BYTES), ride_log_size(1u));
    TEST_ASSERT_TRUE(ride_log_block(1u, RING, block));
    TEST_ASSERT_EQUAL_HEX8(LOG_FLAG_LAST, block[LOG_OFF_FLAGS]);
    TEST_ASSERT_EQUAL_UINT32(log_dropped_count(), log_get_u32(&block[LOG_OFF_DROPPED]));
}

static void test_no_card_never_blocks_and_recovers_when_one_appears(void)
{
    log_store_host_use(NULL);
    uint32_t now = 0u;
    for (uint32_t i = 0u; i < 3u; i++) {
        (void)log_producer_step(now);
        (void)put_dids(1u, now);
        now += LOG_FLUSH_MS;
        (void)log_producer_step(now);
        TEST_ASSERT_TRUE(log_writer_step(now));
    }
    TEST_ASSERT_EQUAL_UINT32(3u, log_writer_stats()->blocks_lost);
    TEST_ASSERT_EQUAL_UINT32(1u, log_writer_stats()->open_errors); /* one try per LOG_RETRY_MS */
    log_store_host_use(RIDE_LOG_DIR);
    now += LOG_RETRY_MS;
    (void)log_producer_step(now);
    (void)put_dids(1u, now);
    (void)log_producer_step(now + LOG_FLUSH_MS);
    TEST_ASSERT_TRUE(log_writer_step(now + LOG_FLUSH_MS));
    TEST_ASSERT_EQUAL_UINT32(1u, log_writer_stats()->blocks_written);
}

static void test_a_write_error_ends_the_file_and_a_new_one_follows(void)
{
    (void)log_producer_step(0u);
    (void)put_dids(3u * DID_RECORDS_PER_BLOCK, 0u);
    TEST_ASSERT_TRUE(log_writer_step(0u));
    log_store_host_fail_writes(1u);
    TEST_ASSERT_TRUE(log_writer_step(1u));
    TEST_ASSERT_EQUAL_UINT32(1u, log_writer_stats()->write_errors);
    TEST_ASSERT_FALSE(log_writer_stats()->file_open);
    close_log(2u);
    drain(1u + LOG_RETRY_MS);
    TEST_ASSERT_EQUAL_INT((int)LOG_BLOCK_BYTES, ride_log_size(1u));
    TEST_ASSERT_TRUE(ride_log_block(2u, 0u, block));
    TEST_ASSERT_TRUE(log_block_valid(block));
    TEST_ASSERT_EQUAL_UINT32(0u, log_get_u32(&block[LOG_OFF_SEQ])); /* each file counts from 0 */
}

static void test_a_full_file_goes_on_in_the_next_one_without_a_lost_block(void)
{
    log_store_host_max_blocks(2u);
    (void)log_producer_step(0u);
    (void)put_dids(3u * DID_RECORDS_PER_BLOCK, 0u);
    close_log(1u);
    drain(1u);
    TEST_ASSERT_EQUAL_UINT32(0u, log_writer_stats()->blocks_lost);
    TEST_ASSERT_EQUAL_INT(2 * (int)LOG_BLOCK_BYTES, ride_log_size(1u));
    TEST_ASSERT_TRUE(ride_log_block(1u, 1u, block));
    TEST_ASSERT_EQUAL_HEX8(0u, block[LOG_OFF_FLAGS]); /* not the last block of the ride */
    TEST_ASSERT_TRUE(ride_log_block(2u, 0u, block));
    TEST_ASSERT_TRUE(log_block_valid(block));
    TEST_ASSERT_EQUAL_UINT32(2u, log_get_u32(&block[LOG_OFF_SESSION]));
    TEST_ASSERT_EQUAL_UINT32(0u, log_get_u32(&block[LOG_OFF_SEQ]));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_bad_arguments_leave_the_log_off);
    RUN_TEST(test_a_partly_filled_block_is_written_after_the_flush_time);
    RUN_TEST(test_REQ_LOG_CLOSE_the_last_block_is_flagged_and_the_file_closed);
    RUN_TEST(test_a_withdrawn_close_starts_a_new_session);
    RUN_TEST(test_a_session_without_records_makes_no_file);
    RUN_TEST(test_a_full_ring_drops_records_counts_them_and_still_closes);
    RUN_TEST(test_no_card_never_blocks_and_recovers_when_one_appears);
    RUN_TEST(test_a_write_error_ends_the_file_and_a_new_one_follows);
    RUN_TEST(test_a_full_file_goes_on_in_the_next_one_without_a_lost_block);
    return UNITY_END();
}
