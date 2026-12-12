/* Producer, writer and close request in three threads on the real service (D-154); also run under
 * ThreadSanitizer. Every block on disk is valid and in order, and stored + dropped = offered. */
#include "services/log.h"

#include "hal/host/log_store_host.h"
#include "ride_log_files.h"
#include "services/log_block.h"

#include <pthread.h>
#include <stdatomic.h>
#include <unity.h>

#define RING 4u
#define RECORDS 200000u

static log_slot_t ring[RING];
static atomic_bool done;

void setUp(void) {}
void tearDown(void) {}

static void* writer(void* arg)
{
    (void)arg;
    bool last = false;
    while (!last) {
        last = atomic_load(&done); /* one more drain after the producer ended */
        while (log_writer_step(0u)) {
        }
    }
    return NULL;
}

static void* closer(void* arg)
{
    (void)arg;
    for (uint32_t i = 0u; i < 100000u; i++) {
        log_request_close(false);
    }
    return NULL;
}

static void test_every_stored_record_reaches_the_file_in_order(void)
{
    ride_log_clean();
    log_store_host_use(RIDE_LOG_DIR);
    TEST_ASSERT_TRUE(log_init(ring, RING, "stress"));
    atomic_store(&done, false);
    pthread_t w;
    pthread_t c;
    TEST_ASSERT_EQUAL_INT(0, pthread_create(&w, NULL, writer, NULL));
    TEST_ASSERT_EQUAL_INT(0, pthread_create(&c, NULL, closer, NULL));
    uint32_t stored = 0u;
    for (uint32_t i = 0u; i < RECORDS; i++) {
        (void)log_producer_step(0u);
        stored += log_put_did(1u, 1u, 0.0f, i) ? 1u : 0u;
    }
    (void)pthread_join(c, NULL);
    log_request_close(true);
    TEST_ASSERT_EQUAL_INT(LOG_CLOSING, log_producer_step(0u));
    log_producer_finish();
    uint32_t spins = 0u;
    log_request_close(false); /* LOG_OPEN again only once the last block is handed over */
    while ((log_producer_step(0u) != LOG_OPEN) && (spins < UINT32_MAX)) {
        spins++;
    }
    atomic_store(&done, true);
    (void)pthread_join(w, NULL);
    TEST_ASSERT_EQUAL_UINT32(RECORDS, stored + log_dropped_count());

    static uint8_t block[LOG_BLOCK_BYTES];
    uint32_t found = 0u;
    uint32_t next_stamp = 0u;
    const unsigned blocks = (unsigned)(ride_log_size(1u) / (long)LOG_BLOCK_BYTES);
    for (unsigned b = 0u; b < blocks; b++) {
        TEST_ASSERT_TRUE(ride_log_block(1u, b, block));
        TEST_ASSERT_TRUE(log_block_valid(block));
        TEST_ASSERT_EQUAL_UINT32(b, log_get_u32(&block[LOG_OFF_SEQ]));
        uint32_t pos = 0u;
        while (pos < log_block_used(block)) {
            const uint8_t* const rec = &block[LOG_HEADER_BYTES + pos];
            if (rec[0] == LOG_REC_DID) {
                const uint32_t stamp = log_get_u32(&rec[2]);
                TEST_ASSERT_TRUE(stamp >= next_stamp);
                next_stamp = stamp + 1u;
                found++;
            }
            pos += LOG_REC_HEADER_BYTES + rec[1];
        }
    }
    TEST_ASSERT_EQUAL_HEX8(LOG_FLAG_LAST, block[LOG_OFF_FLAGS]);
    TEST_ASSERT_EQUAL_UINT32(stored, found);
    log_store_host_use(NULL);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_every_stored_record_reaches_the_file_in_order);
    return UNITY_END();
}
