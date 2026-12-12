/* What the derived task writes to the ride log (D-070 item 4, D-154): the real glue, service and
 * file store. The last test leaves ride_00001.rlg for tools/ride_log_dump.py (ctest ride_log_dump). */
#include "features/derived/derived.h"

#include "hal/host/log_store_host.h"
#include "ride_log_files.h"
#include "services/derived_inputs.h"
#include "services/log.h"
#include "services/log_block.h"
#include "services/ride_records.h"
#include "services/tester_epoch.h"
#include "services/tester_quality.h"
#include "services/vehicle_signals.h"

#include <string.h>
#include <unity.h>

#define RING 16u

static log_slot_t ring[RING];
static uint32_t count[256]; /* records of session n by type */
static uint32_t ride_open_records;
static uint32_t afr_records;

void setUp(void)
{
    ride_log_clean();
    log_store_host_use(RIDE_LOG_DIR);
    vehicle_signals_init();
    tester_epoch_set(false, 0u);
    tester_quality_set(false, NULL, 0u, 0u);
    derived_inputs_init();
    ride_records_init();
    derived_init();
    TEST_ASSERT_TRUE(log_init(ring, RING, "0.0.0-test"));
}
void tearDown(void)
{
    log_store_host_use(NULL);
}

static void cycle(uint32_t now)
{
    derived_inputs_publish(now);
    derived_step(now);
    while (log_writer_step(now)) {
    }
}

static void tally(unsigned session)
{
    static uint8_t block[LOG_BLOCK_BYTES];
    memset(count, 0, sizeof count);
    ride_open_records = 0u;
    afr_records = 0u;
    for (unsigned b = 0u; ride_log_block(session, b, block); b++) {
        TEST_ASSERT_TRUE(log_block_valid(block));
        for (uint32_t pos = 0u; pos < log_block_used(block); pos += LOG_REC_HEADER_BYTES + block[LOG_HEADER_BYTES + pos + 1u]) {
            const uint8_t* const rec = &block[LOG_HEADER_BYTES + pos];
            count[rec[0]]++;
            if ((rec[0] == LOG_REC_RIDE) && (rec[LOG_REC_HEADER_BYTES + 2u] == 0u)) {
                ride_open_records++;
            }
            if ((rec[0] == LOG_REC_DERIVED) && (rec[LOG_REC_HEADER_BYTES] == VEHICLE_CL250_DERIVED_AIR_FUEL_RATIO)) {
                afr_records++;
            }
        }
    }
}

static void test_each_sample_is_logged_once_and_an_invalid_signal_is_not_repeated(void)
{
    (void)vehicle_signals_write(VEHICLE_CL250_IDX_COMMANDED_EQUIV_RATIO, 32768u, 1.0f, 100u);
    for (uint32_t t = 100u; t < 400u; t += 10u) {
        cycle(t); /* the same sample, 30 cycles */
    }
    for (uint32_t t = 20000u; t < 30000u; t += 10u) {
        cycle(t); /* stale: AFR turns INVALID once */
    }
    log_request_close(true);
    cycle(30000u);
    tally(1u);
    TEST_ASSERT_EQUAL_UINT32(1u, count[LOG_REC_META]);
    TEST_ASSERT_EQUAL_UINT32(1u, count[LOG_REC_EPOCH]);
    TEST_ASSERT_EQUAL_UINT32(2u, count[LOG_REC_DID]); /* VALID, then STALE */
    TEST_ASSERT_EQUAL_UINT32(2u, afr_records); /* VALID at the sample, INVALID once when it is stale */
    derived_out_t o;
    TEST_ASSERT_TRUE(derived_get(VEHICLE_CL250_DERIVED_AIR_FUEL_RATIO, &o));
    TEST_ASSERT_EQUAL_INT(DERIVED_INVALID, o.status);
    TEST_ASSERT_LESS_THAN_UINT32(o.seq, afr_records); /* far fewer records than evaluations */
}

static void test_a_new_session_starts_with_the_full_state(void)
{
    (void)vehicle_signals_write(VEHICLE_CL250_IDX_COMMANDED_EQUIV_RATIO, 32768u, 1.0f, 100u);
    cycle(100u);
    log_request_close(true);
    cycle(110u);
    cycle(120u);
    log_request_close(false);
    cycle(130u); /* nothing new was sampled, the second file still has the sample */
    log_request_close(true);
    cycle(140u);
    tally(2u);
    TEST_ASSERT_EQUAL_UINT32(1u, count[LOG_REC_META]);
    TEST_ASSERT_EQUAL_UINT32(1u, count[LOG_REC_EPOCH]);
    TEST_ASSERT_EQUAL_UINT32(1u, count[LOG_REC_DID]);
    TEST_ASSERT_GREATER_THAN_UINT32(40u, count[LOG_REC_DERIVED]);
}

static void test_the_open_ride_is_logged_at_key_off_and_a_closed_ride_when_it_closes(void)
{
    uint32_t t = 1000u;
    uint16_t epoch = 1u;
    tester_epoch_set(true, epoch);
    for (; t < 20000u; t += 10u) {
        if ((t % 100u) == 0u) {
            (void)vehicle_signals_write(VEHICLE_CL250_IDX_ENGINE_SPEED, 12000u, 3000.0f, t);
            (void)vehicle_signals_write(VEHICLE_CL250_IDX_VEHICLE_SPEED, 50u, 50.0f, t);
        }
        if (t == 10000u) {
            tester_epoch_set(true, ++epoch); /* ride 1 closes, ride 2 opens */
        }
        cycle(t);
    }
    log_request_close(true);
    cycle(t);
    TEST_ASSERT_EQUAL_UINT32(0u, log_store_host_open_count());
    TEST_ASSERT_EQUAL_UINT32(0u, log_dropped_count());
    tally(1u);
    TEST_ASSERT_EQUAL_UINT32(2u, count[LOG_REC_EPOCH]);
    TEST_ASSERT_EQUAL_UINT32(2u * 190u, count[LOG_REC_DID]);
    TEST_ASSERT_GREATER_THAN_UINT32(0u, ride_open_records);
    TEST_ASSERT_GREATER_THAN_UINT32(ride_open_records, count[LOG_REC_RIDE]); /* and the closed one */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_each_sample_is_logged_once_and_an_invalid_signal_is_not_repeated);
    RUN_TEST(test_a_new_session_starts_with_the_full_state);
    RUN_TEST(test_the_open_ride_is_logged_at_key_off_and_a_closed_ride_when_it_closes);
    return UNITY_END();
}
