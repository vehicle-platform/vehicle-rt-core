/*
 * L0 tests for hal/spark_ring (T88, D-156): order, the full-ring drop and its count, wrap of the
 * free-running indices, and the host capture fake that fronts it.
 */
#include "hal/host/spark_capture_host.h"
#include "hal/spark_ring.h"

#include <unity.h>

static spark_ring_t ring;

void setUp(void)
{
    spark_ring_init(&ring);
    spark_host_reset();
}

void tearDown(void) {}

static void test_stamps_come_out_in_order(void)
{
    uint32_t out[8];
    uint32_t lost = 9u;
    for (uint32_t i = 0u; i < 5u; i++) {
        TEST_ASSERT_TRUE(spark_ring_push(&ring, 100u + i));
    }
    TEST_ASSERT_EQUAL_UINT32(3u, spark_ring_pop(&ring, out, 3u, &lost));
    TEST_ASSERT_EQUAL_UINT32(0u, lost);
    TEST_ASSERT_EQUAL_UINT32(102u, out[2]);
    TEST_ASSERT_EQUAL_UINT32(2u, spark_ring_pop(&ring, out, 8u, &lost));
    TEST_ASSERT_EQUAL_UINT32(103u, out[0]);
    TEST_ASSERT_EQUAL_UINT32(0u, spark_ring_pop(&ring, out, 8u, &lost));
}

static void test_a_full_ring_drops_the_new_stamp_and_counts_it_once(void)
{
    uint32_t out[SPARK_RING_SLOTS];
    uint32_t lost = 0u;
    for (uint32_t i = 0u; i < SPARK_RING_SLOTS; i++) {
        TEST_ASSERT_TRUE(spark_ring_push(&ring, i));
    }
    TEST_ASSERT_FALSE(spark_ring_push(&ring, 1000u));
    TEST_ASSERT_FALSE(spark_ring_push(&ring, 1001u));
    TEST_ASSERT_EQUAL_UINT32(SPARK_RING_SLOTS, spark_ring_pop(&ring, out, SPARK_RING_SLOTS, &lost));
    TEST_ASSERT_EQUAL_UINT32(2u, lost);
    TEST_ASSERT_EQUAL_UINT32(0u, out[0]); /* unread stamps are never overwritten */
    TEST_ASSERT_EQUAL_UINT32(SPARK_RING_SLOTS - 1u, out[SPARK_RING_SLOTS - 1u]);
    (void)spark_ring_pop(&ring, out, 1u, &lost);
    TEST_ASSERT_EQUAL_UINT32(0u, lost); /* reported once */
}

static void test_the_indices_wrap_around_many_times(void)
{
    uint32_t out[4];
    uint32_t lost = 0u;
    for (uint32_t i = 0u; i < (SPARK_RING_SLOTS * 5u); i++) {
        TEST_ASSERT_TRUE(spark_ring_push(&ring, i));
        TEST_ASSERT_EQUAL_UINT32(1u, spark_ring_pop(&ring, out, 4u, &lost));
        TEST_ASSERT_EQUAL_UINT32(i, out[0]);
    }
}

static void test_the_host_fake_is_not_configured_until_init(void)
{
    uint32_t out[4];
    uint32_t lost = 5u;
    TEST_ASSERT_FALSE(spark_host_pulse(1u)); /* the capture is not started */
    TEST_ASSERT_EQUAL_UINT32(0u, hal_spark_tick_hz());
    spark_host_set_configured(false);
    TEST_ASSERT_FALSE(hal_spark_init());
    TEST_ASSERT_EQUAL_UINT32(0u, hal_spark_read(out, 4u, &lost));
    TEST_ASSERT_EQUAL_UINT32(0u, lost);
    spark_host_set_configured(true);
    TEST_ASSERT_TRUE(hal_spark_init());
    TEST_ASSERT_EQUAL_UINT32(1000000u, hal_spark_tick_hz());
    TEST_ASSERT_TRUE(spark_host_pulse(77u));
    TEST_ASSERT_EQUAL_UINT32(1u, hal_spark_read(out, 4u, &lost));
    TEST_ASSERT_EQUAL_UINT32(77u, out[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_stamps_come_out_in_order);
    RUN_TEST(test_a_full_ring_drops_the_new_stamp_and_counts_it_once);
    RUN_TEST(test_the_indices_wrap_around_many_times);
    RUN_TEST(test_the_host_fake_is_not_configured_until_init);
    return UNITY_END();
}
