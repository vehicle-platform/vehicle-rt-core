/* L0 tests for hal/can_port_layout (T13b): the configuration the FDCAN port accepts. */
#include "hal/can_port_layout.h"

#include <stddef.h>
#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

static can_port_layout_t platform_ok(void)
{
    const can_port_layout_t l = {CAN_PORT_MAX_TX_DEDICATED, 16u, true, true, false};
    return l;
}

static can_port_layout_t vehicle_ok(void)
{
    const can_port_layout_t l = {0u, 0u, true, true, true};
    return l;
}

static void test_shipped_layouts_are_accepted(void)
{
    can_port_layout_t p = platform_ok();
    can_port_layout_t v = vehicle_ok();
    TEST_ASSERT_TRUE(can_port_layout_ok(CAN_PORT_PLATFORM, &p));
    TEST_ASSERT_TRUE(can_port_layout_ok(CAN_PORT_VEHICLE, &v));
}

static void test_platform_rejections(void)
{
    can_port_layout_t l = platform_ok();
    l.tx_buffers = 7u;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, &l));
    l = platform_ok();
    l.tx_buffers = 9u;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, &l));
    l = platform_ok();
    l.tx_fifo_operation = false; /* queue mode */
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, &l));
    l = platform_ok();
    l.tx_elmt_8_bytes = false;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, &l));
    l = platform_ok();
    l.tx_fifo_elements = 0u;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, &l));
    l.tx_fifo_elements = 25u;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, &l));
    l = platform_ok();
    l.bus_monitoring = true;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, &l));
}

static void test_vehicle_rejections(void)
{
    can_port_layout_t l = vehicle_ok();
    l.bus_monitoring = false; /* a transmitting vehicle controller: invariant 1 */
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_VEHICLE, &l));
    l = vehicle_ok();
    l.tx_buffers = 1u;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_VEHICLE, &l));
    l = vehicle_ok();
    l.tx_fifo_elements = 1u;
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_VEHICLE, &l));
}

static void test_bad_arguments(void)
{
    can_port_layout_t p = platform_ok();
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_PLATFORM, NULL));
    TEST_ASSERT_FALSE(can_port_layout_ok(CAN_PORT_COUNT, &p));
}

static void test_vehicle_needs_mon_set_in_cccr(void)
{
    TEST_ASSERT_TRUE(can_port_layout_mon_ok(CAN_PORT_VEHICLE, CAN_PORT_LAYOUT_CCCR_MON));
    TEST_ASSERT_TRUE(can_port_layout_mon_ok(CAN_PORT_VEHICLE, 0xFFFFFFFFu));
    TEST_ASSERT_FALSE(can_port_layout_mon_ok(CAN_PORT_VEHICLE, 0u));
    TEST_ASSERT_FALSE(can_port_layout_mon_ok(CAN_PORT_VEHICLE, 0xFFFFFFFFu & ~CAN_PORT_LAYOUT_CCCR_MON));
    TEST_ASSERT_TRUE(can_port_layout_mon_ok(CAN_PORT_PLATFORM, 0u));
    TEST_ASSERT_FALSE(can_port_layout_mon_ok(CAN_PORT_COUNT, CAN_PORT_LAYOUT_CCCR_MON));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_shipped_layouts_are_accepted);
    RUN_TEST(test_platform_rejections);
    RUN_TEST(test_vehicle_rejections);
    RUN_TEST(test_bad_arguments);
    RUN_TEST(test_vehicle_needs_mon_set_in_cccr);
    return UNITY_END();
}
