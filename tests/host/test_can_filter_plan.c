/*
 * L0 tests for hal/can_filter_plan (T13b): exact-match elements in list order, FIFO routing,
 * disabled remainder semantics, and every refusal. IDs come from the generated headers.
 */
#include "hal/can_filter_plan.h"
#include "platform.h"
#include "platform_uds.h"
#include "vehicle_cl250.h"

#include <stddef.h>
#include <stdint.h>
#include <unity.h>

#define STD_CAP 28u
#define EXT_CAP 8u

void setUp(void) {}
void tearDown(void) {}

static void test_plan_keeps_order_and_routes_fifos(void)
{
    const can_port_filter_t f[3] = {
        {PLATFORM_VEHICLE_SPEED_FRAME_ID, false, CAN_PORT_FIFO0},
        {PLATFORM_VEHICLE_ENGINE_FRAME_ID, false, CAN_PORT_FIFO1},
        {PLATFORM_HEARTBEAT_SAFETY_FRAME_ID, false, CAN_PORT_FIFO0},
    };
    can_filter_plan_t plan;

    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_filter_plan_build(f, 3u, STD_CAP, EXT_CAP, true, &plan));
    TEST_ASSERT_EQUAL_UINT32(3u, plan.std_used);
    TEST_ASSERT_EQUAL_UINT32(PLATFORM_VEHICLE_SPEED_FRAME_ID, plan.std[0].id);
    TEST_ASSERT_EQUAL_UINT32(CAN_FILTER_CFG_FIFO0, plan.std[0].config);
    TEST_ASSERT_EQUAL_UINT32(PLATFORM_VEHICLE_ENGINE_FRAME_ID, plan.std[1].id);
    TEST_ASSERT_EQUAL_UINT32(CAN_FILTER_CFG_FIFO1, plan.std[1].config);
    TEST_ASSERT_EQUAL_UINT32(PLATFORM_HEARTBEAT_SAFETY_FRAME_ID, plan.std[2].id);
}

static void test_empty_list_is_a_valid_plan(void)
{
    can_filter_plan_t plan;
    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_filter_plan_build(NULL, 0u, STD_CAP, EXT_CAP, false, &plan));
    TEST_ASSERT_EQUAL_UINT32(0u, plan.std_used);
}

static void test_max_filters_fit(void)
{
    can_port_filter_t f[CAN_PORT_MAX_FILTERS];
    can_filter_plan_t plan;
    uint32_t i;

    for (i = 0u; i < CAN_PORT_MAX_FILTERS; i++) {
        f[i].id = 0x100u + i;
        f[i].extended = false;
        f[i].fifo = CAN_PORT_FIFO0;
    }
    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_filter_plan_build(f, CAN_PORT_MAX_FILTERS, STD_CAP, EXT_CAP, false, &plan));
    TEST_ASSERT_EQUAL_UINT32(CAN_PORT_MAX_FILTERS, plan.std_used);
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG,
                      can_filter_plan_build(f, CAN_PORT_MAX_FILTERS + 1u, STD_CAP, EXT_CAP, false, &plan));
    TEST_ASSERT_EQUAL_UINT32(0u, plan.std_used);
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG,
                      can_filter_plan_build(f, CAN_PORT_MAX_FILTERS, CAN_PORT_MAX_FILTERS - 1u, EXT_CAP, false, &plan));
}

static void test_refusals_leave_an_empty_plan(void)
{
    const can_port_filter_t dup[2] = {{0x81u, false, CAN_PORT_FIFO0}, {0x81u, false, CAN_PORT_FIFO1}};
    const can_port_filter_t ext_bad[1] = {{0x20000000u, true, CAN_PORT_FIFO0}};
    const can_port_filter_t big[1] = {{0x800u, false, CAN_PORT_FIFO0}};
    const can_port_filter_t f1[1] = {{0x81u, false, CAN_PORT_FIFO1}};
    const can_port_filter_t badfifo[1] = {{0x81u, false, (can_port_fifo_t)7}};
    can_filter_plan_t plan;

    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(dup, 2u, STD_CAP, EXT_CAP, true, &plan));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(ext_bad, 1u, STD_CAP, EXT_CAP, true, &plan));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(big, 1u, STD_CAP, EXT_CAP, true, &plan));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(f1, 1u, STD_CAP, EXT_CAP, false, &plan));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(badfifo, 1u, STD_CAP, EXT_CAP, true, &plan));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(NULL, 1u, STD_CAP, EXT_CAP, true, &plan));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(f1, 1u, STD_CAP, EXT_CAP, true, NULL));
    TEST_ASSERT_EQUAL_UINT32(0u, plan.std_used);
}

static void test_extended_ids_go_to_their_own_list(void)
{
    const can_port_filter_t f[3] = {
        {VEHICLE_CL250_RESPONSE_ID, true, CAN_PORT_FIFO0},
        {PLATFORM_VEHICLE_SPEED_FRAME_ID, false, CAN_PORT_FIFO0},
        {VEHICLE_CL250_REQUEST_ID, true, CAN_PORT_FIFO0},
    };
    can_filter_plan_t plan;

    TEST_ASSERT_EQUAL(CAN_PORT_OK, can_filter_plan_build(f, 3u, STD_CAP, EXT_CAP, false, &plan));
    TEST_ASSERT_EQUAL_UINT32(1u, plan.std_used);
    TEST_ASSERT_EQUAL_UINT32(2u, plan.ext_used);
    TEST_ASSERT_EQUAL_UINT32(VEHICLE_CL250_RESPONSE_ID, plan.ext[0].id);
    TEST_ASSERT_EQUAL_UINT32(VEHICLE_CL250_REQUEST_ID, plan.ext[1].id);
    /* The same value in the other format is not a duplicate. */
    {
        const can_port_filter_t g[2] = {{0x81u, false, CAN_PORT_FIFO0}, {0x81u, true, CAN_PORT_FIFO0}};
        TEST_ASSERT_EQUAL(CAN_PORT_OK, can_filter_plan_build(g, 2u, STD_CAP, EXT_CAP, false, &plan));
    }
}

static void test_capacity_per_format(void)
{
    const can_port_filter_t e[1] = {{VEHICLE_CL250_RESPONSE_ID, true, CAN_PORT_FIFO0}};
    const can_port_filter_t s[1] = {{0x81u, false, CAN_PORT_FIFO0}};
    can_filter_plan_t plan;

    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(e, 1u, STD_CAP, 0u, false, &plan));
    TEST_ASSERT_EQUAL(CAN_PORT_ERR_ARG, can_filter_plan_build(s, 1u, 0u, EXT_CAP, false, &plan));
    TEST_ASSERT_EQUAL_UINT32(0u, plan.ext_used);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_plan_keeps_order_and_routes_fifos);
    RUN_TEST(test_empty_list_is_a_valid_plan);
    RUN_TEST(test_max_filters_fit);
    RUN_TEST(test_refusals_leave_an_empty_plan);
    RUN_TEST(test_extended_ids_go_to_their_own_list);
    RUN_TEST(test_capacity_per_format);
    return UNITY_END();
}
