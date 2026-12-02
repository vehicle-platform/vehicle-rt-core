/*
 * L0 tests for hal/mpu_rasr (pure ARMv7-M MPU RASR encoding): the DMA buffer region (region 1 of
 * cubemx/Src/main.c: 16 KiB, Normal non-cacheable, TEX 1, S 1, full access, XN) and the CubeMX
 * background region (region 0: 4 GiB, no access, SRD 0x87, TEX 0, S 1, XN).
 */
#include "hal/mpu_rasr.h"

#include <stdint.h>
#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

static void test_dma_region_rasr(void)
{
    /* XN | AP full (3) | TEX 1 | S | no C, no B | SRD 0 | SIZE 13 (16 KiB) | enable */
    TEST_ASSERT_EQUAL_HEX32(0x130C001Bu, mpu_rasr(1u, 3u, 1u, 1u, 0u, 0u, 0x00u, 13u));
}

static void test_background_region_rasr(void)
{
    /* XN | no access | TEX 0 | S | SRD 0x87 | SIZE 31 (4 GiB) | enable */
    TEST_ASSERT_EQUAL_HEX32(0x1004873Fu, mpu_rasr(1u, 0u, 0u, 1u, 0u, 0u, 0x87u, 31u));
}

static void test_each_field_lands_on_its_bit(void)
{
    TEST_ASSERT_EQUAL_HEX32(0x00010001u, mpu_rasr(0u, 0u, 0u, 0u, 0u, 1u, 0u, 0u)); /* B */
    TEST_ASSERT_EQUAL_HEX32(0x00020001u, mpu_rasr(0u, 0u, 0u, 0u, 1u, 0u, 0u, 0u)); /* C */
    TEST_ASSERT_EQUAL_HEX32(0x00040001u, mpu_rasr(0u, 0u, 0u, 1u, 0u, 0u, 0u, 0u)); /* S */
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_dma_region_rasr);
    RUN_TEST(test_background_region_rasr);
    RUN_TEST(test_each_field_lands_on_its_bit);
    return UNITY_END();
}
