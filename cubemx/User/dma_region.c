/*
 * DMA buffer region: clock, ECC initialisation and MPU read-back (T13a). See dma_region.h.
 *
 * MPU attribute choice for region 1 (ARMv7-M MPU, RM0433 / PM0253 "Cortex-M7 MPU", AN4838
 * "Managing memory protection unit in STM32 MCUs", AN4839 "Level 1 cache on STM32F7 and STM32H7"):
 *
 *   TEX = 0b001, C = 0, B = 0   Normal memory, outer and inner NON-CACHEABLE (AN4838 table of
 *                               TEX/C/B encodings). The reset memory map treats SRAM as Normal
 *                               write-back write-allocate; with the D-cache on, a DMA write would
 *                               stay invisible behind a stale cache line (AN4839, "cache coherency
 *                               with DMA"). Non-cacheable removes the need for clean/invalidate
 *                               on every transfer. Device or Strongly-ordered would also work,
 *                               but would forbid unaligned and exclusive accesses and cost speed.
 *   S   = 1                     Shareable. On the Cortex-M7 a Normal non-cacheable region is
 *                               always treated as shareable and the bit is ignored; it is set so
 *                               the region stays correct if the attributes are ever changed to
 *                               cacheable (a shared DMA buffer must be shareable) and so the
 *                               read-back value is unambiguous.
 *   AP  = 0b011 (full access)   Privileged and unprivileged read/write: the image runs privileged
 *                               only today and a future unprivileged task must reach its buffer.
 *   XN  = 1                     Execute never: a data buffer is never code.
 *   SRD = 0                     All 8 sub-regions enabled: the region is exactly the 16 KiB
 *                               section, no sub-region games.
 *   SIZE = 13 (2^14 = 16 KiB)   Power of two, base 0x30000000 aligned to it.
 *
 * Cache policy: the image enables neither the I-cache nor the D-cache yet (Src/main.c has no
 * SCB_Enable*Cache). The caches must be enabled only AFTER MPU_Config(), which is the first call
 * of main() after the reset-cause capture; this region makes that enabling safe for DMA buffers.
 */
#include "dma_region.h"

#include "hal/mpu_rasr.h"
#include "main.h"

#include <stdint.h>

/* The linker fragment (User/dma_buffer.ld) defines the section start; nothing else is linked here.
 * Reserved identifier: see DEV-008. */
/* cppcheck-suppress misra-c2012-21.2 ; DEV-008: linker-defined symbol of User/dma_buffer.ld */
extern uint32_t __dma_buffer_start[];

/* Compile-time checks of the constants (MPU rules and the D2 SRAM1 bounds, RM0433). */
_Static_assert((RTCORE_DMA_REGION_SIZE & (RTCORE_DMA_REGION_SIZE - 1UL)) == 0UL,
               "the MPU region size must be a power of two");
_Static_assert(RTCORE_DMA_REGION_SIZE >= 32UL, "the ARMv7-M MPU minimum region size is 32 bytes");
_Static_assert((RTCORE_DMA_REGION_BASE % RTCORE_DMA_REGION_SIZE) == 0UL,
               "the MPU region base must be aligned to the region size");
_Static_assert(RTCORE_DMA_REGION_BASE >= 0x30000000UL, "the region must start in D2 SRAM1");
_Static_assert((RTCORE_DMA_REGION_BASE + RTCORE_DMA_REGION_SIZE) <= 0x30020000UL,
               "the region must lie inside D2 SRAM1 (128 KiB, clock gated by D2SRAM1EN)");
_Static_assert((RTCORE_DMA_REGION_SIZE % RTCORE_CACHE_LINE) == 0UL, "whole cache lines");
/* The size encoding used below is the size in the header. This does not read the .ioc: the generated
 * MPU_Config is compared with these values by the boot-time register read-back and by
 * tools/check_dma_region.py. */
_Static_assert((1UL << (RTCORE_DMA_MPU_SIZE_FIELD + 1UL)) == RTCORE_DMA_REGION_SIZE,
               "RTCORE_DMA_MPU_SIZE_FIELD does not encode RTCORE_DMA_REGION_SIZE");
/* The CMSIS macro gives the value pinned by tests/host/test_mpu_rasr.c for mpu_rasr(). */
_Static_assert(ARM_MPU_RASR(1U, ARM_MPU_AP_FULL, 1U, 1U, 0U, 0U, 0U, ARM_MPU_REGION_SIZE_16KB) ==
                   0x130C001BU,
               "the CMSIS MPU RASR for the DMA region differs from the pinned encoding");

/* MPU_CTRL the generated MPU_Config leaves: ENABLE + PRIVDEFENA (MPU_PRIVILEGED_DEFAULT), and
 * HFNMIENA = 0 (the MPU is off in HardFault/NMI/FAULTMASK handlers). */
#define MPU_CTRL_EXPECTED (MPU_CTRL_ENABLE_Msk | MPU_CTRL_PRIVDEFENA_Msk)

/* Region 0, the CubeMX background region: 4 GiB at 0, no access, SRD 0x87, TEX 0, S 1, XN. */
#define BG_REGION_RASR_SRD 0x87U
#define BG_REGION_SIZE_FIELD 31U

uint32_t dma_region_expected_rasr(void)
{
    return mpu_rasr(1U, ARM_MPU_AP_FULL, 1U, 1U, 0U, 0U, 0U, RTCORE_DMA_MPU_SIZE_FIELD);
}

static bool mpu_region_is(uint32_t region, uint32_t base, uint32_t rasr)
{
    MPU->RNR = region;
    __DSB();
    const uint32_t rbar = MPU->RBAR;
    const uint32_t rasr_rb = MPU->RASR;
    return ((rbar & MPU_RBAR_ADDR_Msk) == base) && (rasr_rb == rasr);
}

bool dma_region_init(void)
{
    /* The D2 SRAM clocks are off after reset (RCC_AHB2ENR reset value 0): enable SRAM1 only. */
    __HAL_RCC_D2SRAM1_CLK_ENABLE();
    (void)RCC->AHB2ENR;

    /* The MPU must be exactly as MPU_Config left it before any DMA is started. */
    if ((MPU->CTRL != MPU_CTRL_EXPECTED) ||
        !mpu_region_is(0UL, 0UL, mpu_rasr(1U, 0U, 0U, 1U, 0U, 0U, BG_REGION_RASR_SRD, BG_REGION_SIZE_FIELD)) ||
        !mpu_region_is(RTCORE_DMA_MPU_REGION, RTCORE_DMA_REGION_BASE, dma_region_expected_rasr())) {
        return false;
    }

    /* ECC RAM: write every 32-bit word once before it is read (RM0433, RAM ECC). The stores go
     * through a volatile pointer so that no build turns the loop into memset(), which newlib-nano
     * does byte-wise (strb): partial-word writes to ECC RAM are read-modify-write. The region is
     * non-cacheable (checked above), so the writes reach the SRAM immediately. The objdump gate
     * tools/check_dma_init.py checks the Debug and Release images for this. */
    volatile uint32_t *word = __dma_buffer_start;
    for (uint32_t i = 0U; i < (RTCORE_DMA_REGION_SIZE / sizeof(uint32_t)); i++) {
        word[i] = 0U;
    }
    __DSB();
    return true;
}
