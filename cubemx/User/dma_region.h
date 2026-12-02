/*
 * DMA-reachable, non-cacheable buffer region of the CubeMX image (T13a). Not generated: survives a
 * regeneration. Red-zone, invariant-8 code (the MPU configuration and the memory map).
 *
 * Rule: every buffer that a DMA stream (DMA1: ADC1, ADC3, TIM3_CH1 today) reads or writes is
 * declared RTCORE_DMA_BUFFER. It then lives in .dma_buffer (User/dma_buffer.ld), which is
 *   1. in D2 SRAM1 at 0x30000000: DMA1 cannot reach DTCM, where .data and .bss are (RM0433);
 *   2. one MPU region (region 1, generated into MPU_Config from the .ioc) that is Normal,
 *      NON-CACHEABLE, so the D-cache never holds a stale copy of what the DMA wrote, and never
 *      writes back over it (AN4839, "Level 1 cache on STM32F7 Series and STM32H7 Series");
 *   3. cleared once at boot by dma_region_init() (ECC RAM).
 * Nothing else may go in this region, and no DMA buffer may go anywhere else.
 *
 * The three constants below exist in four places that must agree: this header, the linker
 * fragment User/dma_buffer.ld, the MPU region in rt-core.ioc / Src/main.c, and the linked image.
 * dma_region_init() reads region 1 back from the MPU registers and goes to the safe state on a
 * mismatch; tools/check_dma_region.py (CI) compares the header, the fragment and the ELF.
 */
#ifndef DMA_REGION_H
#define DMA_REGION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* D2 SRAM1 (AHBSRAM1), RM0433 memory map: 0x30000000, 128 KiB. */
#define RTCORE_DMA_REGION_BASE 0x30000000UL
/* ARMv7-M MPU: the size is a power of two (32 B to 4 GiB) and the base is aligned to it. */
#define RTCORE_DMA_REGION_SIZE 0x4000UL
/* RASR SIZE field of the region: size = 2^(field + 1) (13 -> 16 KiB, MPU_REGION_SIZE_16KB). */
#define RTCORE_DMA_MPU_SIZE_FIELD 13UL
/* The MPU region number in MPU_Config (Src/main.c); region 0 is the CubeMX background region. */
#define RTCORE_DMA_MPU_REGION 1UL

/* Cache line of the Cortex-M7 L1 D-cache: a DMA buffer is aligned to it and a whole number of lines
 * long, so an (optional, future) clean/invalidate on a neighbouring object cannot touch it. */
#define RTCORE_CACHE_LINE 32U

/* Put a DMA buffer into the region: `RTCORE_DMA_BUFFER static uint16_t adc1_buf[64];` */
#define RTCORE_DMA_BUFFER __attribute__((section(".dma_buffer"), aligned(RTCORE_CACHE_LINE)))

/*
 * Enable the D2 SRAM1 clock, zero the region, and verify that MPU region 1 reads back exactly as
 * specified here (base, size, enabled, full access, TEX 1 / C 0 / B 0 / S 1, execute never).
 * Call it after MPU_Config() and before the first DMA start (USER CODE SysInit). On a mismatch it
 * returns false; the caller treats that as fatal (Error_Handler).
 */
bool dma_region_init(void);

/* The MPU RASR value region 1 must have (the single definition of the attribute choice). */
uint32_t dma_region_expected_rasr(void);

#ifdef __cplusplus
}
#endif

#endif /* DMA_REGION_H */
