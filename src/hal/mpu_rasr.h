#ifndef HAL_MPU_RASR_H
#define HAL_MPU_RASR_H

/*
 * ARMv7-M MPU region attribute and size register (RASR) encoding (pure, HAL-free, header-only
 * static inline, no heap). cubemx/User/dma_region.c uses it to compute the value the generated
 * MPU_Config must have programmed and compares it with the register read-back; the host test pins
 * the encoding. Layout (ARMv7-M ARM B3.5.9): ENABLE bit 0, SIZE bits 5:1 (region = 2^(SIZE+1)
 * bytes), SRD bits 15:8, B bit 16, C bit 17, S bit 18, TEX bits 21:19, AP bits 26:24, XN bit 28.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline uint32_t mpu_rasr(uint32_t xn, uint32_t ap, uint32_t tex, uint32_t shareable,
                                uint32_t cacheable, uint32_t bufferable, uint32_t srd,
                                uint32_t size_field)
{
    return (xn << 28) | (ap << 24) | (tex << 19) | (shareable << 18) | (cacheable << 17) |
           (bufferable << 16) | (srd << 8) | (size_field << 1) | 1u;
}

#ifdef __cplusplus
}
#endif

#endif /* HAL_MPU_RASR_H */
