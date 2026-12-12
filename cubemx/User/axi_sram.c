/*
 * Boot-time clear of the AXI SRAM section (T13c slice 2), see axi_sram.ld.
 *
 * AXI SRAM has ECC over 64-bit words (AN5342): a word must be written whole once before it is read
 * or partly written. The stores go through a volatile 64-bit pointer, so no build turns the loop
 * into memset() (byte stores in newlib-nano); tools/check_dma_init.py checks the linked images.
 */
#include "axi_sram.h"

#include "main.h"

#include <stdint.h>

/* Reserved identifiers: linker-defined symbols of User/axi_sram.ld, see DEV-008. */
/* cppcheck-suppress misra-c2012-21.2 ; DEV-008: linker-defined symbol of User/axi_sram.ld */
extern uint64_t __axi_bss_start[];
/* cppcheck-suppress misra-c2012-21.2 ; DEV-008: linker-defined symbol of User/axi_sram.ld */
extern uint64_t __axi_bss_end[];

void axi_sram_init(void)
{
    const uint32_t words = ((uint32_t)__axi_bss_end - (uint32_t)__axi_bss_start) / (uint32_t)sizeof(uint64_t);
    volatile uint64_t *const word = __axi_bss_start;

    for (uint32_t i = 0U; i < words; i++) {
        word[i] = 0U;
    }
    __DSB();
}
