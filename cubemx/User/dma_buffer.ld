/*
 * DMA buffer section (T13a). A linker-script fragment that is NOT generated: CubeMX rewrites
 * STM32H743xx_FLASH.ld on every regeneration, so the section lives here and is added with a
 * second -T option (cubemx/CMakeLists.txt). The option must come BEFORE the main script on the
 * command line: ld resolves INSERT only for a script that is read first (read after the main one,
 * it fails with "not found for insert"). Because it is read first, it cannot name the RAM_D2
 * memory region (not declared yet): the section has an explicit address inside RAM_D2 instead, and
 * the ASSERTs below pin that address. INSERT places it after .bss in the main script.
 *
 * Why: .data and .bss sit in DTCM (0x20000000), which DMA1 cannot reach (RM0433, DMA1/DMA2 sit
 * in D2 and see AXI SRAM and the D2 SRAMs; DTCM is a CPU-only TCM). ADC1, ADC3 and TIM3_CH1 use
 * DMA1 streams 0 to 2 (Src/stm32h7xx_hal_msp.c). Every buffer a DMA stream reads or writes must
 * be declared RTCORE_DMA_BUFFER (User/dma_region.h) and so lands here, in D2 SRAM1.
 *
 * The section is exactly one MPU region (cubemx/Src/main.c MPU_Config region 1, from the .ioc):
 * base 0x30000000, size 16 KiB (a power of two), base aligned to the size (ARMv7-M MPU rule,
 * ARMv7-M ARM B3.5.9 / AN4838). The constants below MUST equal RTCORE_DMA_REGION_BASE and
 * RTCORE_DMA_REGION_SIZE in User/dma_region.h; tools/check_dma_region.py (CI) checks the header,
 * this file and the linked image against each other.
 *
 * NOLOAD: no flash image. The startup code clears only .bss, so the buffers are not zeroed
 * by it; dma_region_init() zeroes the whole region once at boot (D2 SRAM has ECC on the H743:
 * a word must be written before it is read, RM0433 "RAM error code correction").
 */
SECTIONS
{
  .dma_buffer 0x30000000 (NOLOAD) :
  {
    __dma_buffer_start = .;
    *(.dma_buffer)
    *(.dma_buffer.*)
    . = ALIGN(4);
    __dma_buffer_used_end = .;
    /* Pad to the full MPU region so no other object can ever share it. A region too small for
     * its contents makes this assignment move the location counter backwards: a link error. */
    . = __dma_buffer_start + 0x4000;
    __dma_buffer_end = .;
  }
}
INSERT AFTER .bss;

ASSERT(__dma_buffer_start == 0x30000000, "dma_buffer: not at the MPU region base (0x30000000)")
ASSERT((__dma_buffer_end - __dma_buffer_start) == 0x4000, "dma_buffer: size is not the 16 KiB MPU region")
ASSERT((__dma_buffer_start & (0x4000 - 1)) == 0, "dma_buffer: base is not aligned to the region size")
ASSERT(__dma_buffer_used_end <= __dma_buffer_end, "dma_buffer: DMA buffers exceed the MPU region")
