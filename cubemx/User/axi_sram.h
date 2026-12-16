/*
 * QM data in AXI SRAM (User/axi_sram.ld, D-088 item 2). Not generated. Red-zone, invariant-8 code
 * (the memory map): no safety-frame or supervision state is here; of the supervised tasks only the
 * comms task touches it, to write the derived hand-over (services/derived_inputs).
 */
#ifndef AXI_SRAM_H
#define AXI_SRAM_H

#ifdef __cplusplus
extern "C" {
#endif

/* The stack of the derived task: the first object of AXI SRAM, so an overflow faults (axi_sram.ld).
 * One object only: a second one would sit below or above it and lose that property. */
#define RTCORE_AXI_STACK __attribute__((section(".axi_stack"), aligned(8)))

/* The stack of the log task, above the derived task's (both QM): an overflow reaches that stack
 * first, not an object of a safety task. One object only. */
#define RTCORE_AXI_LOG_STACK __attribute__((section(".axi_stack_log"), aligned(8)))

/* The stack of the vibration task (RTCORE_VIB), above the log task's: QM next to QM. One object only. */
#define RTCORE_AXI_VIB_STACK __attribute__((section(".axi_stack_vib"), aligned(8)))

/* Buffers of the ride log that the SDMMC1 DMA reads and writes: whole cache lines. */
#define RTCORE_AXI_DATA __attribute__((section(".axi_data"), aligned(32)))
#define AXI_SRAM_BYTES 0x80000u /* 512 KiB (RM0433) */

/* Zeroes the section. Boot, before anything uses it (USER CODE SysInit): the startup code clears
 * only .bss. */
void axi_sram_init(void);

#ifdef __cplusplus
}
#endif

#endif /* AXI_SRAM_H */
