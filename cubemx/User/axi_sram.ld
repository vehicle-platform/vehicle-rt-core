/*
 * AXI SRAM section of the QM data (T13c slice 2). Not generated; added in front of the main script
 * by cubemx/CMakeLists.txt, for the reasons given in User/dma_buffer.ld (INSERT, explicit address).
 *
 * D-088 item 2: the derived-signal block (features/derived and services/derived_inputs) stays out
 * of DTCM, which is kept for the EKF, the kernel and the main stack. The two modules are portable
 * code, so they are placed by object file here instead of by an attribute in the source. The
 * ASSERTs fail the link when a rename stops a pattern from matching (the data would silently fall
 * back into .bss, in DTCM).
 *
 * The stack of the derived task (RTCORE_AXI_STACK, User/axi_sram.h) comes first, at the first byte
 * of AXI SRAM: stacks grow down and 0x20020000 to 0x23FFFFFF is reserved (RM0433 memory map), so an
 * overflow leaves the RAM and faults instead of overwriting the control blocks of the safety tasks.
 * This holds for the derived stack only: the vibration task stack (.axi_stack_vib, RTCORE_VIB) sits
 * behind it, so its overflow grows into another QM stack with no guard (QM to QM; FreeRTOS stack
 * check method 2 catches it only at a context switch).
 *
 * NOLOAD and outside .bss: axi_sram_init() (User/axi_sram.c) zeroes the section once at boot, in
 * 64-bit stores (the ECC word of AXI SRAM, AN5342).
 */
SECTIONS
{
  .axi_bss 0x24000000 (NOLOAD) :
  {
    __axi_bss_start = .;
    *(.axi_stack)
    . = ALIGN(8);
    __axi_stack_end = .;
    *(.axi_stack_log)
    . = ALIGN(8);
    __axi_log_stack_end = .;
    *(.axi_stack_vib)
    . = ALIGN(8);
    __axi_vib_stack_end = .;
    *features/derived/*(.bss .bss.* COMMON)
    __axi_derived_end = .;
    *services/derived_inputs.c*(.bss .bss.* COMMON)
    __axi_derived_inputs_end = .;
    /* The ride log (D-154), QM: the writer's state, and with RTCORE_LOG_CARD FatFs and the driver. */
    *services/log.c*(.bss .bss.* COMMON)
    /* The vibration task (T88, D-156, RTCORE_VIB), QM: the two feature cores, the spark core, the snapshot. */
    *features/vibration/vib_task.c*(.bss .bss.* COMMON)
    *hal/fatfs/*(.bss .bss.* COMMON)
    *third_party/fatfs/*(.bss .bss.* COMMON)
    *sd_block_sdmmc.c*(.bss .bss.* COMMON)
    . = ALIGN(32);
    *(.axi_data)
    . = ALIGN(8);
    __axi_bss_end = .;
  }
}
INSERT AFTER .bss;

ASSERT(__axi_bss_start == 0x24000000, "axi_bss: not at the start of AXI SRAM")
/* DERIVED_TASK_STACK_WORDS (User/rt_tasks.c) x 4: exactly one object in .axi_stack. */
ASSERT((__axi_stack_end - __axi_bss_start) == 0x1000, "axi_bss: .axi_stack is not exactly the derived task stack")
/* LOG_TASK_STACK_WORDS x 4 with RTCORE_LOG_CARD, else nothing. Above the derived stack: the log task is
 * QM too, so its overflow reaches another QM stack first. tools/check_log_card_layout.py checks the linked image. */
ASSERT((__axi_log_stack_end - __axi_stack_end) == 0x1000 || __axi_log_stack_end == __axi_stack_end,
       "axi_bss: .axi_stack_log is not exactly the log task stack")
/* VIB_TASK_STACK_WORDS x 4 with RTCORE_VIB, else nothing. Above the log task's stack (all QM). */
ASSERT((__axi_vib_stack_end - __axi_log_stack_end) == 0x1000 || __axi_vib_stack_end == __axi_log_stack_end,
       "axi_bss: .axi_stack_vib is not exactly the vibration task stack")
ASSERT(__axi_derived_end > __axi_vib_stack_end, "axi_bss: no features/derived data matched (D-088 item 2)")
ASSERT(__axi_derived_inputs_end > __axi_derived_end, "axi_bss: no services/derived_inputs data matched (D-088 item 2)")
ASSERT(__axi_bss_end <= 0x24080000, "axi_bss: exceeds AXI SRAM (512 KiB)")
