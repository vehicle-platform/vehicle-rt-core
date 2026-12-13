/*
 * The microSD card of the ride log on SDMMC1 (D-154): the H743 port of hal/sd_block.h. QM; used by
 * the log task only (through hal/fatfs). Not generated. Built with RTCORE_LOG_CARD.
 */
#ifndef SD_BLOCK_SDMMC_H
#define SD_BLOCK_SDMMC_H

#ifdef __cplusplus
extern "C" {
#endif

/* Boot, before osKernelStart(): SDMMC1 kernel clock and pins (HAL_SD_MspInit()). The shared RCC and
 * GPIO registers are written here once and not later from the log task. The card is not touched. */
void sd_block_sdmmc_boot(void);

#ifdef __cplusplus
}
#endif

#endif /* SD_BLOCK_SDMMC_H */
