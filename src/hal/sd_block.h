#ifndef HAL_SD_BLOCK_H
#define HAL_SD_BLOCK_H

/*
 * Block device of the microSD card: 512-byte sectors. Used by hal/fatfs only, from the log task.
 * Every call may block for as long as the card is busy, but always ends (a timeout is a failure).
 * H7 port: cubemx/User/sd_block_sdmmc.c. Host tests: a RAM disk with power cuts (tests/host/ram_sd).
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HAL_SD_SECTOR_BYTES 512u

/* Starts the card, again after a card change or an error. Gives its size in sectors. */
bool hal_sd_init(uint32_t* sectors);

/* count sectors from lba. data: 4-byte aligned and, on the H7, in AXI SRAM (the SDMMC1 DMA). */
bool hal_sd_read(uint8_t* data, uint32_t lba, uint32_t count);

/* True only when the card has finished programming: the data survives a power cut. */
bool hal_sd_write(const uint8_t* data, uint32_t lba, uint32_t count);

#ifdef __cplusplus
}
#endif

#endif /* HAL_SD_BLOCK_H */
