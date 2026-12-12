#ifndef TESTS_RAM_SD_H
#define TESTS_RAM_SD_H

/*
 * hal/sd_block.h on a RAM disk, with power cuts (test_log_store_fatfs).
 *
 * A cut is a number of sector writes after which the power is gone: a random part of the sectors of
 * the running write arrives (a card may program them in any order), one of them may be torn (first
 * bytes new, the rest old), and every later call fails until ram_sd_power_on().
 * Not modelled: a card that damages sectors it was not writing.
 */

#include <stdbool.h>
#include <stdint.h>

#define RAM_SD_SECTORS 540672u /* 264 MiB: just enough clusters of 4 KiB for FAT32 */

/* An empty (all-zero) disk, power on, no cut planned. */
void ram_sd_reset(void);
/* The power fails during the n-th sector write from now on (n from 1). seed: what arrives. */
void ram_sd_cut_after(uint32_t n, uint32_t seed);
void ram_sd_power_on(void);
bool ram_sd_is_cut(void);
/* Card pulled out: every call fails until it is back. */
void ram_sd_remove(bool removed);
/* Sector writes since the last reset. */
uint32_t ram_sd_writes(void);
/* The lowest sector written since the last call: below the data area means file system data. */
uint32_t ram_sd_lowest_write(void);
/* The stored bytes of a sector, for checks that do not go through FatFs. */
uint8_t* ram_sd_sector(uint32_t lba);

#endif /* TESTS_RAM_SD_H */
