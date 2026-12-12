#include "ram_sd.h"

#include "hal/sd_block.h"

#include <stdlib.h>
#include <string.h>

static uint8_t* disk;
static uint8_t touched[RAM_SD_SECTORS]; /* a reset clears only these sectors */
static bool removed;
static bool cut;
static uint32_t cut_in; /* sector writes left before the cut, 0: none planned */
static uint32_t rng;
static uint32_t writes;
static uint32_t lowest;

static uint32_t next_random(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

void ram_sd_reset(void)
{
    if (disk == NULL) {
        disk = calloc(RAM_SD_SECTORS, HAL_SD_SECTOR_BYTES);
        if (disk == NULL) {
            abort();
        }
    }
    for (uint32_t i = 0u; i < RAM_SD_SECTORS; i++) {
        if (touched[i] != 0u) {
            memset(ram_sd_sector(i), 0, HAL_SD_SECTOR_BYTES);
            touched[i] = 0u;
        }
    }
    removed = false;
    writes = 0u;
    lowest = UINT32_MAX;
    ram_sd_power_on();
}

void ram_sd_cut_after(uint32_t n, uint32_t seed)
{
    cut_in = n;
    rng = (seed * 2654435761u) | 1u;
}

void ram_sd_power_on(void)
{
    cut = false;
    cut_in = 0u;
}

bool ram_sd_is_cut(void)
{
    return cut;
}

void ram_sd_remove(bool is_removed)
{
    removed = is_removed;
}

uint32_t ram_sd_writes(void)
{
    return writes;
}

uint32_t ram_sd_lowest_write(void)
{
    const uint32_t r = lowest;
    lowest = UINT32_MAX;
    return r;
}

uint8_t* ram_sd_sector(uint32_t lba)
{
    return &disk[(size_t)lba * HAL_SD_SECTOR_BYTES];
}

static bool reachable(uint32_t lba, uint32_t count)
{
    return !removed && !cut && (count > 0u) && (lba < RAM_SD_SECTORS) && (count <= RAM_SD_SECTORS - lba);
}

static void store(const uint8_t* data, uint32_t lba, uint32_t len)
{
    memcpy(ram_sd_sector(lba), data, len);
    touched[lba] = 1u;
    lowest = (lba < lowest) ? lba : lowest;
    writes++;
}

bool hal_sd_init(uint32_t* sectors)
{
    *sectors = RAM_SD_SECTORS;
    return !removed && !cut;
}

bool hal_sd_read(uint8_t* data, uint32_t lba, uint32_t count)
{
    const bool ok = reachable(lba, count);
    if (ok) {
        memcpy(data, ram_sd_sector(lba), (size_t)count * HAL_SD_SECTOR_BYTES);
    }
    return ok;
}

bool hal_sd_write(const uint8_t* data, uint32_t lba, uint32_t count)
{
    if (!reachable(lba, count)) {
        return false;
    }
    if ((cut_in != 0u) && (cut_in <= count)) {
        const uint32_t torn = next_random() % count;
        for (uint32_t i = 0u; i < count; i++) {
            const uint32_t len = (i == torn) ? (next_random() % (HAL_SD_SECTOR_BYTES + 1u)) : HAL_SD_SECTOR_BYTES;
            if ((i == torn) || ((next_random() & 1u) != 0u)) {
                store(&data[(size_t)i * HAL_SD_SECTOR_BYTES], lba + i, len);
            }
        }
        cut = true;
        return false;
    }
    cut_in -= (cut_in != 0u) ? count : 0u;
    for (uint32_t i = 0u; i < count; i++) {
        store(&data[(size_t)i * HAL_SD_SECTOR_BYTES], lba + i, HAL_SD_SECTOR_BYTES);
    }
    return true;
}
