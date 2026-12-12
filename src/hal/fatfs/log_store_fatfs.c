/*
 * hal/log_store.h on a FAT32 (or FAT16) card, D-154 item 5: one file per session,
 * R0000001.RLG and up, in the root directory.
 *
 * Open allocates the whole file as one contiguous area and puts the FAT and the directory entry on
 * the card. From then on a block goes straight to its sectors and no file system data is written
 * until the close, so a power cut during a ride cannot damage the file system. The file then keeps
 * its full size, so the end of the data must be readable from the data itself: the first sector
 * after the last block is always zero (the end mark, written BEFORE the block in front of it).
 * Without it, blocks of an older, deleted file with the same session number could follow.
 *
 * After a failed write the file is left as it is: the card may be gone or be another one.
 */
#include "hal/log_store.h"

#include "hal/fatfs/diskio_sd.h"
#include "hal/fatfs/log_store_fatfs.h"
#include "hal/sd_block.h"

#include "diskio.h"
#include "ff.h"

#include <stddef.h>

#define BLOCK_SECTORS (LOG_STORE_BLOCK_BYTES / HAL_SD_SECTOR_BYTES)
#define NAME_DIGITS 7u
#define NAME_BYTES 13u /* R + 7 digits + .RLG + terminator */

_Static_assert((LOG_STORE_BLOCK_BYTES % HAL_SD_SECTOR_BYTES) == 0u, "a block is whole sectors");
_Static_assert((LOG_STORE_FILE_MIN_BLOCKS > 0u) && (LOG_STORE_FILE_MIN_BLOCKS <= LOG_STORE_FILE_BLOCKS),
               "the smallest file holds a block");

static FATFS volume;
static FIL file;
static bool is_open;
static uint32_t first_lba;
static uint32_t file_blocks;    /* allocated */
static uint32_t blocks_written;

/* Not const: the SDMMC1 DMA reads it, so it must be in RAM. */
static uint8_t end_mark[HAL_SD_SECTOR_BYTES];

static void make_name(char* name, uint32_t session)
{
    static const char digits[] = "0123456789";
    static const char suffix[] = ".RLG";
    uint32_t rest = session;
    name[0] = 'R';
    for (uint32_t i = NAME_DIGITS; i > 0u; i--) {
        name[i] = digits[rest % 10u];
        rest /= 10u;
    }
    for (uint32_t i = 0u; i < sizeof suffix; i++) {
        name[1u + NAME_DIGITS + i] = suffix[i];
    }
}

/* The session number of a file name of ours, 0 for any other name. */
static uint32_t session_of(const char* name)
{
    uint32_t n = 0u;
    bool ours = (name[0] == 'R');
    for (uint32_t i = 1u; ours && (i <= NAME_DIGITS); i++) {
        ours = (name[i] >= '0') && (name[i] <= '9');
        if (ours) {
            n = (n * 10u) + ((uint32_t)name[i] - (uint32_t)'0');
        }
    }
    return (ours && (name[NAME_DIGITS + 1u] == '.')) ? n : 0u;
}

/* One more than the highest session on the card. False: unreadable directory, or no number left. */
static bool next_session(uint32_t* session)
{
    DIR dir;
    FILINFO info;
    uint32_t highest = 0u;
    FRESULT r = f_opendir(&dir, "");
    if (r == FR_OK) {
        do { /* ends: FatFs bounds a directory to 65536 entries */
            r = f_readdir(&dir, &info);
            if (r == FR_OK) {
                const uint32_t n = session_of(info.fname);
                highest = (n > highest) ? n : highest;
            }
        } while ((r == FR_OK) && (info.fname[0] != '\0'));
        (void)f_closedir(&dir);
    }
    *session = highest + 1u;
    return (r == FR_OK) && (highest < LOG_STORE_SESSION_MAX);
}

/* One contiguous area of file_blocks blocks.
 *
 * The search starts at the first cluster: started in the middle, f_expand() misses the free area
 * around its start and can take one that wraps from the end of the volume to its beginning.
 * A power cut while the FAT was written can leave an impossible entry, at which every search would
 * stop (FR_INT_ERR) and the card would never take a log again: go on behind its FAT sector. */
static FRESULT expand(void)
{
    const uint32_t entry_bytes = (volume.fs_type == (BYTE)FS_FAT32) ? 4u : 2u;
    const uint32_t entries = HAL_SD_SECTOR_BYTES / entry_bytes;
    FRESULT r = FR_INT_ERR;
    volume.last_clst = 0u;
    for (uint32_t i = 0u; (i <= LOG_STORE_BAD_FAT_SECTORS) && (r == FR_INT_ERR); i++) {
        r = f_expand(&file, (FSIZE_t)file_blocks * LOG_STORE_BLOCK_BYTES, 1u);
        if (r == FR_INT_ERR) { /* the window still holds the FAT sector of that entry */
            volume.last_clst = ((volume.winsect - volume.fatbase) + 1u) * entries;
        }
    }
    return r;
}

/* The full size, or less on a full or fragmented card. */
static bool allocate(void)
{
    FRESULT r = FR_DENIED;
    file_blocks = LOG_STORE_FILE_BLOCKS;
    while ((r == FR_DENIED) && (file_blocks >= LOG_STORE_FILE_MIN_BLOCKS)) {
        r = expand();
        if (r == FR_DENIED) {
            file_blocks /= 4u;
        }
    }
    return r == FR_OK;
}

bool hal_log_store_open(uint32_t* session)
{
    char name[NAME_BYTES];
    uint32_t n = 0u;
    if (is_open || !diskio_sd_start()) {
        return false;
    }
    if ((f_mount(&volume, "", 1u) != FR_OK) || !next_session(&n)) {
        return false;
    }
    make_name(name, n);
    if (f_open(&file, name, (BYTE)FA_WRITE | (BYTE)FA_CREATE_NEW) != FR_OK) {
        return false;
    }
    if (!allocate()) {
        (void)f_close(&file);
        (void)f_unlink(name); /* full card: no empty file per attempt */
        return false;
    }
    first_lba = volume.database + ((file.obj.sclust - 2u) * volume.csize);
    blocks_written = 0u;
    /* The end mark first: the directory entry must not show old data as the file's. */
    is_open = (disk_write(0u, end_mark, first_lba, 1u) == RES_OK) && (f_sync(&file) == FR_OK);
    *session = n;
    return is_open;
}

bool hal_log_store_write(const uint8_t* block, uint32_t len)
{
    bool ok = is_open && (len == LOG_STORE_BLOCK_BYTES) && (blocks_written < file_blocks);
    if (ok) {
        const uint32_t lba = first_lba + (blocks_written * BLOCK_SECTORS);
        if ((blocks_written + 1u) < file_blocks) {
            ok = disk_write(0u, end_mark, lba + BLOCK_SECTORS, 1u) == RES_OK;
        }
        ok = ok && (disk_write(0u, block, lba, BLOCK_SECTORS) == RES_OK);
        if (ok) {
            blocks_written++;
        } else {
            is_open = false; /* nothing more goes to this card before the next open */
        }
    }
    return ok;
}

bool hal_log_store_full(void)
{
    return is_open && (blocks_written >= file_blocks);
}

void hal_log_store_close(void)
{
    if (is_open) {
        /* Gives the unused area back. An error here costs no data: the end mark is on the card. */
        if (f_lseek(&file, (FSIZE_t)blocks_written * LOG_STORE_BLOCK_BYTES) == FR_OK) {
            (void)f_truncate(&file);
        }
        (void)f_close(&file);
        is_open = false;
    }
}
