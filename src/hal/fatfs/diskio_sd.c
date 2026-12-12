/*
 * FatFs disk interface on hal/sd_block.h: drive 0 is the microSD card. hal/fatfs/log_store_fatfs.c
 * starts the card itself before it mounts, so disk_initialize() only reports the state.
 */
#include "hal/fatfs/diskio_sd.h"
#include "hal/sd_block.h"

#include "diskio.h"

#include <stddef.h>

static uint32_t sector_count; /* 0: no card */

bool diskio_sd_start(void)
{
    uint32_t sectors = 0u;
    sector_count = hal_sd_init(&sectors) ? sectors : 0u;
    return sector_count != 0u;
}

DSTATUS disk_status(BYTE pdrv)
{
    return ((pdrv == 0u) && (sector_count != 0u)) ? (DSTATUS)0u : (DSTATUS)STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    return disk_status(pdrv);
}

/* A corrupt file system can ask for any sector: the bound is checked here. */
static bool in_range(DWORD sector, UINT count)
{
    return (count != 0u) && (sector < sector_count) && (count <= (sector_count - sector));
}

DRESULT disk_read(BYTE pdrv, BYTE* buff, DWORD sector, UINT count)
{
    DRESULT result = RES_PARERR;
    if ((pdrv == 0u) && in_range(sector, count)) {
        result = hal_sd_read(buff, sector, count) ? RES_OK : RES_ERROR;
    }
    return result;
}

DRESULT disk_write(BYTE pdrv, const BYTE* buff, DWORD sector, UINT count)
{
    DRESULT result = RES_PARERR;
    if ((pdrv == 0u) && in_range(sector, count)) {
        result = hal_sd_write(buff, sector, count) ? RES_OK : RES_ERROR;
    }
    return result;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void* buff)
{
    DRESULT result = RES_PARERR;
    if (pdrv == 0u) {
        if (cmd == (BYTE)CTRL_SYNC) {
            result = RES_OK; /* hal_sd_write() returns after the card has programmed the data */
#if defined(RTCORE_FATFS_MKFS)
        } else if (cmd == (BYTE)GET_SECTOR_COUNT) {
            // cppcheck-suppress misra-c2012-11.5 ; DEV-009: the FatFs interface passes a void pointer
            *(DWORD*)buff = sector_count;
            result = RES_OK;
        } else if (cmd == (BYTE)GET_BLOCK_SIZE) {
            // cppcheck-suppress misra-c2012-11.5 ; DEV-009: the FatFs interface passes a void pointer
            *(DWORD*)buff = 1u;
            result = RES_OK;
#else
            (void)buff;
#endif
        } else {
            /* not used by this configuration */
        }
    }
    return result;
}
