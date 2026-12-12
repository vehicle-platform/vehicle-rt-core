#ifndef HAL_FATFS_DISKIO_SD_H
#define HAL_FATFS_DISKIO_SD_H

#include <stdbool.h>

/* Starts the card (again) for the FatFs disk functions. False: no usable card. */
bool diskio_sd_start(void);

#endif /* HAL_FATFS_DISKIO_SD_H */
