#ifndef HAL_FATFS_LOG_STORE_FATFS_H
#define HAL_FATFS_LOG_STORE_FATFS_H

/* Sizes of the card port of hal/log_store.h. PROVISIONAL (D-154). */

/* LOG_BLOCK_BYTES of services/log_format.h, which hal/ does not include (checked in the test). */
#define LOG_STORE_BLOCK_BYTES 4096u
/* 100 MiB, about 2 h at the estimated worst-case rate. A longer ride goes on in the next file. */
#define LOG_STORE_FILE_BLOCKS 25600u
/* The smallest file worth opening (1 MiB): below it the card counts as full. */
#define LOG_STORE_FILE_MIN_BLOCKS 256u
/* FAT sectors with an impossible entry (a torn write) that one open skips. */
#define LOG_STORE_BAD_FAT_SECTORS 4u
/* Seven digits in an 8.3 name. */
#define LOG_STORE_SESSION_MAX 9999999u

#endif /* HAL_FATFS_LOG_STORE_FATFS_H */
