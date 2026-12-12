/*
 * FatFs R0.12c configuration of the ride log card (D-154 item 5), see third_party/fatfs/README.md.
 * One FAT16/FAT32 volume, 512-byte sectors, short (8.3) names, no heap, one task (the log task).
 * The option names are FatFs's.
 */
#define _FFCONF 68300 /* revision of ff.h this file belongs to */

#define _FS_READONLY 0
#define _FS_MINIMIZE 0
#define _USE_STRFUNC 0
#define _USE_FIND 0
#if defined(RTCORE_FATFS_MKFS) /* the host tests format their RAM disk; the image never formats a card */
#define _USE_MKFS 1
#else
#define _USE_MKFS 0
#endif
#define _USE_FASTSEEK 0
#define _USE_EXPAND 1
#define _USE_CHMOD 0
#define _USE_LABEL 0
#define _USE_FORWARD 0

#define _CODE_PAGE 1 /* ASCII only, no conversion table */
#define _USE_LFN 0   /* 8.3 names: no long-name buffer, no heap */
#define _MAX_LFN 12
#define _LFN_UNICODE 0
#define _STRF_ENCODE 0
#define _FS_RPATH 0

#define _VOLUMES 1
#define _STR_VOLUME_ID 0
#define _MULTI_PARTITION 0
#define _MIN_SS 512
#define _MAX_SS 512
#define _USE_TRIM 0
#define _FS_NOFSINFO 0

#define _FS_TINY 1 /* one sector buffer, in the FATFS object */
#define _FS_EXFAT 0
#define _FS_NORTC 1 /* no clock on the node: every file gets this fixed date */
#define _NORTC_MON 1
#define _NORTC_MDAY 1
#define _NORTC_YEAR 2026
#define _FS_LOCK 0
#define _FS_REENTRANT 0
#define _FS_TIMEOUT 1000
#define _SYNC_t int
