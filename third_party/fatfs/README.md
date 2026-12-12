# FatFs R0.12c (third party, unmodified)

FAT file system of the ride log card (D-154 item 5). Copied from the STM32CubeH7 firmware package V1.13.0 (`Middlewares/Third_Party/FatFs/src`); `SHA256SUMS` pins the files and CI checks them. Copyright (C) 2017 ChaN, licence in the header of `ff.h`; ST's additions in the package are BSD-3-Clause (`st_license.txt`).

Do not edit these files. Our configuration is `src/hal/fatfs/ffconf.h`, the integer types `src/hal/fatfs/integer.h` (the original's `DWORD` is 64 bits wide on a 64-bit host, so it is left out here), and the disk binding `src/hal/fatfs/diskio_sd.c`. ST's `diskio.c` and `ff_gen_drv.c` are not used. Not under the MISRA check.
