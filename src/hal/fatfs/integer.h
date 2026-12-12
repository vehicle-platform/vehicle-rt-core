/*
 * Integer types of FatFs, in place of its own integer.h: that one takes `unsigned long` for DWORD,
 * which has 64 bits on the host, and FatFs needs exactly 32. The names are FatFs's.
 */
#ifndef HAL_FATFS_INTEGER_H
#define HAL_FATFS_INTEGER_H

#include <stdint.h>

typedef int INT;
typedef unsigned int UINT;
typedef uint8_t BYTE;
typedef int16_t SHORT;
typedef uint16_t WORD;
typedef uint16_t WCHAR;
typedef int32_t LONG;
typedef uint32_t DWORD;
typedef uint64_t QWORD;

#endif /* HAL_FATFS_INTEGER_H */
