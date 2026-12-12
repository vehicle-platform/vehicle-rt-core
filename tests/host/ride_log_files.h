#ifndef TESTS_RIDE_LOG_FILES_H
#define TESTS_RIDE_LOG_FILES_H

/* Session files of the host log store in the build directory (RIDE_LOG_DIR), for the log tests. */

#include "services/log_format.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static const char* ride_log_path(unsigned n)
{
    static char path[512];
    (void)snprintf(path, sizeof path, "%s/ride_%05u.rlg", RIDE_LOG_DIR, n);
    return path;
}

static inline void ride_log_clean(void)
{
    for (unsigned n = 1u; n <= 20u; n++) {
        (void)remove(ride_log_path(n));
    }
}

/* Bytes of session n, -1 if there is no such file. */
static inline long ride_log_size(unsigned n)
{
    FILE* const f = fopen(ride_log_path(n), "rb");
    long size = -1;
    if (f != NULL) {
        (void)fseek(f, 0, SEEK_END);
        size = ftell(f);
        (void)fclose(f);
    }
    return size;
}

static inline bool ride_log_block(unsigned n, unsigned index, uint8_t* block)
{
    FILE* const f = fopen(ride_log_path(n), "rb");
    bool ok = false;
    if (f != NULL) {
        ok = (fseek(f, (long)(index * LOG_BLOCK_BYTES), SEEK_SET) == 0) &&
             (fread(block, 1u, LOG_BLOCK_BYTES, f) == LOG_BLOCK_BYTES);
        (void)fclose(f);
    }
    return ok;
}

#endif /* TESTS_RIDE_LOG_FILES_H */
