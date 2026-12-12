#include "hal/host/log_store_host.h"

#include <stddef.h>
#include <stdio.h>

#define PATH_MAX_LEN 512

static const char* store_dir;
static FILE* file;
static uint32_t fail_opens;
static uint32_t fail_writes;

void log_store_host_use(const char* dir)
{
    hal_log_store_close();
    store_dir = dir;
    fail_opens = 0u;
    fail_writes = 0u;
}

void log_store_host_fail_opens(uint32_t n)
{
    fail_opens = n;
}

void log_store_host_fail_writes(uint32_t n)
{
    fail_writes = n;
}

uint32_t log_store_host_open_count(void)
{
    return (file != NULL) ? 1u : 0u;
}

bool hal_log_store_open(uint32_t* session)
{
    if (fail_opens > 0u) {
        fail_opens--;
        return false;
    }
    if ((store_dir == NULL) || (file != NULL)) {
        return false;
    }
    for (uint32_t n = 1u; n < 100000u; n++) {
        char path[PATH_MAX_LEN];
        const int len = snprintf(path, sizeof path, "%s/ride_%05u.rlg", store_dir, (unsigned)n);
        if ((len < 0) || ((size_t)len >= sizeof path)) {
            return false;
        }
        file = fopen(path, "wbx"); /* exclusive: the first free number */
        if (file != NULL) {
            *session = n;
            return true;
        }
    }
    return false;
}

bool hal_log_store_write(const uint8_t* block, uint32_t len)
{
    if (fail_writes > 0u) {
        fail_writes--;
        return false;
    }
    return (file != NULL) && (fwrite(block, 1u, len, file) == len) && (fflush(file) == 0);
}

void hal_log_store_close(void)
{
    if (file != NULL) {
        (void)fclose(file);
        file = NULL;
    }
}
