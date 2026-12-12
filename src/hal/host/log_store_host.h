#ifndef HAL_HOST_LOG_STORE_HOST_H
#define HAL_HOST_LOG_STORE_HOST_H

/* Host implementation of hal/log_store.h: one file per session in a directory, with faults. */

#include "hal/log_store.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Closes any open file and clears the faults. dir (kept by reference, NULL: no card) must exist;
 * sessions are <dir>/ride_<n>.rlg, n from 1. */
void log_store_host_use(const char* dir);
/* The next n opens / writes fail. */
void log_store_host_fail_opens(uint32_t n);
void log_store_host_fail_writes(uint32_t n);
/* A file is full after n blocks (0: never). */
void log_store_host_max_blocks(uint32_t n);
/* Open sessions right now (0 or 1). */
uint32_t log_store_host_open_count(void);

#ifdef __cplusplus
}
#endif

#endif /* HAL_HOST_LOG_STORE_HOST_H */
