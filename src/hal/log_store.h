#ifndef HAL_LOG_STORE_H
#define HAL_LOG_STORE_H

/*
 * Block store of the ride log (D-045): one append-only file per session on the microSD card.
 * Only services/log includes this header, and only the log task calls it: every call may block
 * for as long as the card does (hundreds of ms), which is why that task has the lowest priority.
 * Host port: hal/host/log_store_host (plain files). Card port: hal/fatfs/log_store_fatfs.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Creates the file of a new session and gives its number, which differs from every session
 * already on the card. False: no card, card full, or an I/O error (nothing is open then). */
bool hal_log_store_open(uint32_t* session);

/* Appends one block (every block of a file has the same size) and has it on the card when it returns. False on any error. */
bool hal_log_store_write(const uint8_t* block, uint32_t len);

/* True if a file is open and has no room for another block: the caller closes it and opens the next. */
bool hal_log_store_full(void);

/* Closes the open session. Safe to call when none is open. */
void hal_log_store_close(void);

#ifdef __cplusplus
}
#endif

#endif /* HAL_LOG_STORE_H */
