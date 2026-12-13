/*
 * hal/log_store.h for an image without RTCORE_LOG_CARD: no card. There is no log task and the image
 * never calls log_init(), so services/log stays off and nothing reaches this file.
 */
#include "hal/log_store.h"

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/log (own scan unit) */
bool hal_log_store_open(uint32_t *session)
{
    *session = 0u;
    return false;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/log (own scan unit) */
bool hal_log_store_write(const uint8_t *block, uint32_t len)
{
    (void)block;
    (void)len;
    return false;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/log (own scan unit) */
bool hal_log_store_full(void)
{
    return false;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/log (own scan unit) */
void hal_log_store_close(void)
{
    /* nothing is ever open */
}
