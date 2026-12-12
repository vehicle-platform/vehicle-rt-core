#include "services/reset_status.h"

#include "platform_uds.h"

#include <stddef.h>

/* The wire values are the hal/reset_cause.h enumerators. */
_Static_assert(((uint32_t)RESET_CAUSE_UNKNOWN == PLATFORM_UDS_RESET_STATUS_CAUSE_UNKNOWN) &&
                   ((uint32_t)RESET_CAUSE_IWDG == PLATFORM_UDS_RESET_STATUS_CAUSE_IWDG) &&
                   ((uint32_t)RESET_CAUSE_WWDG == PLATFORM_UDS_RESET_STATUS_CAUSE_WWDG) &&
                   ((uint32_t)RESET_CAUSE_LOW_POWER == PLATFORM_UDS_RESET_STATUS_CAUSE_LOW_POWER) &&
                   ((uint32_t)RESET_CAUSE_SOFTWARE == PLATFORM_UDS_RESET_STATUS_CAUSE_SOFTWARE),
               "0xFD04 CAUSE differs from reset_cause_t");
_Static_assert(((uint32_t)RESET_CAUSE_POWER_ON == PLATFORM_UDS_RESET_STATUS_CAUSE_POWER_ON) &&
                   ((uint32_t)RESET_CAUSE_BROWN_OUT == PLATFORM_UDS_RESET_STATUS_CAUSE_BROWN_OUT) &&
                   ((uint32_t)RESET_CAUSE_PIN == PLATFORM_UDS_RESET_STATUS_CAUSE_PIN) &&
                   ((uint32_t)RESET_CAUSE_DOMAIN_STANDBY == PLATFORM_UDS_RESET_STATUS_CAUSE_DOMAIN_STANDBY) &&
                   ((uint32_t)RESET_CAUSE_CPU_RESET == PLATFORM_UDS_RESET_STATUS_CAUSE_CPU_RESET),
               "0xFD04 CAUSE differs from reset_cause_t");
_Static_assert(((uint32_t)RESET_FAULT_NONE == PLATFORM_UDS_RESET_STATUS_FAULT_NONE) &&
                   ((uint32_t)RESET_FAULT_HARD == PLATFORM_UDS_RESET_STATUS_FAULT_HARD) &&
                   ((uint32_t)RESET_FAULT_MEMMANAGE == PLATFORM_UDS_RESET_STATUS_FAULT_MEMMANAGE) &&
                   ((uint32_t)RESET_FAULT_BUS == PLATFORM_UDS_RESET_STATUS_FAULT_BUS) &&
                   ((uint32_t)RESET_FAULT_USAGE == PLATFORM_UDS_RESET_STATUS_FAULT_USAGE),
               "0xFD04 FAULT differs from reset_fault_t");

/* The 0xFD04 record as it goes out; all zeros = no record. */
static uint8_t reset_record[PLATFORM_UDS_DID_RESET_STATUS_LENGTH];

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the tests
void reset_status_init(void)
{
    for (uint32_t i = 0u; i < PLATFORM_UDS_DID_RESET_STATUS_LENGTH; i++) {
        reset_record[i] = 0u;
    }
}

// cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by the H7 task setup (cubemx/User/rt_tasks.c) and the tests
void reset_status_set(const reset_status_t* status)
{
    if (status != NULL) {
        const uint32_t count = (status->unplanned_resets < PLATFORM_UDS_RESET_STATUS_UNPLANNED_RESETS_MAX)
                                   ? status->unplanned_resets
                                   : PLATFORM_UDS_RESET_STATUS_UNPLANNED_RESETS_MAX;
        uint32_t flags = PLATFORM_UDS_RESET_STATUS_RECORD_VALID_MASK;

        if (status->tester_held_off) {
            flags |= PLATFORM_UDS_RESET_STATUS_TESTER_HELD_OFF_MASK;
        }
        if (status->qm_tasks_off) {
            flags |= PLATFORM_UDS_RESET_STATUS_QM_TASKS_OFF_MASK;
        }
        reset_record[PLATFORM_UDS_RESET_STATUS_CAUSE_BYTE] = (uint8_t)status->cause;
        reset_record[PLATFORM_UDS_RESET_STATUS_FAULT_BYTE] = (uint8_t)status->fault;
        reset_record[PLATFORM_UDS_RESET_STATUS_RECORD_VALID_BYTE] = (uint8_t)flags;
        reset_record[PLATFORM_UDS_RESET_STATUS_UNPLANNED_RESETS_BYTE] = (uint8_t)(count >> 8u);
        reset_record[PLATFORM_UDS_RESET_STATUS_UNPLANNED_RESETS_BYTE + 1u] = (uint8_t)(count & 0xFFu);
    }
}

bool reset_status_read(uint8_t* out, uint16_t len)
{
    const bool ok = (out != NULL) && (len == PLATFORM_UDS_DID_RESET_STATUS_LENGTH);

    if (ok) {
        for (uint32_t i = 0u; i < PLATFORM_UDS_DID_RESET_STATUS_LENGTH; i++) {
            out[i] = reset_record[i];
        }
    }
    return ok;
}
