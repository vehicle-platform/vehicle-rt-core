#ifndef HAL_CAN_FILTER_PLAN_H
#define HAL_CAN_FILTER_PLAN_H

/*
 * RX acceptance filter plan (pure, HAL-free, no heap; T13b). Turns the receiver list that
 * services/can_if hands to can_port_set_filters() into the standard filter elements of the
 * FDCAN port. The IDs are never named here: they arrive from the can_if receiver table,
 * which gets them from the generated vehicle-defs code (invariant 2).
 *
 * One element per ID (exact match: dual-ID type with both IDs equal), element index = list
 * order within its format (11-bit standard, 29-bit extended; the CL250 vehicle bus uses
 * 29-bit IDs), so the plan is deterministic. A format with capacity 0 (no elements in the
 * image) refuses its IDs. Duplicate (ID, format) entries are refused: they would be two
 * elements for one frame, and the second could route it to the other FIFO. The port disables
 * the elements from `used` up to the capacity so a replaced list never leaves an old filter
 * behind.
 */

#include "hal/can_types.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Element configuration values; equal to the FDCAN SFEC field and the HAL constants
 * FDCAN_FILTER_DISABLE / _TO_RXFIFO0 / _TO_RXFIFO1 (static-asserted in the port). */
#define CAN_FILTER_CFG_DISABLE 0u
#define CAN_FILTER_CFG_FIFO0 1u
#define CAN_FILTER_CFG_FIFO1 2u

typedef struct {
    uint32_t id;
    uint32_t config; /* CAN_FILTER_CFG_* */
} can_filter_elem_t;

typedef struct {
    can_filter_elem_t std[CAN_PORT_MAX_FILTERS]; /* first std_used entries are active */
    can_filter_elem_t ext[CAN_PORT_MAX_FILTERS]; /* first ext_used entries are active */
    uint32_t std_used;
    uint32_t ext_used;
} can_filter_plan_t;

/* Builds the plan for `count` filters. CAN_PORT_ERR_ARG for NULL, count above
 * CAN_PORT_MAX_FILTERS, more IDs of a format than its capacity, an invalid or duplicate ID,
 * or a FIFO1 filter when has_fifo1 is false. On any error both used counts are 0. */
can_port_status_t can_filter_plan_build(const can_port_filter_t* filters, uint32_t count,
                                        uint32_t std_capacity, uint32_t ext_capacity,
                                        bool has_fifo1, can_filter_plan_t* plan);

#ifdef __cplusplus
}
#endif

#endif /* HAL_CAN_FILTER_PLAN_H */
