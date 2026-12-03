#include "hal/can_filter_plan.h"

#include <stddef.h>

_Static_assert(CAN_FILTER_CFG_DISABLE == 0u, "a zeroed element is a disabled one");

static bool filter_ok(const can_port_filter_t* f, bool has_fifo1)
{
    bool fifo_ok = (f->fifo == CAN_PORT_FIFO0) || ((f->fifo == CAN_PORT_FIFO1) && has_fifo1);

    return can_id_valid(f->id, f->extended) && fifo_ok;
}

can_port_status_t can_filter_plan_build(const can_port_filter_t* filters, uint32_t count,
                                        uint32_t std_capacity, uint32_t ext_capacity,
                                        bool has_fifo1, can_filter_plan_t* plan)
{
    uint32_t i;
    uint32_t j;

    if (plan == NULL) {
        return CAN_PORT_ERR_ARG;
    }
    plan->std_used = 0u;
    plan->ext_used = 0u;
    if ((count > CAN_PORT_MAX_FILTERS) || ((count > 0u) && (filters == NULL))) {
        return CAN_PORT_ERR_ARG;
    }
    for (i = 0u; i < count; i++) {
        if (!filter_ok(&filters[i], has_fifo1)) {
            return CAN_PORT_ERR_ARG;
        }
        for (j = 0u; j < i; j++) {
            if ((filters[j].id == filters[i].id) && (filters[j].extended == filters[i].extended)) {
                return CAN_PORT_ERR_ARG;
            }
        }
    }
    for (i = 0u; i < count; i++) {
        can_filter_elem_t* e;
        const uint32_t cfg =
            (filters[i].fifo == CAN_PORT_FIFO1) ? CAN_FILTER_CFG_FIFO1 : CAN_FILTER_CFG_FIFO0;

        if (filters[i].extended) {
            if (plan->ext_used >= ext_capacity) {
                plan->std_used = 0u;
                plan->ext_used = 0u;
                return CAN_PORT_ERR_ARG;
            }
            e = &plan->ext[plan->ext_used];
            plan->ext_used++;
        } else {
            if (plan->std_used >= std_capacity) {
                plan->std_used = 0u;
                plan->ext_used = 0u;
                return CAN_PORT_ERR_ARG;
            }
            e = &plan->std[plan->std_used];
            plan->std_used++;
        }
        e->id = filters[i].id;
        e->config = cfg;
    }
    return CAN_PORT_OK;
}
