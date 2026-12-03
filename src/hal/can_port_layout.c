#include "hal/can_port_layout.h"

#include <stddef.h>

#define PLATFORM_FIFO_ELEMENTS_MAX 24u

bool can_port_layout_ok(can_port_id_t port, const can_port_layout_t* layout)
{
    bool ok = false;

    if (layout != NULL) {
        if (port == CAN_PORT_VEHICLE) {
            ok = layout->bus_monitoring && (layout->tx_buffers == 0u) &&
                 (layout->tx_fifo_elements == 0u);
        } else if (port == CAN_PORT_PLATFORM) {
            ok = !layout->bus_monitoring && (layout->tx_buffers == CAN_PORT_MAX_TX_DEDICATED) &&
                 layout->tx_fifo_operation && layout->tx_elmt_8_bytes &&
                 (layout->tx_fifo_elements >= 1u) &&
                 (layout->tx_fifo_elements <= PLATFORM_FIFO_ELEMENTS_MAX);
        } else {
            ok = false;
        }
    }
    return ok;
}

bool can_port_layout_mon_ok(can_port_id_t port, uint32_t cccr)
{
    bool ok = false;

    if (port == CAN_PORT_VEHICLE) {
        ok = ((cccr & CAN_PORT_LAYOUT_CCCR_MON) != 0u);
    } else if (port == CAN_PORT_PLATFORM) {
        ok = true;
    } else {
        ok = false;
    }
    return ok;
}
