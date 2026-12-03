/* FDCAN implementation of hal/can_port.h (T13b), see can_port_fdcan.h. */
#include "can_port_fdcan.h"

#include "hal/can_filter_plan.h"
#include "hal/can_port_layout.h"
#include "hal/can_tx_policy.h"
#include "boot_checks.h"

#include <stddef.h>

_Static_assert(CAN_FILTER_CFG_DISABLE == FDCAN_FILTER_DISABLE, "filter disable");
_Static_assert(CAN_FILTER_CFG_FIFO0 == FDCAN_FILTER_TO_RXFIFO0, "filter fifo0");
_Static_assert(CAN_FILTER_CFG_FIFO1 == FDCAN_FILTER_TO_RXFIFO1, "filter fifo1");
_Static_assert(CAN_PORT_LAYOUT_CCCR_MON == FDCAN_CCCR_MON, "CCCR.MON");
_Static_assert(CAN_TX_POLICY_DEDICATED_MAX == CAN_PORT_MAX_TX_DEDICATED, "dedicated buffers");

#if defined(RTCORE_FDCAN_LOOPBACK_TEST) && defined(RTCORE_BOOT_START_FDCAN)
#error "the loopback self-test and the boot start of the FDCAN controllers are exclusive"
#endif

/* Counters shared between the ISR and the tasks (bus_off_events, tx.counters.completed, tx.seen)
 * are plain integers on purpose: the ISR is the only writer of bus_off_events, every task read
 * and every task write of the policy sits inside irq_save()/irq_restore(), and the compiler
 * barrier of __disable_irq() (cpsid i with a memory clobber) keeps those accesses inside it.
 * Single core, no DMA on these words. */
typedef struct {
    FDCAN_HandleTypeDef *h;
    bool started;
    uint32_t next_fifo; /* RX FIFO the next read tries first, alternates (no starvation) */
    bool tx_enabled; /* platform port only in this slice */
    can_tx_policy_t tx;
    uint32_t bus_off_events;
    can_port_fdcan_stats_t stats;
} fdcan_port_t;

static fdcan_port_t s_port[CAN_PORT_COUNT];

static fdcan_port_t *port_of(can_port_id_t port)
{
    fdcan_port_t *p = NULL;

    if (((uint32_t)port < (uint32_t)CAN_PORT_COUNT) && (s_port[port].h != NULL)) {
        p = &s_port[port];
    }
    return p;
}

static uint32_t irq_save(void)
{
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static uint32_t popcount32(uint32_t v)
{
    uint32_t n = 0u;
    uint32_t x = v;

    while (x != 0u) {
        x &= x - 1u;
        n++;
    }
    return n;
}

bool can_port_fdcan_bind(can_port_id_t port, FDCAN_HandleTypeDef *hfdcan)
{
    bool ok = false;

    if (((uint32_t)port < (uint32_t)CAN_PORT_COUNT) && (hfdcan != NULL)) {
        FDCAN_GlobalTypeDef *const expected = (port == CAN_PORT_VEHICLE) ? FDCAN1 : FDCAN2;

        const can_port_layout_t layout = {
            hfdcan->Init.TxBuffersNbr,
            hfdcan->Init.TxFifoQueueElmtsNbr,
            hfdcan->Init.TxFifoQueueMode == FDCAN_TX_FIFO_OPERATION,
            hfdcan->Init.TxElmtSize == FDCAN_DATA_BYTES_8,
            hfdcan->Init.Mode == FDCAN_MODE_BUS_MONITORING,
        };

        /* Refuse a rebind of a started port and any layout the policy was not written for. */
        if ((hfdcan->Instance == expected) && !s_port[port].started &&
            can_port_layout_ok(port, &layout)) {
            fdcan_port_t *const p = &s_port[port];

            *p = (fdcan_port_t){0};
            p->h = hfdcan;
            p->tx_enabled = (port == CAN_PORT_PLATFORM);
            ok = true;
            if (p->tx_enabled) {
                ok = can_tx_policy_init(&p->tx, hfdcan->Init.TxFifoQueueElmtsNbr,
                                        CAN_PORT_FDCAN_STALE_MS);
            }
        }
    }
    return ok;
}

#if defined(RTCORE_FDCAN_LOOPBACK_TEST)
bool can_port_fdcan_use_loopback(can_port_id_t port)
{
    fdcan_port_t *const p = port_of(port);
    bool ok = false;

    if ((p != NULL) && (port == CAN_PORT_PLATFORM) && !p->started) {
        p->h->Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
        ok = (HAL_FDCAN_Init(p->h) == HAL_OK);
    }
    return ok;
}
#endif

bool can_port_fdcan_start(can_port_id_t port, uint32_t expected_bps)
{
    fdcan_port_t *const p = port_of(port);
    bool ok = false;

    if ((p != NULL) && !p->started) {
        const uint32_t its = FDCAN_IT_BUS_OFF | (p->tx_enabled ? FDCAN_IT_TX_COMPLETE : 0u);
        const IRQn_Type irq = (port == CAN_PORT_VEHICLE) ? FDCAN1_IT0_IRQn : FDCAN2_IT0_IRQn;

        if (HAL_FDCAN_ActivateNotification(p->h, its, 0xFFFFFFFFu) == HAL_OK) {
            HAL_NVIC_SetPriority(irq, 5, 0);
            HAL_NVIC_EnableIRQ(irq);
            if (boot_fdcan_start(p->h, expected_bps) == HAL_OK) {
                /* Invariant 1, defence in depth: the vehicle controller must really be in bus
                 * monitoring (CCCR.MON) after the start, else stop it again. */
                if (!can_port_layout_mon_ok(port, p->h->Instance->CCCR)) {
                    /* Could not be proven silent: a failed stop is not tolerated either. */
                    if (HAL_FDCAN_Stop(p->h) != HAL_OK) {
                        boot_safe_state();
                    }
                } else {
                    p->started = true;
                    ok = true;
                }
            }
        }
    }
    return ok;
}

bool can_port_fdcan_stats(can_port_id_t port, can_port_fdcan_stats_t *stats)
{
    const fdcan_port_t *const p = port_of(port);
    bool ok = false;

    if ((p != NULL) && (stats != NULL)) {
        const uint32_t pm = irq_save();

        *stats = p->stats;
        stats->bus_off_events = p->bus_off_events;
        stats->tx_completed = p->tx.counters.completed;
        stats->tx_full_rejected = p->tx.counters.rejected_fifo_busy;
        stats->tx_replaced = p->tx.counters.replaced;
        stats->tx_stale_cancelled = p->tx.counters.stale_cancelled;
        stats->tx_accepted = p->tx.counters.accepted_dedicated + p->tx.counters.accepted_fifo;
        irq_restore(pm);
        ok = true;
    }
    return ok;
}

uint32_t can_port_fdcan_sweep_stale(can_port_id_t port)
{
    fdcan_port_t *const p = port_of(port);
    uint32_t n = 0u;

    if ((p != NULL) && p->tx_enabled && p->started) {
        const uint32_t pm = irq_save();
        const uint32_t mask = can_tx_policy_stale_mask(&p->tx, p->h->Instance->TXBRP, HAL_GetTick());

        if (mask != 0u) {
            p->h->Instance->TXBCR = mask;
        }
        irq_restore(pm);
        n = popcount32(mask);
    }
    return n;
}

/* ---- ISR: bus-off entries and completed transmissions, nothing else ---- */

static void fdcan_irq(can_port_id_t port)
{
    fdcan_port_t *const p = &s_port[port];

    if (p->h != NULL) {
        FDCAN_GlobalTypeDef *const f = p->h->Instance;
        const uint32_t ir = f->IR;

        /* Acknowledge first, then read the status: an event after the read raises the flag
         * again and the next interrupt sees it, so nothing is lost between read and clear. */
        f->IR = ir & (FDCAN_IR_BO | FDCAN_IR_TC);
        if (((ir & FDCAN_IR_BO) != 0u) && ((f->PSR & FDCAN_PSR_BO) != 0u)) {
            p->bus_off_events++; /* IR.BO flags entry and exit; only entry counts */
        }
        if (((ir & FDCAN_IR_TC) != 0u) && p->tx_enabled) {
            (void)can_tx_policy_complete(&p->tx, f->TXBTO);
        }
    }
}

void FDCAN1_IT0_IRQHandler(void)
{
    fdcan_irq(CAN_PORT_VEHICLE);
}

void FDCAN2_IT0_IRQHandler(void)
{
    fdcan_irq(CAN_PORT_PLATFORM);
}

/* ---- hal/can_port.h ---- */

static bool controller_running(const fdcan_port_t *p)
{
    return p->started && ((p->h->Instance->CCCR & FDCAN_CCCR_INIT) == 0u) &&
           ((p->h->Instance->PSR & FDCAN_PSR_BO) == 0u);
}

static can_port_status_t put_frame(fdcan_port_t *p, const can_tx_decision_t *d,
                                   const can_frame_t *frame)
{
    FDCAN_TxHeaderTypeDef hdr;
    can_port_status_t st = CAN_PORT_OK;

    hdr.Identifier = frame->id;
    hdr.IdType = frame->extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    hdr.TxFrameType = FDCAN_DATA_FRAME;
    hdr.DataLength = (uint32_t)frame->dlc;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = FDCAN_BRS_OFF;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker = 0u;

    if (d->action == CAN_TX_ACT_WRITE_DEDICATED) {
        const uint32_t mask = can_tx_policy_buffer_mask(d->buffer);

        if ((HAL_FDCAN_AddMessageToTxBuffer(p->h, &hdr, frame->data, mask) != HAL_OK) ||
            (HAL_FDCAN_EnableTxBufferRequest(p->h, mask) != HAL_OK)) {
            st = CAN_PORT_ERR_IO;
        } else {
            can_tx_policy_queued(&p->tx, d->buffer, false, HAL_GetTick());
        }
    } else {
        const uint32_t put =
            (p->h->Instance->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;

        if (HAL_FDCAN_AddMessageToTxFifoQ(p->h, &hdr, frame->data) != HAL_OK) {
            st = CAN_PORT_ERR_IO;
        } else {
            can_tx_policy_queued(&p->tx, put, true, HAL_GetTick());
        }
    }
    return st;
}

can_port_status_t can_port_write(can_port_id_t port, const can_frame_t *frame)
{
    fdcan_port_t *const p = port_of(port);
    can_port_status_t st;

    if (!can_frame_valid(frame) || ((uint32_t)port >= (uint32_t)CAN_PORT_COUNT)) {
        st = CAN_PORT_ERR_ARG;
    } else if ((p == NULL) || !p->tx_enabled) {
        st = CAN_PORT_ERR_CLOSED; /* unbound, or the vehicle port: no TX before the tester slice */
    } else if (!controller_running(p)) {
        st = CAN_PORT_ERR_IO;
    } else {
        const uint32_t pm = irq_save();
        const uint32_t stale = can_tx_policy_stale_mask(&p->tx, p->h->Instance->TXBRP, HAL_GetTick());
        can_tx_decision_t d;

        if (stale != 0u) {
            p->h->Instance->TXBCR = stale;
        }
        d = can_tx_policy_decide(&p->tx, frame->id, frame->extended, p->h->Instance->TXBRP);
        if (d.action == CAN_TX_ACT_REPLACE_CANCEL) {
            p->h->Instance->TXBCR = can_tx_policy_buffer_mask(d.buffer);
            st = CAN_PORT_TX_FULL;
        } else if (d.action == CAN_TX_ACT_REJECT_FIFO_BUSY) {
            st = CAN_PORT_TX_FULL;
        } else {
            st = put_frame(p, &d, frame);
        }
        irq_restore(pm);
    }
    return st;
}

bool can_port_tx_free(can_port_id_t port)
{
    const fdcan_port_t *const p = port_of(port);
    bool free = false;

    if ((p != NULL) && p->tx_enabled && controller_running(p)) {
        free = (p->h->Instance->TXBRP & can_tx_policy_fifo_mask(&p->tx)) == 0u;
    }
    return free;
}

static bool pop_fifo(fdcan_port_t *p, uint32_t fifo, can_frame_t *frame)
{
    const uint32_t loc = (fifo == 0u) ? FDCAN_RX_FIFO0 : FDCAN_RX_FIFO1;
    const uint32_t lost_bit = (fifo == 0u) ? FDCAN_IR_RF0L : FDCAN_IR_RF1L;
    FDCAN_RxHeaderTypeDef hdr;
    bool got = false;

    if ((p->h->Instance->IR & lost_bit) != 0u) {
        p->stats.rx_lost++;
        p->h->Instance->IR = lost_bit;
    }
    if ((HAL_FDCAN_GetRxFifoFillLevel(p->h, loc) > 0u) &&
        (HAL_FDCAN_GetRxMessage(p->h, loc, &hdr, frame->data) == HAL_OK)) {
        frame->id = hdr.Identifier;
        frame->extended = (hdr.IdType == FDCAN_EXTENDED_ID);
        frame->dlc = (hdr.DataLength > CAN_PORT_MAX_DLC) ? (uint8_t)CAN_PORT_MAX_DLC
                                                         : (uint8_t)hdr.DataLength;
        if (fifo == 0u) {
            p->stats.rx_fifo0++;
        } else {
            p->stats.rx_fifo1++;
        }
        got = true;
    }
    return got;
}

can_port_status_t can_port_read(can_port_id_t port, can_frame_t *frame)
{
    fdcan_port_t *const p = port_of(port);
    can_port_status_t st = CAN_PORT_EMPTY;

    if ((frame == NULL) || ((uint32_t)port >= (uint32_t)CAN_PORT_COUNT)) {
        st = CAN_PORT_ERR_ARG;
    } else if (p == NULL) {
        st = CAN_PORT_ERR_CLOSED;
    } else if (p->started) {
        /* Alternate the first FIFO tried: a busy FIFO0 cannot starve FIFO1 (UDS) and the
         * other way round. */
        const uint32_t first = p->next_fifo;

        if (pop_fifo(p, first, frame)) {
            p->next_fifo = first ^ 1u;
            st = CAN_PORT_OK;
        } else if (pop_fifo(p, first ^ 1u, frame)) {
            st = CAN_PORT_OK;
        } else {
            st = CAN_PORT_EMPTY;
        }
    } else {
        st = CAN_PORT_ERR_CLOSED;
    }
    return st;
}

can_port_status_t can_port_get_state(can_port_id_t port, can_port_state_t *state)
{
    fdcan_port_t *const p = port_of(port);
    can_port_status_t st = CAN_PORT_ERR_ARG;

    if (((uint32_t)port < (uint32_t)CAN_PORT_COUNT) && (state != NULL)) {
        st = CAN_PORT_ERR_CLOSED;
        if ((p != NULL) && p->started) {
            const uint32_t ecr = p->h->Instance->ECR;
            const uint32_t psr = p->h->Instance->PSR;
            const uint32_t rec = (ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos;
            const uint32_t pm = irq_save();

            state->tec = (uint8_t)((ecr & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos);
            state->rec = ((ecr & FDCAN_ECR_RP) != 0u) ? 128u : (uint8_t)rec;
            state->error_passive = ((psr & FDCAN_PSR_EP) != 0u) || ((ecr & FDCAN_ECR_RP) != 0u);
            state->bus_off = ((psr & FDCAN_PSR_BO) != 0u);
            state->bus_off_events = p->bus_off_events;
            state->tx_pending = popcount32(p->h->Instance->TXBRP);
            state->tx_done = p->tx.counters.completed;
            state->rx_lost = p->stats.rx_lost;
            irq_restore(pm);
            st = CAN_PORT_OK;
        }
    }
    return st;
}

can_port_status_t can_port_recover(can_port_id_t port)
{
    const fdcan_port_t *const p = port_of(port);
    can_port_status_t st = CAN_PORT_ERR_ARG;

    if ((uint32_t)port < (uint32_t)CAN_PORT_COUNT) {
        st = CAN_PORT_ERR_CLOSED;
        if ((p != NULL) && p->started) {
            if ((p->h->Instance->PSR & FDCAN_PSR_BO) != 0u) {
                CLEAR_BIT(p->h->Instance->CCCR, FDCAN_CCCR_INIT);
            }
            st = CAN_PORT_OK;
        }
    }
    return st;
}

can_port_status_t can_port_tx_abort(can_port_id_t port)
{
    const fdcan_port_t *const p = port_of(port);
    can_port_status_t st = CAN_PORT_ERR_ARG;

    if ((uint32_t)port < (uint32_t)CAN_PORT_COUNT) {
        st = CAN_PORT_ERR_CLOSED;
        if ((p != NULL) && p->started) {
            p->h->Instance->TXBCR = p->h->Instance->TXBRP;
            st = CAN_PORT_OK;
        }
    }
    return st;
}

static can_port_status_t config_filter(fdcan_port_t *p, uint32_t idtype, uint32_t index,
                                       const can_filter_elem_t *e)
{
    FDCAN_FilterTypeDef f;

    f.IdType = idtype;
    f.FilterIndex = index;
    f.FilterType = FDCAN_FILTER_DUAL;
    f.FilterConfig = e->config;
    f.FilterID1 = e->id;
    f.FilterID2 = e->id;
    f.RxBufferIndex = 0u;
    f.IsCalibrationMsg = 0u;
    return (HAL_FDCAN_ConfigFilter(p->h, &f) == HAL_OK) ? CAN_PORT_OK : CAN_PORT_ERR_IO;
}

can_port_status_t can_port_set_filters(can_port_id_t port, const can_port_filter_t *filters,
                                       uint32_t count)
{
    fdcan_port_t *const p = port_of(port);
    can_port_status_t st = CAN_PORT_ERR_ARG;

    if ((uint32_t)port < (uint32_t)CAN_PORT_COUNT) {
        st = CAN_PORT_ERR_CLOSED;
        if ((p != NULL) && !p->started) {
            can_filter_plan_t plan;
            const uint32_t nstd = p->h->Init.StdFiltersNbr;
            const uint32_t next = p->h->Init.ExtFiltersNbr;
            uint32_t i;

            st = can_filter_plan_build(filters, count, nstd, next, p->h->Init.RxFifo1ElmtsNbr > 0u,
                                       &plan);
            for (i = 0u; (st == CAN_PORT_OK) && (i < nstd); i++) {
                const can_filter_elem_t off = {0u, CAN_FILTER_CFG_DISABLE};

                st = config_filter(p, FDCAN_STANDARD_ID, i, (i < plan.std_used) ? &plan.std[i] : &off);
            }
            for (i = 0u; (st == CAN_PORT_OK) && (i < next); i++) {
                const can_filter_elem_t off = {0u, CAN_FILTER_CFG_DISABLE};

                st = config_filter(p, FDCAN_EXTENDED_ID, i, (i < plan.ext_used) ? &plan.ext[i] : &off);
            }
            if ((st == CAN_PORT_OK) &&
                (HAL_FDCAN_ConfigGlobalFilter(p->h, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                              FDCAN_REJECT_REMOTE) != HAL_OK)) {
                st = CAN_PORT_ERR_IO;
            }
        }
    }
    return st;
}

can_port_status_t can_port_set_tx_dedicated(can_port_id_t port, const can_port_tx_id_t *ids,
                                            uint32_t count)
{
    fdcan_port_t *const p = port_of(port);
    can_port_status_t st = CAN_PORT_ERR_ARG;

    if ((uint32_t)port < (uint32_t)CAN_PORT_COUNT) {
        st = CAN_PORT_ERR_CLOSED;
        if (p != NULL) {
            if (port == CAN_PORT_VEHICLE) {
                st = (count == 0u) ? CAN_PORT_OK : CAN_PORT_ERR_ARG; /* the tester's TX is fixed */
            } else if (p->started) {
                st = CAN_PORT_ERR_CLOSED; /* the buffer list is set before the start */
            } else {
                st = can_tx_policy_set_dedicated(&p->tx, ids, count);
            }
        }
    }
    return st;
}
