/* FDCAN internal-loopback bring-up test, see can_selftest.h (T13b). */
#include "can_selftest.h"

#include "can_port_fdcan.h"
#include "platform.h"

#define WAIT_MS 20u

volatile can_selftest_result_t can_selftest_result;

extern FDCAN_HandleTypeDef hfdcan2;

static const can_port_tx_id_t k_dedicated[1] = {{PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, false}};
static const can_port_filter_t k_filters[2] = {
    {PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, false, CAN_PORT_FIFO0}, /* the dedicated frame */
    {PLATFORM_VEHICLE_ENGINE_FRAME_ID, false, CAN_PORT_FIFO1},    /* the Tx FIFO frame */
};

/* Worst-case cycles of one can_port_write() (interrupts masked inside it), DWT CYCCNT. */
static uint32_t s_max_write_cycles;

static can_port_status_t timed_write(const can_frame_t *f)
{
    const uint32_t t0 = DWT->CYCCNT;
    const can_port_status_t st = can_port_write(CAN_PORT_PLATFORM, f);
    const uint32_t dt = DWT->CYCCNT - t0;

    if (dt > s_max_write_cycles) {
        s_max_write_cycles = dt;
    }
    return st;
}

static can_frame_t make_frame(uint32_t id, uint8_t tag)
{
    can_frame_t f = {0};
    uint8_t i;

    f.id = id;
    f.dlc = 8u;
    for (i = 0u; i < 8u; i++) {
        f.data[i] = (uint8_t)(tag + i);
    }
    return f;
}

/* Waits for the port to have no pending TX frame (bounded). */
static bool wait_idle(void)
{
    const uint32_t t0 = HAL_GetTick();
    can_port_state_t st;

    while ((HAL_GetTick() - t0) < WAIT_MS) {
        if ((can_port_get_state(CAN_PORT_PLATFORM, &st) == CAN_PORT_OK) && (st.tx_pending == 0u)) {
            return true;
        }
    }
    return false;
}

/* Waits for one received frame (bounded) and checks ID, payload and the FIFO it came from. */
static bool expect_rx(uint32_t id, uint8_t tag, uint32_t fifo0_before, uint32_t fifo1_before,
                      bool want_fifo1)
{
    const uint32_t t0 = HAL_GetTick();
    can_frame_t rx;
    can_port_fdcan_stats_t s;
    uint8_t i;

    while ((HAL_GetTick() - t0) < WAIT_MS) {
        if (can_port_read(CAN_PORT_PLATFORM, &rx) == CAN_PORT_OK) {
            bool ok = (rx.id == id) && !rx.extended && (rx.dlc == 8u);

            for (i = 0u; i < 8u; i++) {
                ok = ok && (rx.data[i] == (uint8_t)(tag + i));
            }
            (void)can_port_fdcan_stats(CAN_PORT_PLATFORM, &s);
            ok = ok && ((s.rx_fifo0 - fifo0_before) == (want_fifo1 ? 0u : 1u)) &&
                 ((s.rx_fifo1 - fifo1_before) == (want_fifo1 ? 1u : 0u));
            return ok;
        }
    }
    return false;
}

static void snapshot(void)
{
    can_port_fdcan_stats_t s;

    if (can_port_fdcan_stats(CAN_PORT_PLATFORM, &s)) {
        can_selftest_result.tx_done = s.tx_completed;
        can_selftest_result.tx_replaced = s.tx_replaced;
        can_selftest_result.tx_full_rejected = s.tx_full_rejected;
        can_selftest_result.rx_fifo0 = s.rx_fifo0;
        can_selftest_result.rx_fifo1 = s.rx_fifo1;
        can_selftest_result.rx_lost = s.rx_lost;
        can_selftest_result.bus_off_events = s.bus_off_events;
        can_selftest_result.max_write_cycles = s_max_write_cycles;
    }
}

static bool step_start(void)
{
    bool ok = can_port_fdcan_bind(CAN_PORT_PLATFORM, &hfdcan2) &&
              can_port_fdcan_use_loopback(CAN_PORT_PLATFORM) &&
              (can_port_set_tx_dedicated(CAN_PORT_PLATFORM, k_dedicated, 1u) == CAN_PORT_OK) &&
              (can_port_set_filters(CAN_PORT_PLATFORM, k_filters, 2u) == CAN_PORT_OK) &&
              can_port_fdcan_start(CAN_PORT_PLATFORM, PLATFORM_BITRATE);

    return ok;
}

static bool step_dedicated(void)
{
    const can_frame_t f = make_frame(PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, 0x10u);

    return (timed_write(&f) == CAN_PORT_OK) && wait_idle() &&
           expect_rx(f.id, 0x10u, 0u, 0u, false);
}

static bool step_replace(void)
{
    const can_frame_t f = make_frame(PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, 0x20u);
    can_port_fdcan_stats_t s;
    bool ok;

    /* The first write fills the buffer; the second one, a few CPU cycles later (a frame lasts
     * ~230 us at 500 kbit/s), finds it pending and must cancel instead of overwriting. */
    ok = (timed_write(&f) == CAN_PORT_OK) &&
         (timed_write(&f) == CAN_PORT_TX_FULL);
    (void)can_port_fdcan_stats(CAN_PORT_PLATFORM, &s);
    ok = ok && (s.tx_replaced == 1u) && wait_idle();
    /* A frame already in arbitration may still go out: drain whatever arrived on FIFO0. */
    {
        can_frame_t rx;
        const uint32_t t0 = HAL_GetTick();

        while ((HAL_GetTick() - t0) < 2u) {
            (void)can_port_read(CAN_PORT_PLATFORM, &rx);
        }
    }
    return ok;
}

static bool step_fifo(void)
{
    const can_frame_t f = make_frame(PLATFORM_VEHICLE_ENGINE_FRAME_ID, 0x30u);
    can_port_fdcan_stats_t s;

    (void)can_port_fdcan_stats(CAN_PORT_PLATFORM, &s);
    return (timed_write(&f) == CAN_PORT_OK) && wait_idle() &&
           expect_rx(f.id, 0x30u, s.rx_fifo0, s.rx_fifo1, true);
}

static bool step_fifo_busy(void)
{
    const can_frame_t f = make_frame(PLATFORM_VEHICLE_ENGINE_FRAME_ID, 0x40u);
    can_port_fdcan_stats_t s;
    can_frame_t rx;
    bool ok;

    ok = (timed_write(&f) == CAN_PORT_OK) && !can_port_tx_free(CAN_PORT_PLATFORM) &&
         (timed_write(&f) == CAN_PORT_TX_FULL);
    (void)can_port_fdcan_stats(CAN_PORT_PLATFORM, &s);
    ok = ok && (s.tx_full_rejected == 1u) && wait_idle() && can_port_tx_free(CAN_PORT_PLATFORM);
    while (can_port_read(CAN_PORT_PLATFORM, &rx) == CAN_PORT_OK) {
    }
    return ok;
}

static bool step_filter(void)
{
    /* PLATFORM_VEHICLE_SPEED_FRAME_ID is in neither filter and has no dedicated buffer: it goes
     * out through the Tx FIFO in loopback and the acceptance filter must drop it. */
    const can_frame_t f = make_frame(PLATFORM_VEHICLE_SPEED_FRAME_ID, 0x50u);
    const uint32_t t0 = HAL_GetTick();
    can_frame_t rx;
    bool ok = (timed_write(&f) == CAN_PORT_OK) && wait_idle();

    while ((HAL_GetTick() - t0) < 5u) {
        ok = ok && (can_port_read(CAN_PORT_PLATFORM, &rx) == CAN_PORT_EMPTY);
    }
    return ok;
}

static bool step_counters(void)
{
    can_port_fdcan_stats_t s;
    can_port_state_t st;

    return can_port_fdcan_stats(CAN_PORT_PLATFORM, &s) &&
           (can_port_get_state(CAN_PORT_PLATFORM, &st) == CAN_PORT_OK) && (s.tx_completed >= 5u) &&
           (st.tx_done == s.tx_completed) && (s.bus_off_events == 0u) && !st.bus_off &&
           (s.rx_lost == 0u) && (st.tx_pending == 0u);
}

bool can_selftest_loopback_run(void)
{
    static bool (*const steps[])(void) = {step_start,    step_dedicated, step_replace, step_fifo,
                                          step_fifo_busy, step_filter,   step_counters};
    uint32_t i;
    bool ok = true;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    can_selftest_result.magic = CAN_SELFTEST_MAGIC;
    can_selftest_result.state = 0u;
    can_selftest_result.passed = 0u;
    for (i = 0u; ok && (i < (sizeof(steps) / sizeof(steps[0]))); i++) {
        ok = steps[i]();
        snapshot();
        if (ok) {
            can_selftest_result.passed |= (1u << i);
        }
    }
    can_selftest_result.state = CAN_SELFTEST_DONE;
    return ok;
}
