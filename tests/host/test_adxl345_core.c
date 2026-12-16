/*
 * L0 tests for hal/adxl345_core (T88, D-156): the ID check, the configuration with read-back, the FIFO
 * entry decode, the self-test sequence and verdict, and the FIFO read, against a simulated register map.
 */
#include "hal/adxl345_core.h"

#include <math.h>
#include <string.h>
#include <unity.h>

typedef struct {
    uint8_t reg[64];
    int16_t fifo[64][3];
    uint32_t head;
    uint32_t level;
    bool overrun;
    bool fail_all;          /* every transfer fails */
    uint32_t fail_after;    /* transfers that still succeed before failing (0 = unlimited) */
    uint32_t transfers;
    bool ignore_fifo_ctl;   /* writes to FIFO_CTL are lost (a read-back mismatch) */
    int status_override;    /* >= 0: FIFO_STATUS reads this value */
    float st_delta_g[3];    /* the self-test change the part produces */
    int16_t base[3];
    uint32_t delays_ms;
    uint32_t st_writes;
    uint32_t standby_writes;
} sim_t;

static sim_t sim;
static adxl345_bus_t bus;

static bool tick(void)
{
    sim.transfers++;
    if (sim.fail_all) {
        return false;
    }
    return !((sim.fail_after != 0u) && (sim.transfers > sim.fail_after));
}

static void push(int16_t x, int16_t y, int16_t z)
{
    if (sim.level >= ADXL345_FIFO_DEPTH) {
        sim.overrun = true;
        return;
    }
    const uint32_t at = (sim.head + sim.level) % ADXL345_FIFO_DEPTH;
    sim.fifo[at][0] = x;
    sim.fifo[at][1] = y;
    sim.fifo[at][2] = z;
    sim.level++;
}

static void put_entry(uint8_t* b)
{
    int16_t v[3] = {0, 0, 0};
    if (sim.level > 0u) {
        memcpy(v, sim.fifo[sim.head], sizeof(v));
        sim.head = (sim.head + 1u) % ADXL345_FIFO_DEPTH;
        sim.level--;
    }
    for (uint32_t i = 0u; i < 3u; i++) {
        b[2u * i] = (uint8_t)((uint16_t)v[i] & 0xFFu);
        b[(2u * i) + 1u] = (uint8_t)(((uint16_t)v[i] >> 8) & 0xFFu);
    }
}

static bool sim_read(void* ctx, uint8_t r, uint8_t* buf, uint32_t len)
{
    (void)ctx;
    if (!tick()) {
        return false;
    }
    if (r == ADXL345_REG_DATAX0) {
        TEST_ASSERT_EQUAL_UINT32(ADXL345_ENTRY_BYTES, len);
        put_entry(buf);
    } else if (r == ADXL345_REG_FIFO_STATUS) {
        buf[0] = (sim.status_override >= 0) ? (uint8_t)sim.status_override : (uint8_t)sim.level;
    } else if (r == ADXL345_REG_INT_SOURCE) {
        buf[0] = sim.overrun ? ADXL345_INT_OVERRUN : 0u;
        sim.overrun = false;
    } else {
        buf[0] = sim.reg[r];
    }
    return true;
}

static bool sim_write(void* ctx, uint8_t r, uint8_t v)
{
    (void)ctx;
    if (!tick()) {
        return false;
    }
    if ((r == ADXL345_REG_FIFO_CTL) && sim.ignore_fifo_ctl) {
        return true;
    }
    if ((r == ADXL345_REG_FIFO_CTL) && ((v & 0xC0u) == ADXL345_FIFO_MODE_BYPASS)) {
        sim.level = 0u;
        sim.head = 0u;
    }
    if ((r == ADXL345_REG_DATA_FORMAT) && ((v & ADXL345_DATA_FORMAT_SELF_TEST) != 0u)) {
        sim.st_writes++;
    }
    if ((r == ADXL345_REG_POWER_CTL) && (v == ADXL345_POWER_CTL_STANDBY)) {
        sim.standby_writes++;
    }
    sim.reg[r] = v;
    return true;
}

/* Time passes: the part fills its FIFO with samples at the current self-test state. */
static void sim_delay(void* ctx, uint32_t ms)
{
    (void)ctx;
    sim.delays_ms += ms;
    const bool st = (sim.reg[ADXL345_REG_DATA_FORMAT] & ADXL345_DATA_FORMAT_SELF_TEST) != 0u;
    for (uint32_t i = 0u; i < ADXL345_FIFO_DEPTH; i++) {
        int16_t v[3];
        for (uint32_t a = 0u; a < 3u; a++) {
            const float g = st ? sim.st_delta_g[a] : 0.0f;
            v[a] = (int16_t)(sim.base[a] + (int16_t)lrintf(g / ADXL345_G_PER_LSB));
        }
        push(v[0], v[1], v[2]);
    }
}

void setUp(void)
{
    memset(&sim, 0, sizeof(sim));
    sim.reg[ADXL345_REG_DEVID] = ADXL345_DEVID;
    sim.status_override = -1;
    sim.st_delta_g[0] = 0.8f;
    sim.st_delta_g[1] = -0.8f;
    sim.st_delta_g[2] = 1.2f;
    sim.base[2] = 256; /* about 1 g */
    bus.read = sim_read;
    bus.write = sim_write;
    bus.delay_ms = sim_delay;
    bus.ctx = NULL;
}

void tearDown(void) {}

static void test_decode_entry_is_little_endian_and_signed(void)
{
    const uint8_t raw[6] = {0x34, 0x12, 0xFF, 0xFF, 0x00, 0xF0};
    int16_t v[3];
    adxl345_decode_entry(raw, v);
    TEST_ASSERT_EQUAL_INT16(0x1234, v[0]);
    TEST_ASSERT_EQUAL_INT16(-1, v[1]);
    TEST_ASSERT_EQUAL_INT16(-4096, v[2]);
}

static void test_selftest_verdict_limits_and_signs(void)
{
    const float good[3] = {0.8f, -0.8f, 1.2f};
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    const float wrong_y[3] = {0.8f, 0.8f, 1.2f};
    const float big[3] = {0.8f, -0.8f, 7.0f};
    const float nan_x[3] = {NAN, -0.8f, 1.2f};
    const float low_z[3] = {0.8f, -0.8f, 0.1f};
    TEST_ASSERT_TRUE(adxl345_selftest_ok(good));
    TEST_ASSERT_FALSE(adxl345_selftest_ok(zero));
    TEST_ASSERT_FALSE(adxl345_selftest_ok(wrong_y));
    TEST_ASSERT_FALSE(adxl345_selftest_ok(big));
    TEST_ASSERT_FALSE(adxl345_selftest_ok(nan_x));
    TEST_ASSERT_FALSE(adxl345_selftest_ok(low_z));
}

static void test_init_configures_1600hz_16g_full_res_stream_fifo(void)
{
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_init(&bus, false));
    TEST_ASSERT_EQUAL_HEX8(0x0E, sim.reg[ADXL345_REG_BW_RATE]);
    TEST_ASSERT_EQUAL_HEX8(0x0B, sim.reg[ADXL345_REG_DATA_FORMAT]);
    TEST_ASSERT_EQUAL_HEX8(0x90, sim.reg[ADXL345_REG_FIFO_CTL]); /* stream, watermark 16 */
    TEST_ASSERT_EQUAL_HEX8(0x08, sim.reg[ADXL345_REG_POWER_CTL]);
    TEST_ASSERT_EQUAL_HEX8(0x02, sim.reg[ADXL345_REG_INT_ENABLE]);
    TEST_ASSERT_EQUAL_UINT32(0u, sim.st_writes);
    TEST_ASSERT_EQUAL_UINT32(0u, sim.delays_ms);
}

static void test_wrong_id_is_reported_and_nothing_is_configured(void)
{
    sim.reg[ADXL345_REG_DEVID] = 0x00u;
    TEST_ASSERT_EQUAL(ADXL345_BAD_ID, adxl345_core_init(&bus, true));
    TEST_ASSERT_EQUAL_HEX8(0x00, sim.reg[ADXL345_REG_POWER_CTL]);
    TEST_ASSERT_EQUAL_HEX8(0x00, sim.reg[ADXL345_REG_BW_RATE]);
}

static void test_bus_failures_are_reported(void)
{
    sim.fail_all = true;
    TEST_ASSERT_EQUAL(ADXL345_BUS_ERR, adxl345_core_init(&bus, false));
    setUp();
    sim.fail_after = 4u; /* the ID read and three writes, then the bus dies */
    TEST_ASSERT_EQUAL(ADXL345_BUS_ERR, adxl345_core_init(&bus, false));
    TEST_ASSERT_EQUAL(ADXL345_BUS_ERR, adxl345_core_init(NULL, false));
}

static void test_a_read_back_mismatch_fails_and_leaves_standby(void)
{
    sim.ignore_fifo_ctl = true;
    TEST_ASSERT_EQUAL(ADXL345_BUS_ERR, adxl345_core_init(&bus, false));
    TEST_ASSERT_EQUAL_HEX8(0x00, sim.reg[ADXL345_REG_POWER_CTL]);
}

static void test_selftest_passes_on_a_good_part_and_clears_the_bit(void)
{
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_init(&bus, true));
    TEST_ASSERT_EQUAL_UINT32(1u, sim.st_writes);
    TEST_ASSERT_EQUAL_HEX8(0x0B, sim.reg[ADXL345_REG_DATA_FORMAT]);
    TEST_ASSERT_EQUAL_HEX8(0x08, sim.reg[ADXL345_REG_POWER_CTL]);
    TEST_ASSERT_TRUE(sim.delays_ms >= 50u);
    TEST_ASSERT_EQUAL_UINT32(0u, sim.level); /* the self-test samples are dropped */
}

static void test_selftest_fails_on_a_dead_part(void)
{
    sim.st_delta_g[0] = 0.0f;
    sim.st_delta_g[1] = 0.0f;
    sim.st_delta_g[2] = 0.0f;
    TEST_ASSERT_EQUAL(ADXL345_SELFTEST_FAIL, adxl345_core_init(&bus, true));
    TEST_ASSERT_EQUAL_HEX8(0x0B, sim.reg[ADXL345_REG_DATA_FORMAT]); /* self-test off again */
    TEST_ASSERT_EQUAL_HEX8(0x00, sim.reg[ADXL345_REG_POWER_CTL]);   /* standby */
}

static void test_read_returns_entries_in_order(void)
{
    int16_t xyz[32][3];
    uint32_t n = 99u;
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_init(&bus, false));
    TEST_ASSERT_EQUAL(ADXL345_EMPTY, adxl345_core_read(&bus, xyz, 32u, &n));
    TEST_ASSERT_EQUAL_UINT32(0u, n);
    for (int16_t i = 0; i < 5; i++) {
        push(i, (int16_t)-i, (int16_t)(100 + i));
    }
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_read(&bus, xyz, 32u, &n));
    TEST_ASSERT_EQUAL_UINT32(5u, n);
    TEST_ASSERT_EQUAL_INT16(3, xyz[3][0]);
    TEST_ASSERT_EQUAL_INT16(-3, xyz[3][1]);
    TEST_ASSERT_EQUAL_INT16(103, xyz[3][2]);
}

static void test_read_honours_max_and_the_rest_stays(void)
{
    int16_t xyz[32][3];
    uint32_t n = 0u;
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_init(&bus, false));
    for (int16_t i = 0; i < 10; i++) {
        push(i, 0, 0);
    }
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_read(&bus, xyz, 4u, &n));
    TEST_ASSERT_EQUAL_UINT32(4u, n);
    TEST_ASSERT_EQUAL_UINT32(6u, sim.level);
}

static void test_overrun_is_reported_with_the_delivered_entries(void)
{
    int16_t xyz[32][3];
    uint32_t n = 0u;
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_init(&bus, false));
    for (int16_t i = 0; i < 40; i++) {
        push(i, 0, 0); /* 32 fit, the rest overflows */
    }
    TEST_ASSERT_EQUAL(ADXL345_OVERRUN, adxl345_core_read(&bus, xyz, 32u, &n));
    TEST_ASSERT_EQUAL_UINT32(32u, n);
    TEST_ASSERT_EQUAL(ADXL345_EMPTY, adxl345_core_read(&bus, xyz, 32u, &n)); /* the flag was cleared */
}

static void test_a_garbage_fifo_status_never_reads_more_than_32_entries(void)
{
    int16_t xyz[64][3];
    uint32_t n = 0u;
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_init(&bus, false));
    sim.status_override = 0x3F;
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_read(&bus, xyz, 64u, &n));
    TEST_ASSERT_EQUAL_UINT32(32u, n);
}

static void test_a_bus_error_mid_burst_reports_what_was_read(void)
{
    int16_t xyz[32][3];
    uint32_t n = 0u;
    TEST_ASSERT_EQUAL(ADXL345_OK, adxl345_core_init(&bus, false));
    for (int16_t i = 0; i < 8; i++) {
        push(i, 0, 0);
    }
    sim.fail_after = sim.transfers + 2u + 3u; /* INT_SOURCE, FIFO_STATUS, three entries, then it fails */
    TEST_ASSERT_EQUAL(ADXL345_BUS_ERR, adxl345_core_read(&bus, xyz, 32u, &n));
    TEST_ASSERT_EQUAL_UINT32(3u, n);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_decode_entry_is_little_endian_and_signed);
    RUN_TEST(test_selftest_verdict_limits_and_signs);
    RUN_TEST(test_init_configures_1600hz_16g_full_res_stream_fifo);
    RUN_TEST(test_wrong_id_is_reported_and_nothing_is_configured);
    RUN_TEST(test_bus_failures_are_reported);
    RUN_TEST(test_a_read_back_mismatch_fails_and_leaves_standby);
    RUN_TEST(test_selftest_passes_on_a_good_part_and_clears_the_bit);
    RUN_TEST(test_selftest_fails_on_a_dead_part);
    RUN_TEST(test_read_returns_entries_in_order);
    RUN_TEST(test_read_honours_max_and_the_rest_stays);
    RUN_TEST(test_overrun_is_reported_with_the_delivered_entries);
    RUN_TEST(test_a_garbage_fifo_status_never_reads_more_than_32_entries);
    RUN_TEST(test_a_bus_error_mid_burst_reports_what_was_read);
    return UNITY_END();
}
