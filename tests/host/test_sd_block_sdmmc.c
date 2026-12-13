/* The SDMMC1 driver of the ride log card (cubemx/User/sd_block_sdmmc.c) on a stub HAL: retries after
 * an error, errors the card reports late, timeouts, and which data the DMA may touch. The driver is
 * included as source: its axi_sram.h places objects with ELF section names. */
#define AXI_SRAM_H
#define RTCORE_AXI_DATA __attribute__((aligned(32)))
#define AXI_SRAM_BYTES 0x4000u

#include "sd_block_sdmmc.c"

#include <unity.h>

#define CARD_SECTORS 64u

SD_HandleTypeDef hsd1;
SDMMC_TypeDef stub_sdmmc;
stub_scb_t stub_scb;
__attribute__((aligned(32))) uint8_t stub_axi[AXI_SRAM_BYTES];

static uint8_t card[CARD_SECTORS][HAL_SD_SECTOR_BYTES];
static uint32_t now_ms;
static bool card_present;
static uint32_t init_errors;      /* the next n card starts fail */
static uint32_t late_write_error; /* the next write fails while programming: reported once, by CMD13 */
static bool late_error_pending;
static uint32_t busy_polls; /* CMD13 answers "programming" this often after a write */
static uint32_t busy_left;
static bool hang;           /* a started transfer never ends */
static uint32_t transfer_error;
static uint32_t peripheral_resets;
static uint32_t aborts;
static uint32_t writes;
static const uint8_t* last_write_from;
static uint32_t cleans;
static uint32_t invalidates;

void setUp(void)
{
    memset(card, 0, sizeof card);
    memset(&hsd1, 0, sizeof hsd1);
    stub_sdmmc.STA = 0u;
    stub_scb.CCR = 0u;
    now_ms = UINT32_MAX - 500u; /* the HAL tick wraps during the test */
    card_present = true;
    init_errors = late_write_error = busy_polls = busy_left = transfer_error = 0u;
    late_error_pending = hang = false;
    peripheral_resets = aborts = writes = cleans = invalidates = 0u;
    last_write_from = NULL;
    sd_block_sdmmc_boot();
}
void tearDown(void)
{
}

/* Time passes while the driver polls. */
uint32_t HAL_GetTick(void)
{
    static uint32_t calls;
    calls++;
    now_ms += ((calls % 8u) == 0u) ? 1u : 0u;
    return now_ms;
}
osStatus_t osDelay(uint32_t ticks)
{
    now_ms += ticks;
    return 0;
}
void HAL_SD_MspInit(SD_HandleTypeDef* h)
{
    (void)h;
}
void stub_peripheral_reset(void)
{
    peripheral_resets++;
    stub_sdmmc.STA = 0u;
}
void SCB_CleanDCache_by_Addr(void* addr, int32_t size)
{
    (void)addr;
    (void)size;
    cleans++;
}
void SCB_InvalidateDCache_by_Addr(void* addr, int32_t size)
{
    (void)addr;
    (void)size;
    invalidates++;
}

HAL_StatusTypeDef HAL_SD_InitCard(SD_HandleTypeDef* h)
{
    now_ms += 5u;
    if (!card_present || (init_errors > 0u)) {
        init_errors -= (init_errors > 0u) ? 1u : 0u;
        h->ErrorCode |= 0x4u;
        return HAL_ERROR;
    }
    h->SdCard.LogBlockNbr = CARD_SECTORS;
    return HAL_OK;
}
/* As in the HAL: any error since the last clear fails the call. */
HAL_StatusTypeDef HAL_SD_ConfigWideBusOperation(SD_HandleTypeDef* h, uint32_t width)
{
    TEST_ASSERT_EQUAL_UINT32(SDMMC_BUS_WIDE_4B, width);
    return (h->ErrorCode == HAL_SD_ERROR_NONE) ? HAL_OK : HAL_ERROR;
}
uint32_t HAL_SD_GetCardState(SD_HandleTypeDef* h)
{
    if (!card_present) {
        h->ErrorCode |= 0x4u;
        return 0u;
    }
    if (late_error_pending) {
        late_error_pending = false;
        h->ErrorCode |= 0x10000u;
        return 0u;
    }
    if (busy_left > 0u) {
        busy_left--;
        return 7u; /* programming */
    }
    return HAL_SD_CARD_TRANSFER;
}

static HAL_StatusTypeDef start_transfer(SD_HandleTypeDef* h, const uint8_t* data, uint32_t lba, uint32_t count)
{
    const uint32_t a = (uint32_t)(uintptr_t)data - D1_AXISRAM_BASE;
    const bool from_bounce = (data >= bounce) && (data < bounce + sizeof bounce);
    TEST_ASSERT_TRUE_MESSAGE(from_bounce || (a + (count * HAL_SD_SECTOR_BYTES) <= AXI_SRAM_BYTES),
                             "the DMA was given memory it cannot reach");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0u, (uintptr_t)data % 32u, "a DMA buffer shares a cache line");
    if (h->State != HAL_SD_STATE_READY) {
        return HAL_BUSY;
    }
    h->ErrorCode = HAL_SD_ERROR_NONE;
    if (!card_present || (lba + count > CARD_SECTORS)) {
        h->ErrorCode |= 0x4u;
        return HAL_ERROR;
    }
    h->State = HAL_SD_STATE_BUSY;
    if (!hang) {
        stub_sdmmc.STA |= (transfer_error != 0u) ? transfer_error : SDMMC_FLAG_DATAEND;
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SD_WriteBlocks_DMA(SD_HandleTypeDef* h, const uint8_t* data, uint32_t lba, uint32_t count)
{
    const HAL_StatusTypeDef r = start_transfer(h, data, lba, count);
    if (r == HAL_OK) {
        writes++;
        last_write_from = data;
        memcpy(card[lba], data, count * HAL_SD_SECTOR_BYTES);
        busy_left = busy_polls;
        if (late_write_error > 0u) {
            late_write_error--;
            late_error_pending = true;
        }
    }
    return r;
}
HAL_StatusTypeDef HAL_SD_ReadBlocks_DMA(SD_HandleTypeDef* h, uint8_t* data, uint32_t lba, uint32_t count)
{
    const HAL_StatusTypeDef r = start_transfer(h, data, lba, count);
    if (r == HAL_OK) {
        memcpy(data, card[lba], count * HAL_SD_SECTOR_BYTES);
    }
    return r;
}
void HAL_SD_IRQHandler(SD_HandleTypeDef* h)
{
    if ((stub_sdmmc.STA & SDMMC_FLAG_DATAEND) == 0u) {
        h->ErrorCode |= stub_sdmmc.STA;
    }
    stub_sdmmc.STA = 0u;
    h->State = HAL_SD_STATE_READY;
}
HAL_StatusTypeDef HAL_SD_Abort(SD_HandleTypeDef* h)
{
    aborts++;
    h->ErrorCode |= 0x4u;
    return HAL_ERROR; /* the worst case: the state stays busy */
}

static bool start(void)
{
    uint32_t sectors = 1u;
    const bool ok = hal_sd_init(&sectors);
    TEST_ASSERT_EQUAL_UINT32(ok ? CARD_SECTORS : 0u, sectors);
    return ok;
}

static void test_a_card_that_comes_later_is_found_without_a_reset(void)
{
    card_present = false;
    TEST_ASSERT_FALSE(start());
    TEST_ASSERT_FALSE(hal_sd_write(stub_axi, 0u, 1u)); /* refused without touching the card */
    TEST_ASSERT_EQUAL_UINT32(0u, writes);
    card_present = true;
    TEST_ASSERT_TRUE(start());
    TEST_ASSERT_TRUE(hal_sd_write(stub_axi, 0u, 1u));
}

static void test_one_failed_start_is_retried_at_once(void)
{
    init_errors = 1u;
    TEST_ASSERT_TRUE(start());
    TEST_ASSERT_EQUAL_UINT32(2u, peripheral_resets);
    init_errors = 2u;
    TEST_ASSERT_FALSE(start());
}

static void test_an_error_while_programming_is_a_failed_write(void)
{
    TEST_ASSERT_TRUE(start());
    busy_polls = 3u;
    TEST_ASSERT_TRUE(hal_sd_write(stub_axi, 1u, 8u));
    late_write_error = 1u;
    TEST_ASSERT_FALSE(hal_sd_write(stub_axi, 1u, 8u));
    TEST_ASSERT_FALSE(hal_sd_write(stub_axi, 1u, 8u)); /* off until the next start */
    TEST_ASSERT_TRUE(start());
    TEST_ASSERT_TRUE(hal_sd_write(stub_axi, 1u, 8u));
}

static void test_a_transfer_error_is_reported(void)
{
    static const uint32_t flags[] = {SDMMC_FLAG_DCRCFAIL, SDMMC_FLAG_DTIMEOUT, SDMMC_FLAG_TXUNDERR, SDMMC_FLAG_RXOVERR};
    uint8_t data[HAL_SD_SECTOR_BYTES];
    for (uint32_t i = 0u; i < sizeof flags / sizeof flags[0]; i++) {
        transfer_error = 0u;
        TEST_ASSERT_TRUE(start());
        transfer_error = flags[i];
        TEST_ASSERT_FALSE(hal_sd_read(data, 0u, 1u));
    }
}

static void test_a_hanging_transfer_ends_and_the_card_can_be_started_again(void)
{
    TEST_ASSERT_TRUE(start());
    hang = true;
    const uint32_t since = now_ms;
    TEST_ASSERT_FALSE(hal_sd_write(stub_axi, 0u, 1u));
    TEST_ASSERT_UINT32_WITHIN(5u, SD_TIMEOUT_MS, now_ms - since);
    TEST_ASSERT_EQUAL_UINT32(1u, aborts);
    hang = false;
    TEST_ASSERT_TRUE(start());
    TEST_ASSERT_TRUE(hal_sd_write(stub_axi, 0u, 1u));
}

static void test_a_card_that_stays_busy_is_an_error(void)
{
    TEST_ASSERT_TRUE(start());
    busy_polls = UINT32_MAX;
    const uint32_t since = now_ms;
    TEST_ASSERT_FALSE(hal_sd_write(stub_axi, 0u, 1u));
    TEST_ASSERT_UINT32_WITHIN(5u, SD_TIMEOUT_MS, now_ms - since);
}

/* start_transfer() checks every buffer that reaches the DMA. */
static void test_data_the_dma_cannot_take_goes_through_the_bounce_buffer(void)
{
    static uint8_t elsewhere[3u * HAL_SD_SECTOR_BYTES + 8u];
    uint8_t* const places[] = {&elsewhere[4], &stub_axi[4], &stub_axi[AXI_SRAM_BYTES - (2u * HAL_SD_SECTOR_BYTES)]};
    uint8_t back[2u * HAL_SD_SECTOR_BYTES];
    TEST_ASSERT_TRUE(start());
    for (uint32_t p = 0u; p < 3u; p++) {
        for (uint32_t i = 0u; i < sizeof back; i++) {
            places[p][i] = (uint8_t)((i * 7u) + p + (i >> 8));
        }
        writes = 0u;
        TEST_ASSERT_TRUE(hal_sd_write(places[p], 10u, 2u));
        TEST_ASSERT_EQUAL_UINT32((p == 2u) ? 1u : 2u, writes);
        TEST_ASSERT_TRUE((last_write_from == bounce) == (p != 2u));
        memset(back, 0, sizeof back);
        TEST_ASSERT_TRUE(hal_sd_read(back, 10u, 2u));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(places[p], back, sizeof back);
    }
    /* aligned and inside at the start, but the end is outside */
    TEST_ASSERT_FALSE(dma_can_take(&stub_axi[AXI_SRAM_BYTES - HAL_SD_SECTOR_BYTES], 2u * HAL_SD_SECTOR_BYTES));
    TEST_ASSERT_FALSE(hal_sd_write(stub_axi, 0u, 0u));
    TEST_ASSERT_FALSE(hal_sd_read(back, 0u, 0u));
}

static void test_the_cache_is_maintained_only_while_it_is_on(void)
{
    uint8_t data[HAL_SD_SECTOR_BYTES];
    TEST_ASSERT_TRUE(start());
    TEST_ASSERT_TRUE(hal_sd_write(stub_axi, 0u, 1u));
    TEST_ASSERT_TRUE(hal_sd_read(data, 0u, 1u));
    TEST_ASSERT_EQUAL_UINT32(0u, cleans + invalidates);
    stub_scb.CCR = SCB_CCR_DC_Msk;
    TEST_ASSERT_TRUE(hal_sd_write(stub_axi, 0u, 1u));
    TEST_ASSERT_TRUE(hal_sd_read(data, 0u, 1u));
    TEST_ASSERT_EQUAL_UINT32(1u, cleans);
    TEST_ASSERT_EQUAL_UINT32(2u, invalidates);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_card_that_comes_later_is_found_without_a_reset);
    RUN_TEST(test_one_failed_start_is_retried_at_once);
    RUN_TEST(test_an_error_while_programming_is_a_failed_write);
    RUN_TEST(test_a_transfer_error_is_reported);
    RUN_TEST(test_a_hanging_transfer_ends_and_the_card_can_be_started_again);
    RUN_TEST(test_a_card_that_stays_busy_is_an_error);
    RUN_TEST(test_data_the_dma_cannot_take_goes_through_the_bounce_buffer);
    RUN_TEST(test_the_cache_is_maintained_only_while_it_is_on);
    return UNITY_END();
}
