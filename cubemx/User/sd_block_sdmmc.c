/**
 * @file sd_block_sdmmc.c
 * @brief hal/sd_block.h on SDMMC1 (4-bit, 20 MHz) for the ride log card (D-154), see sd_block_sdmmc.h.
 *
 * No interrupt: the transfer runs on the peripheral's internal DMA, and the log task, the lowest
 * task of the image, polls its flags and then runs the HAL's handler itself. The handler sends the
 * stop command and busy-waits for the answer, which must never happen in an ISR above the comms and
 * EKF tasks. While it polls, only the idle and the timer service task lose time.
 *
 * Every wait ends, but not soon in every case:
 * - data waits: SDMMC_SWDATATIMEOUT and SDMMC_DATATIMEOUT, 1 s each (cubemx/CMakeLists.txt; the HAL
 *   default is 49 days), and SD_TIMEOUT_MS for the loops here, checked between two HAL calls;
 * - command waits: the HAL counts loop passes, not time. The peripheral answers or reports a timeout
 *   within about 160 us at the 400 kHz start clock; only if it never sets a flag does one command take 10 s or more, and the
 *   stop command up to about 40 s (estimated from the machine code);
 * - a card that answers but never leaves its power-up state holds hal_sd_init() for about 80 s: two
 *   attempts of about 40 s (65535 tries each).
 *
 * HAL_SD_Init() is not used: it also reads the card status, which the driver does not need, with a
 * loop that has no limit on the bytes it stores (safety review m3).
 *
 * Host test on a stub HAL: tests/host/test_sd_block_sdmmc.c.
 * NOT VERIFIED on the board: built only with RTCORE_LOG_CARD.
 */
#include "sd_block_sdmmc.h"

#include "axi_sram.h"
#include "cmsis_os2.h"
#include "hal/sd_block.h"
#include "main.h"

#include <string.h>

/* SD specification: at most 250 ms (SDHC) or 500 ms (SDXC) busy after a write. */
#define SD_TIMEOUT_MS 1000u
/* Polled without a sleep for this long: most transfers are shorter than a tick. */
#define SD_SPIN_MS 2u
#define CACHE_LINE 32u
#define SD_ERROR_FLAGS (SDMMC_FLAG_DCRCFAIL | SDMMC_FLAG_DTIMEOUT | SDMMC_FLAG_RXOVERR | SDMMC_FLAG_TXUNDERR)

_Static_assert((SDMMC_SWDATATIMEOUT <= 1000u) && (SDMMC_DATATIMEOUT <= 20000000u),
               "the HAL waits for a card must be bounded (cubemx/CMakeLists.txt)");

extern SD_HandleTypeDef hsd1; /* Src/main.c; MX_SDMMC1_SD_Init() is not called (it resets the node without a card) */

/* For data the DMA cannot take where it is: outside AXI SRAM, or sharing a cache line. */
RTCORE_AXI_DATA static uint8_t bounce[HAL_SD_SECTOR_BYTES];
static bool started;

/* For the bench, read with a debugger (tests/bench/ride_log_card.md). Volatile: nothing reads it. */
static volatile struct {
    uint32_t sectors;      /* card size, 0: no card */
    uint32_t inits_failed;
    uint32_t writes;       /* transfers */
    uint32_t writes_failed;
    uint32_t write_ms_max; /* transfer and programming, 1 ms resolution */
} sd_stats;

void sd_block_sdmmc_boot(void)
{
    /* The values of the .ioc (MX_SDMMC1_SD_Init); 80 MHz / (2 x 2) = 20 MHz. */
    hsd1.Instance = SDMMC1;
    hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
    hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
    hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
    hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;
    hsd1.Init.ClockDiv = 2;
    HAL_SD_MspInit(&hsd1);
    hsd1.State = HAL_SD_STATE_READY;
}

static bool waited(uint32_t since)
{
    const uint32_t elapsed = HAL_GetTick() - since;
    if (elapsed >= SD_SPIN_MS) {
        (void)osDelay(1u);
    }
    return elapsed >= SD_TIMEOUT_MS;
}

/* The card has left the busy state and reported no error: written data is programmed. The card gives
 * a programming error only once, in its first status after the write, and HAL_SD_GetCardState() keeps
 * it in ErrorCode. */
static bool wait_card_ready(void)
{
    const uint32_t since = HAL_GetTick();
    bool ready = false;
    bool expired = false;
    while ((!ready) && (!expired) && (hsd1.ErrorCode == HAL_SD_ERROR_NONE)) {
        ready = HAL_SD_GetCardState(&hsd1) == HAL_SD_CARD_TRANSFER;
        if (!ready) {
            expired = waited(since);
        }
    }
    return ready && (hsd1.ErrorCode == HAL_SD_ERROR_NONE);
}

static bool wait_transfer(void)
{
    const uint32_t since = HAL_GetTick();
    bool expired = false;
    while ((hsd1.State == HAL_SD_STATE_BUSY) && (!expired)) {
        if ((SDMMC1->STA & (SDMMC_FLAG_DATAEND | SD_ERROR_FLAGS)) != 0u) {
            HAL_SD_IRQHandler(&hsd1);
        } else {
            expired = waited(since);
        }
    }
    if (expired) {
        (void)HAL_SD_Abort(&hsd1);
    }
    return (!expired) && (hsd1.ErrorCode == HAL_SD_ERROR_NONE);
}

static bool cache_is_on(void)
{
    /* Never maintain a D-cache that is off: after a reset its tags are undefined. */
    return (SCB->CCR & SCB_CCR_DC_Msk) != 0u;
}

/* data: in AXI SRAM and on whole cache lines. A failure keeps the card off until the next init. */
static bool write_direct(const uint8_t *data, uint32_t lba, uint32_t count)
{
    const uint32_t since = HAL_GetTick();
    if (cache_is_on()) {
        /* cppcheck-suppress misra-c2012-11.8 ; DEV-010: the CMSIS prototype is not const, a clean only reads */
        SCB_CleanDCache_by_Addr((uint8_t *)data, (int32_t)(count * HAL_SD_SECTOR_BYTES));
    }
    __DSB(); /* the data is in memory before the DMA starts */
    started = (HAL_SD_WriteBlocks_DMA(&hsd1, data, lba, count) == HAL_OK) && wait_transfer() && wait_card_ready();
    const uint32_t elapsed = HAL_GetTick() - since;
    sd_stats.writes++;
    if (!started) {
        sd_stats.writes_failed++;
    }
    if (elapsed > sd_stats.write_ms_max) {
        sd_stats.write_ms_max = elapsed;
    }
    return started;
}

static bool read_to_bounce(uint32_t lba)
{
    if (cache_is_on()) {
        SCB_InvalidateDCache_by_Addr(bounce, (int32_t)sizeof(bounce));
    }
    __DSB();
    started = (HAL_SD_ReadBlocks_DMA(&hsd1, bounce, lba, 1u) == HAL_OK) && wait_transfer() && wait_card_ready();
    __DSB(); /* the flag was read before the data is */
    if (cache_is_on()) {
        SCB_InvalidateDCache_by_Addr(bounce, (int32_t)sizeof(bounce)); /* lines fetched meanwhile */
    }
    return started;
}

static bool dma_can_take(const uint8_t *data, uint32_t bytes)
{
    /* cppcheck-suppress misra-c2012-11.4 ; DEV-010: the address decides whether the DMA reaches it */
    const uint32_t address = (uint32_t)data;
    return ((address % CACHE_LINE) == 0u) && (address >= D1_AXISRAM_BASE) &&
           (address < (D1_AXISRAM_BASE + AXI_SRAM_BYTES)) && (bytes <= ((D1_AXISRAM_BASE + AXI_SRAM_BYTES) - address));
}

static bool start_card(void)
{
    __HAL_RCC_SDMMC1_FORCE_RESET(); /* a transfer that hung must not outlive the retry */
    __HAL_RCC_SDMMC1_RELEASE_RESET();
    hsd1.State = HAL_SD_STATE_READY;
    hsd1.Lock = HAL_UNLOCKED;
    hsd1.Context = SD_CONTEXT_NONE;
    hsd1.ErrorCode = HAL_SD_ERROR_NONE; /* the HAL only adds to it: an old error would fail every retry */
    return (HAL_SD_InitCard(&hsd1) == HAL_OK) &&
           (HAL_SD_ConfigWideBusOperation(&hsd1, hsd1.Init.BusWide) == HAL_OK) && wait_card_ready();
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by hal/fatfs (own scan unit) */
bool hal_sd_init(uint32_t *sectors)
{
    /* Twice: a preemption at the wrong moment makes the HAL miss the card's bus width register. */
    started = start_card() || start_card();
    *sectors = started ? hsd1.SdCard.LogBlockNbr : 0u;
    sd_stats.sectors = *sectors;
    if (!started) {
        sd_stats.inits_failed++;
    }
    return started;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by hal/fatfs (own scan unit) */
bool hal_sd_read(uint8_t *data, uint32_t lba, uint32_t count)
{
    bool ok = started && (count > 0u); /* FatFs reads single sectors into its window */
    for (uint32_t i = 0u; ok && (i < count); i++) {
        ok = read_to_bounce(lba + i);
        if (ok) {
            (void)memcpy(&data[i * HAL_SD_SECTOR_BYTES], bounce, sizeof(bounce));
        }
    }
    return ok;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by hal/fatfs (own scan unit) */
bool hal_sd_write(const uint8_t *data, uint32_t lba, uint32_t count)
{
    bool ok = started && (count > 0u);
    if (ok && dma_can_take(data, count * HAL_SD_SECTOR_BYTES)) {
        ok = write_direct(data, lba, count);
    } else {
        for (uint32_t i = 0u; ok && (i < count); i++) {
            (void)memcpy(bounce, &data[i * HAL_SD_SECTOR_BYTES], sizeof(bounce));
            ok = write_direct(bounce, lba + i, 1u);
        }
    }
    return ok;
}
