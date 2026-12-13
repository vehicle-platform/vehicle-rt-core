#ifndef STUB_HAL_MAIN_H
#define STUB_HAL_MAIN_H

/* The part of the STM32H7 HAL that cubemx/User/sd_block_sdmmc.c uses, for test_sd_block_sdmmc.c: the
 * same names, with the behaviour that matters (ErrorCode only grows, errors reported once). */

#include <stdint.h>

#define SDMMC_SWDATATIMEOUT 1000u
#define SDMMC_DATATIMEOUT 20000000u

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { HAL_SD_STATE_RESET, HAL_SD_STATE_READY, HAL_SD_STATE_BUSY } HAL_SD_StateTypeDef;
#define HAL_UNLOCKED 0u
#define HAL_SD_ERROR_NONE 0u
#define HAL_SD_CARD_TRANSFER 4u
#define SD_CONTEXT_NONE 0u

#define SDMMC_CLOCK_EDGE_RISING 0u
#define SDMMC_CLOCK_POWER_SAVE_DISABLE 0u
#define SDMMC_BUS_WIDE_4B 1u
#define SDMMC_HARDWARE_FLOW_CONTROL_DISABLE 0u
#define SDMMC_FLAG_DCRCFAIL 0x02u
#define SDMMC_FLAG_DTIMEOUT 0x08u
#define SDMMC_FLAG_TXUNDERR 0x10u
#define SDMMC_FLAG_RXOVERR 0x20u
#define SDMMC_FLAG_DATAEND 0x100u

typedef struct {
    uint32_t STA;
} SDMMC_TypeDef;
extern SDMMC_TypeDef stub_sdmmc;
#define SDMMC1 (&stub_sdmmc)

typedef struct {
    SDMMC_TypeDef* Instance;
    struct {
        uint32_t ClockEdge, ClockPowerSave, BusWide, HardwareFlowControl, ClockDiv;
    } Init;
    uint32_t Lock;
    HAL_SD_StateTypeDef State;
    uint32_t Context;
    uint32_t ErrorCode;
    struct {
        uint32_t LogBlockNbr;
    } SdCard;
} SD_HandleTypeDef;

uint32_t HAL_GetTick(void);
void HAL_SD_MspInit(SD_HandleTypeDef* h);
HAL_StatusTypeDef HAL_SD_InitCard(SD_HandleTypeDef* h);
HAL_StatusTypeDef HAL_SD_ConfigWideBusOperation(SD_HandleTypeDef* h, uint32_t width);
uint32_t HAL_SD_GetCardState(SD_HandleTypeDef* h);
HAL_StatusTypeDef HAL_SD_WriteBlocks_DMA(SD_HandleTypeDef* h, const uint8_t* data, uint32_t lba, uint32_t count);
HAL_StatusTypeDef HAL_SD_ReadBlocks_DMA(SD_HandleTypeDef* h, uint8_t* data, uint32_t lba, uint32_t count);
void HAL_SD_IRQHandler(SD_HandleTypeDef* h);
HAL_StatusTypeDef HAL_SD_Abort(SD_HandleTypeDef* h);

void stub_peripheral_reset(void);
#define __HAL_RCC_SDMMC1_FORCE_RESET() stub_peripheral_reset()
#define __HAL_RCC_SDMMC1_RELEASE_RESET() ((void)0)

typedef struct {
    uint32_t CCR;
} stub_scb_t;
extern stub_scb_t stub_scb;
#define SCB (&stub_scb)
#define SCB_CCR_DC_Msk 0x10000u
void SCB_CleanDCache_by_Addr(void* addr, int32_t size);
void SCB_InvalidateDCache_by_Addr(void* addr, int32_t size);
#define __DSB() ((void)0)

/* A block of test memory plays AXI SRAM; the driver compares the low 32 bits of the address. */
extern uint8_t stub_axi[];
#define D1_AXISRAM_BASE ((uint32_t)(uintptr_t)stub_axi)

#endif /* STUB_HAL_MAIN_H */
