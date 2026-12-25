/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define ARRAYLEN(a) (sizeof(a)/sizeof(*(a)))
#define UNUSED(x) ((void)(x))
#define FAST_CODE
#define FAST_DATA_ZERO_INIT
#define DMA_DATA
#define NOINLINE
#define __DMB()
#define __DSB()

static inline int constrain(int amt, int low, int high)
{
    if (amt < low) return low;
    if (amt > high) return high;
    return amt;
}

typedef struct { uint32_t CR, NDTR, PAR, M0AR, M1AR, FCR; } DMA_Stream_TypeDef;
typedef struct { volatile uint16_t SR, CR1, CR2, DR; } SPI_TypeDef;
typedef struct { uint32_t CR1, DIER, CCER, CCMR1, CCMR2, CCR1, CCR2, CCR3, CCR4, SMCR, PSC, ARR, CNT, EGR, SR; } TIM_TypeDef;
typedef SPI_TypeDef spiResource_t;
typedef TIM_TypeDef timerResource_t;
typedef int IO_t, osdDisplayPortDevice_e, spiDevice_e, rccPeriphTag_t, dmaIdentifier_e;
typedef int32_t timeDelta_t;
typedef uint32_t timeUs_t;
#define cmp32(a,b) ((int32_t)((a)-(b)))

static DMA_Stream_TypeDef dmaRegs[16];
static uint32_t dmaFlags[16];
static SPI_TypeDef spiRegs[3];
static TIM_TypeDef timRegs[9];
static struct { uint32_t CYCCNT, CTRL; } dwt = {0, 1};
static struct { uint32_t PCLK1_Frequency, PCLK2_Frequency; } mockClocks = { 42000000u, 84000000u };
typedef struct { uint32_t PCLK1_Frequency, PCLK2_Frequency; } RCC_ClocksTypeDef;
static void RCC_GetClocksFreq(RCC_ClocksTypeDef *c) { c->PCLK1_Frequency = mockClocks.PCLK1_Frequency; c->PCLK2_Frequency = mockClocks.PCLK2_Frequency; }

#define SPI1 (&spiRegs[0])
#define SPI2 (&spiRegs[1])
#define SPI3 (&spiRegs[2])
#define TIM1 (&timRegs[1])
#define TIM2 (&timRegs[2])
#define TIM3 (&timRegs[3])
#define TIM4 (&timRegs[4])
#define TIM5 (&timRegs[5])
#define TIM6 (&timRegs[6])
#define TIM7 (&timRegs[7])
#define TIM8 (&timRegs[8])
#define DWT (&dwt)

enum {
    DMA_IT_HTIF = 1u,
    DMA_IT_TCIF = 2u,
    DMA_IT_TEIF = 4u,
    DMA_IT_DMEIF = 8u,
    DMA_IT_FEIF = 16u,
    DMA_SxCR_EN = 1u, DMA_SxCR_MSIZE_0 = 2u, DMA_SxCR_PSIZE_0 = 4u, DMA_SxCR_MINC = 8u,
    DMA_SxCR_CIRC = 16u, DMA_SxCR_PL_1 = 32u, DMA_SxCR_DIR_0 = 64u, DMA_SxCR_HTIE = 128u,
    DMA_SxCR_TCIE = 256u, DMA_SxCR_TEIE = 512u, DMA_SxCR_DMEIE = 1024u,
    DWT_CTRL_CYCCNTENA_Msk = 1u,
    TIM_EGR_UG = 1u, TIM_DIER_UDE = 2u, TIM_DIER_CC1DE = 4u, TIM_DIER_CC2DE = 8u,
    TIM_DIER_CC3DE = 16u, TIM_DIER_CC4DE = 32u, TIM_CR1_ARPE = 4u, TIM_CR1_CEN = 1u,
    SPI_CR2_RXDMAEN = 1u, SPI_CR1_SPE = 64u, SPI_CR1_BR = 56u, SPI_CR1_DFF = 2048u,
    SPI_CR1_BR_Pos = 3u, SPI_CR1_CPOL = 2u, SPI_CR1_CPHA = 1u,
    SPI_CR1_LSBFIRST = 128u, SPI_CR1_MSTR = 4u, SPI_CR1_SSM = 512u, SPI_CR1_SSI = 256u,
    SPI_SR_BSY = 128u, SPI_SR_OVR = 64u, SPI_SR_MODF = 32u, SPI_SR_RXNE = 1u, SPI_SR_TXE = 2u,
    DMA1_ST0_HANDLER = 1, DMA1_ST1_HANDLER = 2, DMA1_ST2_HANDLER = 3, DMA1_ST3_HANDLER = 4,
    DMA1_ST4_HANDLER = 5, DMA1_ST5_HANDLER = 6, DMA1_ST6_HANDLER = 7, DMA1_ST7_HANDLER = 8,
    DMA2_ST0_HANDLER = 9, DMA2_ST1_HANDLER = 10, DMA2_ST2_HANDLER = 11, DMA2_ST3_HANDLER = 12,
    DMA2_ST4_HANDLER = 13, DMA2_ST5_HANDLER = 14, DMA2_ST6_HANDLER = 15, DMA2_ST7_HANDLER = 16,
    OWNER_OSD = 1, OWNER_SPI_SDI = 2, OWNER_SPI_SDO = 3, OWNER_MOTOR = 4,
    SPIDEV_1 = 0, SPIDEV_2 = 1, SPIDEV_3 = 2,
    OSD_DISPLAYPORT_DEVICE_MAX7456 = 1,
    HARDWARE_TIMER_DEFINITION_COUNT = 8,
    ENABLE = 1
};

typedef struct { int owner, index; } resourceOwner_t;
typedef struct descriptor dmaChannelDescriptor_t;
typedef void (*dmaCallbackHandlerFuncPtr)(dmaChannelDescriptor_t *);
struct descriptor {
    DMA_Stream_TypeDef *ref;
    int irqN;
    uint32_t flagsShift;
    resourceOwner_t resourceOwner;
    dmaCallbackHandlerFuncPtr irqHandlerCallback;
    uint32_t userParam, completeFlag;
};
static struct descriptor descriptors[16];

static void mockInitDescriptors(void)
{
    static const uint32_t stm32Shifts[8] = { 0, 6, 16, 22, 32, 38, 48, 54 };
    for (int i = 0; i < 16; i++) {
        descriptors[i].ref = &dmaRegs[i];
        descriptors[i].irqN = i;
        descriptors[i].flagsShift = stm32Shifts[i & 7];
    }
}

#define MOCK_DMA_SHIFT(d) ((d)->flagsShift > 31 ? ((d)->flagsShift - 32) : (d)->flagsShift)
#define DMA_GET_FLAG_STATUS(d, mask) (dmaFlags[(d)->irqN] & ((mask) << MOCK_DMA_SHIFT(d)))
#define DMA_CLEAR_FLAG(d, mask) (dmaFlags[(d)->irqN] &= ~((mask) << MOCK_DMA_SHIFT(d)))

typedef struct {
    TIM_TypeDef *TIMx;
    rccPeriphTag_t rcc;
} timerDef_t;
static const timerDef_t timerDefinitions[HARDWARE_TIMER_DEFINITION_COUNT] = {
    { TIM1, 1 }, { TIM2, 2 }, { TIM3, 3 }, { TIM4, 4 },
    { TIM5, 5 }, { TIM6, 6 }, { TIM7, 7 }, { TIM8, 8 },
};
static void RCC_ClockCmd(rccPeriphTag_t periph, int state) { (void)periph; (void)state; }
static uint32_t mockTimClkHz = 84000000u;
static uint32_t timerClockFromInstance(const timerResource_t *tim)
{
    if ((const TIM_TypeDef *)tim == TIM1 || (const TIM_TypeDef *)tim == TIM8) {
        return mockClocks.PCLK2_Frequency * 2u;
    }
    return mockTimClkHz;
}

static spiDevice_e spiDeviceByInstance(const spiResource_t *inst)
{
    if (inst == SPI1) return SPIDEV_1;
    if (inst == SPI2) return SPIDEV_2;
    if (inst == SPI3) return SPIDEV_3;
    return -1;
}

static struct testBus {
    struct { struct { SPI_TypeDef *instance; } spi; } busType_u;
    struct descriptor *dmaRx;
    struct descriptor *dmaTx;
} mockBus = {{{SPI2}}, &descriptors[3], &descriptors[4]};
typedef struct {
    struct testBus *bus;
    struct { struct { IO_t csnPin; } spi; } busType_u;
} extDevice_t;
static extDevice_t max7456Device = { .bus=&mockBus };
typedef struct { bool isEnabled; } taskInfo_t;
static uint32_t now, SystemCoreClock = 168000000u;
static bool budget = true, busy, enabled[16], pal;
static bool timReserved[9];
static unsigned devices = 1, priority[16], repaints;
#define getTaskInfo(id,p) ((p)->isEnabled=true)

typedef int displayPort_t;
typedef struct { bool batteryWarning, batteryCritical, linkQualityWarning; } osdGraphicsTelemetry_t;
typedef enum { OSD_GFX_LAYER_ALL = 0, OSD_GFX_LAYER_SLOW, OSD_GFX_LAYER_FAST } osdGfxLayer_e;
typedef struct { uint8_t (*fb)[30]; } max7456RasterCanvas_t;
typedef max7456RasterCanvas_t *displayCanvas_t;
static displayPort_t mockPort;
static uint8_t foreground[16 * 30];
static timeUs_t resumeRefreshAt = 0;
typedef struct { uint8_t enabled; } osdGraphicsConfig_t;
static osdGraphicsConfig_t mockGfxCfg = { .enabled = 1u };
static const osdGraphicsConfig_t *osdGraphicsConfig(void) { return &mockGfxCfg; }
#define OSD_GFX_BOOT_LOGO_ROWS 72u
#define OSD_GFX_BOOT_LOGO_COLS 26u
#define OSD_GFX_BOOT_LOGO_SLICES 4u
static uint8_t mockLogoRow[OSD_GFX_BOOT_LOGO_COLS];
static const uint8_t *osdGraphicsGetStockBootLogoRow(uint8_t row)
{
    memset(mockLogoRow, (row >= 26 && row <= 51) ? 0xAA : 0x55, sizeof(mockLogoRow));
    return mockLogoRow;
}
static displayPort_t *osdGetDisplayPort(osdDisplayPortDevice_e *type)
{
    if (type) *type = OSD_DISPLAYPORT_DEVICE_MAX7456;
    return &mockPort;
}
#define MAX7456_RASTER_PAL_HEIGHT 288
#define MAX7456_RASTER_NTSC_HEIGHT 234
#define MAX7456_RASTER_FB_COLS 30
#define OSD_ITEM_COUNT 128
#define osdAnalyzeActiveElements()
#define max7456RasterCanvasSetBuffer(ctx, buffer) ((ctx)->fb = (buffer))
#define max7456RasterCanvasInit(ctx, buffer, h, std) max7456RasterCanvasSetBuffer(ctx, buffer)
#define max7456RasterCanvasBind(canvas, ctx) (*(canvas) = (ctx))
#define displayCanvasResetDrawingState(canvas)
#define displayCanvasBeginFrame(canvas)
#define displayCanvasCommitFrame(canvas)
#define osdGraphicsCaptureTelemetry(tel)
#define osdGraphicsConfigHash() 0x12345678u
#define osdGraphicsPeekNextSliceTagLayer(cursor, tel, frame, over, retained, layer) 20u
#define osdGraphicsRenderActiveSliceLayer(canvas, tel, cursor, frame, over, retained, layer, tag) mockWidget(*(canvas), cursor, tag)
static bool mockWidget(displayCanvas_t canvas, uint8_t *cursor, uint8_t *tag)
{
    *tag = 20;
    const int y = 18 * (*cursor)++;
    canvas->fb[y][0] = 0xaa;
    canvas->fb[y][1] = 0;
    canvas->fb[y][29] = 0xaa;
    return *cursor == 12;
}
#define max7456GetForegroundBuffer() foreground
#define max7456ReadyForRaster() true
#define max7456GetRowsCount() (pal ? 16 : 13)
#define max7456RepaintAfterRaster() repaints++
static timeDelta_t mockNextStateTime = 60;
#define schedulerSetNextStateTime(x) (mockNextStateTime = (timeDelta_t)(x))
#define schedulerGetNextStateTime() (mockNextStateTime)
#define schedulerIgnoreTaskExecRate()
#define schedulerIgnoreTaskExecTime()
static uint32_t gyroUs = 125;
#define schedulerHasGyroBudget(x) (budget && (x) <= gyroUs)
#define spiIsBusy(d) busy
#define spiGetExtDeviceCount(d) devices
#define SPI_DEV_TO_CFG(x) ((x)+1)
#define micros() now
#define microsISR() now
#define millis() (now/1000)
#define NVIC_GetPendingIRQ(x) false
#define NVIC_GetPriority(x) priority[x]
#define NVIC_SetPriority(x,p) (priority[x]=(p))
#define NVIC_GetEnableIRQ(x) enabled[x]
#define NVIC_DisableIRQ(x) (enabled[x]=false)
#define NVIC_EnableIRQ(x) (enabled[x]=true)
#define NVIC_ClearPendingIRQ(x)
#define NVIC_BUILD_PRIORITY(a,b) 3
#define dmaGetOwner(i) (&descriptors[(i)-1].resourceOwner)
#define dmaGetDescriptorByIdentifier(i) (&descriptors[(i)-1])
#define dmaEnable(i) ((void)(i))
static bool timerReserveTimebase(int n, int owner)
{
    (void)owner;
    if (n <= 0 || n > 8 || timReserved[n]) return false;
    timReserved[n] = true;
    return true;
}
static void timerReleaseTimebase(int n, int owner)
{
    (void)owner;
    if (n > 0 && n <= 8) timReserved[n] = false;
}
static bool dmaAllocate(int id, int owner, int index)
{
    if (dmaGetOwner(id)->owner) return false;
    *dmaGetOwner(id) = (resourceOwner_t){owner, index};
    return true;
}
static void dmaRelease(int id, int owner, int index)
{
    assert(dmaGetOwner(id)->owner == owner && dmaGetOwner(id)->index == index);
    *dmaGetOwner(id) = (resourceOwner_t){0};
}
static void dmaSetHandler(int id, dmaCallbackHandlerFuncPtr cb, int prio, int user)
{
    descriptors[id - 1].irqHandlerCallback = cb;
    descriptors[id - 1].userParam = user;
    enabled[id - 1] = true;
    priority[id - 1] = prio;
}
static uint8_t chip[256], addr;
static bool firstByte, badFont;
static unsigned nvmReads;
#define IOHi(x) ((void)(x))
#define IOLo(x) (firstByte=true)
static void rasterGenerate3cGlyph(uint8_t slot, uint8_t out[54]);
static void rasterGenerateSubGlyph(uint8_t slot, uint8_t out[54]);
static void rasterGenerateAlphaGlyph(uint8_t slot, uint8_t out[54]);
static uint8_t transfer(uint8_t value)
{
    if (firstByte) {
        firstByte = false;
        addr = value;
        return 0;
    }
    if (addr == 0xC0) {
        const uint8_t slot = chip[9];
        uint8_t buf[54];
        if (slot < 0xc8) rasterGenerate3cGlyph(slot, buf);
        else if (slot < 0xde) rasterGenerateSubGlyph(slot, buf);
        else rasterGenerateAlphaGlyph(slot, buf);
        return buf[chip[10]] ^ badFont;
    }
    if (addr & 128) return chip[addr & 127];
    if (addr == 8) {
        assert(value == 0x50);
        nvmReads++;
    }
    chip[addr] = (addr == 4 && value == 4) ? 0 : value;
    return 0;
}
