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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if ENABLE_MAX7456_RASTER

#include "build/build_config.h"
#include "common/maths.h"
#include "common/utils.h"
#include "drivers/bus.h"
#include "drivers/bus_spi.h"
#include "drivers/display.h"
#include "drivers/dma.h"
#include "drivers/io.h"
#include "drivers/max7456.h"
#include "drivers/max7456_raster_canvas.h"
#include "drivers/max7456_raster.h"
#include "drivers/nvic.h"
#include "drivers/time.h"
#include "drivers/timer.h"
#include "fc/tasks.h"
#include "osd/osd.h"
#include "osd/osd_elements.h"
#include "osd/osd_graphics.h"
#include "pg/osd_graphics.h"
#include "platform/dma.h"
#include "platform/rcc.h"
#include "platform/timer.h"
#include "scheduler/scheduler.h"

extern extDevice_t max7456Device;

// ============================================================================
// Constants & Framebuffers
// ============================================================================
#define RASTER_FB_COLS          30u
#define RASTER_FB_H             288u
#define RASTER_GLYPH_BASE       0xA0u
#define RASTER_GLYPH_COUNT      40u     // 0xA0..0xC7 (3-color 4-macro-px = 120x288)
#define RASTER_SUB_BASE         0xC8u
#define RASTER_SUB_COUNT        22u     // 0xC8..0xDD (360x288 1-OSD-px sub-cell edges)
#define RASTER_ALPHA_BASE       0xDEu
#define RASTER_ALPHA_COUNT      3u      // 0xDE..0xE0 (native 1-OSD-px micro-alpha glyphs)

#define RASTER_PX_BLACK         0u
#define RASTER_PX_TRANS         1u
#define RASTER_PX_WHITE         2u

#define RASTER_BLOCK_LINES          2u
#define RASTER_SLOTS_PER_LINE_MAX   68u
#define RASTER_OSDM_REG             0x2Du   // 110 ns rise/fall + 120 ns mux switch
#define RASTER_ANIM_DIV             1u      // full field rate (60 Hz NTSC / 50 Hz PAL)
#define RASTER_HALF_WORDS_MAX       (RASTER_BLOCK_LINES * RASTER_SLOTS_PER_LINE_MAX)
#define RASTER_SPI_FAST_MAX_HZ      22000000u
#define RASTER_SPI_FAST_MIN_HZ      8000000u
#define RASTER_SPI_SLOW_MAX_HZ      10800000u

#if defined(STM32H7) || defined(STM32H5) || defined(STM32C5) || defined(STM32N6)
#define RASTER_SPI_V3               1
#else
#define RASTER_SPI_V3               0
#endif

#if defined(STM32C5)
// On STM32C5, AFCNTR=1 forces the SPI peripheral to drive its hardware NSS pin,
// which can override a software-managed CS on an off-bus chip.
#define RASTER_SPI_V3_CFG2          (SPI_CFG2_MASTER | SPI_CFG2_SSM)
#else
#define RASTER_SPI_V3_CFG2          (SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_AFCNTR)
#endif

#if defined(STM32H5) || defined(STM32C5) || defined(STM32N6)
#define RASTER_DMA_XPDMA            1
#else
#define RASTER_DMA_XPDMA            0
#endif

#if defined(STM32H7) || defined(STM32G4) || defined(AT32F4)
#define RASTER_USE_DMAMUX           1
#else
#define RASTER_USE_DMAMUX           0
#endif

#if RASTER_USE_DMAMUX || RASTER_DMA_XPDMA
#define RASTER_FLEX_DMA             1
#else
#define RASTER_FLEX_DMA             0
#endif

#if defined(STM32G4) || defined(AT32F4)
#define RASTER_DMA_CH_BASED         1
#else
#define RASTER_DMA_CH_BASED         0
#endif

#if defined(STM32H7) || defined(STM32N6)
#define RASTER_USE_DCACHE           1
#else
#define RASTER_USE_DCACHE           0
#endif

#if defined(AT32F4)
typedef spi_type rasterSpi_t;
#else
typedef SPI_TypeDef rasterSpi_t;
#endif

#if RASTER_DMA_XPDMA
#define RASTER_DMA_ERR_MASK         (DMA_IT_TEIF | DMA_CSR_ULEF | DMA_CSR_USEF)
#elif defined(STM32H7)
#define RASTER_DMA_ERR_MASK         (DMA_IT_TEIF | DMA_IT_DMEIF | DMA_IT_FEIF)
#elif defined(STM32G4) || defined(AT32F4)
#define RASTER_DMA_ERR_MASK         (DMA_IT_TEIF)
#else
#define RASTER_DMA_ERR_MASK         (DMA_IT_TEIF | DMA_IT_DMEIF | DMA_IT_FEIF)
#endif
#define RASTER_DMA_ALL_MASK         (RASTER_DMA_ERR_MASK | DMA_IT_HTIF | DMA_IT_TCIF)

#if defined(__GNUC__) && !defined(__clang__)
#define RASTER_HOT_OPT              __attribute__((optimize("O2")))
#define RASTER_BULK_OPT             __attribute__((optimize("O2", "no-tree-loop-distribute-patterns")))
#else
#define RASTER_HOT_OPT
#define RASTER_BULK_OPT
#endif

#if defined(STM32G4) || defined(STM32F411xE) || defined(STM32C562xx)
#define RASTER_USE_BASE_LAYER       0
#else
#define RASTER_USE_BASE_LAYER       1
#endif

#if defined(STM32F722xx)
// F722 has only 16 KB ITCM_RAM and 64 KB DTCM_RAM, while SRAM1 has 176 KB.
#define RASTER_FAST_CODE
#define RASTER_FAST_DATA
#else
#define RASTER_FAST_CODE            FAST_CODE
#define RASTER_FAST_DATA            FAST_DATA_ZERO_INIT
#endif

typedef uint8_t rasterImage_t[RASTER_FB_H][RASTER_FB_COLS];
static RASTER_FAST_DATA __attribute__((aligned(4))) rasterImage_t rasterImages[2];
#if RASTER_USE_BASE_LAYER
static RASTER_FAST_DATA __attribute__((aligned(4))) rasterImage_t rasterBaseLayer;
#endif
static uint8_t (*rasterFb)[RASTER_FB_COLS];
static volatile uint8_t rasterFront;
static volatile bool rasterReady;
static RASTER_FAST_DATA uint16_t rasterSentRow[16][RASTER_FB_COLS];
static RASTER_FAST_DATA uint8_t  rasterSentRaw[16][RASTER_FB_COLS];
static RASTER_FAST_DATA uint8_t  rasterTextLayers[2][16][RASTER_FB_COLS];
static volatile uint8_t rasterTextFront;
static volatile bool rasterTextPending;
// Published with rasterImages. A set bit means equal raster bytes inside one
// hardware character row, where the native text overlay is also constant.
static RASTER_FAST_DATA uint32_t rasterRepeatMap[2][(RASTER_FB_H + 31u) / 32u];
static int16_t rasterRepeatNextY;

// DMA buffers MUST be in main SRAM (DMA1 cannot access CCMRAM)
static DMA_DATA uint16_t rasterTxBuf[2 * RASTER_HALF_WORDS_MAX];
static DMA_DATA uint16_t rasterRxBuf[2 * RASTER_HALF_WORDS_MAX];
#if RASTER_DMA_XPDMA
typedef struct {
    uint32_t cbr1;
    uint32_t addr; // CSAR for TX (USA), CDAR for RX (UDA)
    uint32_t cllr;
} __attribute__((aligned(32))) rasterXpDmaNode_t;
static DMA_DATA rasterXpDmaNode_t rasterTxNode;
static DMA_DATA rasterXpDmaNode_t rasterRxNode;
#endif

// ============================================================================
// Runtime State & Timing Telemetry
// ============================================================================
static volatile bool rasterHoldOsd = false;
static volatile bool rasterDmaActive = false;
static uint8_t rasterSlotsPerLine = RASTER_SLOTS_PER_LINE_MAX;
static uint8_t rasterRadarEnd = 12u;
static uint8_t rasterTargetSlot = 4u;
static uint8_t rasterQSlot = 20u;
static uint32_t rasterCpuClkMhz = 168u;
static uint32_t rasterTimClkMhz = 84u;
static uint16_t rasterNomArr = 78u;
static uint16_t rasterLine0 = 16u;
static bool rasterIsPal = true;

static volatile uint8_t rasterPllLocked = 0;
static volatile uint8_t rasterLockStreak = 0;
static volatile bool rasterPrevVsActive = false;
static volatile int32_t rasterCurLine = -1;
static volatile uint8_t rasterLastParity = 2;
static uint8_t rasterSavedVm0 = 0x48u;
static uint8_t rasterStartStat = 0x00u;
static volatile uint32_t rasterFieldLenMin = 9999;
static volatile uint32_t rasterFieldLenMax = 0;
static volatile uint32_t rasterLinesSinceVsRise = 0;

static volatile uint32_t rasterFields = 0;
static volatile uint32_t rasterLinesTotal = 0;
static volatile uint32_t rasterLockedLines = 0;
static volatile uint32_t rasterHsHits = 0;
static volatile uint32_t rasterHsMiss = 0;
static volatile uint32_t rasterParityAltOk = 0;
static volatile uint32_t rasterParityAltErr = 0;
static volatile uint32_t rasterBudgetClips = 0;
static volatile uint32_t rasterSpiOvr = 0;
static volatile uint32_t rasterIsrCount = 0;
static volatile uint32_t rasterIsrUsMax = 0;
static volatile uint64_t rasterIsrCyclesSum = 0;
static volatile int32_t  rasterSlotMin = 999;
static volatile int32_t  rasterSlotMax = -999;

static volatile uint32_t rasterLastAnimField = 0;
static volatile uint32_t rasterAnimFrames = 0;
static volatile uint32_t rasterRenderUsMax = 0;
static volatile uint8_t rasterRenderMaxTag = 0;
static uint8_t rasterCurSliceTag = 0;
#define RASTER_SLICE_KEYS 34u
#define RASTER_SLICE_SHIFT 4u
static uint16_t rasterSliceDurFrac[RASTER_SLICE_KEYS];

static uint32_t rasterSlices, rasterDeferrals;
static uint8_t rasterSyncRetries;
static volatile uint32_t rasterRepeats, rasterUnsent, rasterUnsentColumns;
static volatile uint16_t rasterLastUnsentY;
static volatile uint32_t rasterLastIrqUs;
typedef enum { RASTER_OK, RASTER_HSYNC, RASTER_VSYNC, RASTER_SOURCE, RASTER_DMA, RASTER_STALL, RASTER_IO, RASTER_BUDGET } rasterFault_e;
static volatile rasterFault_e rasterFault;
static uint16_t rasterMissStreak, rasterVsWidth, rasterUnlockedLines;
static bool rasterHaveRise;
static bool rasterFontVerified;
static bool rasterIoFailed;
static uint8_t rasterExpectedHalf;

static uint32_t rasterSavedCr1 = 0;
static uint32_t rasterSavedCr2 = 0;
#if RASTER_SPI_V3
static uint32_t rasterSavedCfg1 = 0;
static uint32_t rasterSavedCfg2 = 0;
#endif
static uint16_t rasterPreloadedMask;
static uint8_t rasterPrevEnd[2 * RASTER_BLOCK_LINES];

static struct {
    rasterSpi_t *spi;
    spiDevice_e spiDev;
    TIM_TypeDef *tim;
    int8_t timNum;
    rccPeriphTag_t timRcc;
    dmaIdentifier_e txDmaId;
    dmaIdentifier_e rxDmaId;
    dmaChannelDescriptor_t *txDesc;
    dmaChannelDescriptor_t *rxDesc;
    uint32_t txDmaReq;
    uint32_t rxDmaReq;
    uint8_t rxTimerCc;
    uint8_t brIdxFast;
    uint8_t brIdxSlow;
    uint32_t spiClkFastHz;
    uint32_t timClkHz;
} rasterHw;

typedef enum {
    RASTER_OFF, RASTER_FONT_BEGIN, RASTER_FONT_SELECT, RASTER_FONT_BUSY, RASTER_FONT_READ,
    RASTER_PREPARE, RASTER_SCENE, RASTER_SAVE, RASTER_SETTLE, RASTER_CLEAR, RASTER_SETUP, RASTER_INITIAL,
    RASTER_RUNNING, RASTER_DRAIN, RASTER_RESTORE, RASTER_FAILED
} rasterPhase_e;
static rasterPhase_e phase;
static unsigned step;
static uint32_t since;
static volatile bool cancel;
static uint8_t fontSlot;
static uint8_t expectedGlyph[54];

static bool rasterBootAutoStartPending = false;
static bool rasterBootSplashPending = false;
static bool rasterBootSplashActive = false;
static bool rasterBootLogoDrawn = false;
static timeUs_t rasterBootSplashDurationUs = 0;
static timeUs_t rasterBootSplashEndUs = 0;
static uint8_t rasterBootLogoSlice = 0;
static uint8_t rasterBootSplashAttempts = 0;

static max7456RasterCanvas_t rasterCanvasCtx;
static displayCanvas_t rasterCanvas;
static osdGraphicsTelemetry_t rasterGfxTel;
static uint32_t rasterGfxFrameIndex;
static uint32_t rasterGfxLastClips;
static uint8_t rasterGfxSlice;
static uint8_t rasterGfxItemCursor;
static bool rasterGfxOverloaded;
typedef enum { RASTER_TEXT_IDLE = 0, RASTER_TEXT_COPY } rasterTextState_e;
static rasterTextState_e rasterTextState;
static bool rasterTextPrimed;
static bool rasterTextCopyRequested;
static bool rasterSuppressWidgets;
static uint8_t rasterTextCopyRow;
static uint8_t rasterGraphicsSteps;
#if RASTER_USE_BASE_LAYER
static uint32_t rasterBaseHash;
static bool rasterBaseValid;
static bool rasterBaseBuilding;
#endif

typedef struct {
#if RASTER_DMA_XPDMA
    uint32_t ccr, ctr1, ctr2, cbr1, csar, cdar, clbar, cllr;
#elif RASTER_DMA_CH_BASED
    uint32_t ccr, cndtr, cpar, cmar;
#else
    uint32_t cr, ndtr, par, m0ar, m1ar, fcr;
#endif
} rasterStream_t;

static struct {
    rasterStream_t tx, rx;
#if RASTER_USE_DMAMUX
    uint32_t txMuxCcr, rxMuxCcr;
#elif !RASTER_FLEX_DMA
    uint32_t ccer, ccmr1, ccmr2, ccr;
#endif
    uint32_t cr1, psc, arr, cnt;
    uint32_t priority, userParam, completeFlag;
    dmaCallbackHandlerFuncPtr callback;
    bool txAllocated, rxAllocated, txEnabled, rxEnabled;
    bool hasRoute;
    uint8_t vm1, osdm, dmm, rb[16];
} saved;

static bool rasterRequest(bool verify);

// ============================================================================
// Slice Duration Predictor & Window Gating
// ============================================================================
static uint8_t rasterTagToKey(uint8_t tag)
{
    if (tag == 42u) {
        return 33u; // Scanline comparison
    }
    if (tag == 41u) {
        return 29u; // Publish frame with no remaining visible widgets
    }
    if (tag == 0u) {
        return 0u;
    }
    if (tag <= 9u) {
        return 1u;
    }
    if (tag >= 10u && tag <= 17u) {
        return (uint8_t)(2u + (tag - 10u)); // keys 2..9: individual AHI bands
    }
    if (tag == 18u) {
        return 27u; // second half of center battery arc
    }
    if (tag == 19u) {
        return 10u; // AHI pitch ladder upper (-20/-10 deg)
    }
    if (tag == 32u) {
        return 28u; // AHI pitch ladder lower (+10/+20 deg)
    }
    if (tag >= 33u && tag <= 35u) {
        return (uint8_t)(30u + (tag - 33u)); // radar fill, rings and label
    }
    if (tag >= 20u && tag <= 31u) {
        return (uint8_t)(11u + (tag - 20u)); // keys 11..22: individual graphic elements
    }
    if (tag == 40u) {
        return 23u; // frame start
    }
    if (tag == 50u) {
        return 24u; // hybrid text element step
    }
    if (tag == 52u) {
        return 25u; // hybrid text layer copy step
    }
    return 26u;
}

static uint16_t rasterSlicePredictUs(uint8_t key)
{
    const uint16_t est = (key < RASTER_SLICE_KEYS) ? (uint16_t)(rasterSliceDurFrac[key] >> RASTER_SLICE_SHIFT) : 20u;
    const uint16_t req = (uint16_t)(est + 12u);
    if (req < 14u) {
        return 14u;
    }
    return (req > 68u) ? 68u : req;
}

static void rasterSliceUpdateDur(uint8_t key, uint32_t elapsedUs)
{
    if (key >= RASTER_SLICE_KEYS) {
        return;
    }
    const uint16_t clamped = (uint16_t)MIN(elapsedUs, 110u);
    const uint16_t sampleFrac = (uint16_t)(clamped << RASTER_SLICE_SHIFT);
    const uint16_t curFrac = rasterSliceDurFrac[key];
    if (sampleFrac > curFrac) {
        rasterSliceDurFrac[key] = sampleFrac;
    } else if (curFrac > (8u << RASTER_SLICE_SHIFT)) {
        const uint16_t floorFrac = 8u << RASTER_SLICE_SHIFT;
        const uint16_t diff = (uint16_t)(curFrac - sampleFrac);
        const uint16_t drop = (diff >> 3) > 2u ? (uint16_t)(diff >> 3) : 2u;
        rasterSliceDurFrac[key] = (curFrac > floorFrac + drop) ? (uint16_t)(curFrac - drop) : floorFrac;
    }
}

static void rasterSliceInitDurations(void)
{
    for (unsigned i = 0; i < RASTER_SLICE_KEYS; i++) {
        rasterSliceDurFrac[i] = 20u << RASTER_SLICE_SHIFT;
    }
    rasterSliceDurFrac[0] = 20u << RASTER_SLICE_SHIFT;
    rasterSliceDurFrac[1] = 14u << RASTER_SLICE_SHIFT;
    rasterSliceDurFrac[23] = 18u << RASTER_SLICE_SHIFT;
    rasterSliceDurFrac[24] = 18u << RASTER_SLICE_SHIFT;
    rasterSliceDurFrac[25] = 24u << RASTER_SLICE_SHIFT;
    rasterSliceDurFrac[33] = 16u << RASTER_SLICE_SHIFT;
}

static inline uint32_t rasterDmaGetNdtr(const dmaChannelDescriptor_t *desc)
{
#if defined(AT32F4)
    return ((DMA_Channel_TypeDef *)desc->ref)->dtcnt;
#elif RASTER_DMA_XPDMA
    return (((DMA_Channel_TypeDef *)desc->ref)->CBR1 & DMA_CBR1_BNDT) >> 1;
#elif RASTER_DMA_CH_BASED
    return ((DMA_Channel_TypeDef *)desc->ref)->CNDTR;
#else
    return ((DMA_Stream_TypeDef *)desc->ref)->NDTR;
#endif
}

static inline bool rasterDmaIsEnabled(const dmaChannelDescriptor_t *desc)
{
#if defined(AT32F4)
    return (((DMA_Channel_TypeDef *)desc->ref)->ctrl & DMA_CCR_EN) != 0u;
#elif RASTER_DMA_XPDMA
    return (((DMA_Channel_TypeDef *)desc->ref)->CCR & DMA_CCR_EN) != 0u;
#elif RASTER_DMA_CH_BASED
    return (((DMA_Channel_TypeDef *)desc->ref)->CCR & DMA_CCR_EN) != 0u;
#else
    return (((DMA_Stream_TypeDef *)desc->ref)->CR & DMA_SxCR_EN) != 0u;
#endif
}

static uint32_t rasterUsToNextDmaIrq(void)
{
    if (!rasterDmaActive || !rasterHw.txDesc) {
        return 1000u;
    }
    const uint32_t halfWords = (uint32_t)RASTER_BLOCK_LINES * rasterSlotsPerLine;
    uint32_t left = rasterDmaGetNdtr(rasterHw.txDesc);
    if (left == 0u || left == halfWords) {
        return 0u;
    }
    if (left > halfWords) {
        left -= halfWords;
    }
    // Exclude the current slot and allow for the shortest ARR period.
    const uint32_t ticks = rasterNomArr;
    return ((left - 1u) * ticks) / (rasterTimClkMhz ? rasterTimClkMhz : 1u);
}

static bool rasterGraphicsWindow(uint16_t needUs)
{
    if (rasterUsToNextDmaIrq() >= needUs) {
        return schedulerHasGyroBudget(needUs);
    }
    const uint32_t isrUs = MIN(MAX(rasterIsrUsMax, 34u), 42u);
    return schedulerHasGyroBudget((uint32_t)needUs + isrUs);
}

bool max7456RasterIsActive(void)
{
    return rasterDmaActive || rasterHoldOsd;
}

bool max7456RasterIsRunning(void)
{
    return phase == RASTER_RUNNING;
}

// ============================================================================
// Closed-Form 3-Color LUT & 65-Glyph Verifier (0xA0..0xE0)
// ============================================================================
static const uint8_t rasterSubW[8]  = { 1, 2, 4, 5, 7, 8, 10, 11 };
static const uint8_t rasterSubBW[6] = { 1, 2, 4, 5, 8, 10 };

static const uint16_t rasterLut3c[256] = {
    0x00A0u, 0x00A1u, 0x00A2u, 0x00A1u, 0x00A3u, 0x00A4u, 0x00A5u, 0x00A4u, 0x00A6u, 0x00A7u, 0x00A8u, 0x00A7u, 0x00A3u, 0x00A4u, 0x00A5u, 0x00A4u,
    0x00A9u, 0x00AAu, 0x00ABu, 0x00AAu, 0x00ACu, 0x00ADu, 0x00AEu, 0x00ADu, 0x00AFu, 0x00B0u, 0x00B1u, 0x00B0u, 0x00ACu, 0x00ADu, 0x00AEu, 0x00ADu,
    0x00B2u, 0x00B3u, 0x00B4u, 0x00B3u, 0x00B5u, 0x00B6u, 0x00B7u, 0x00B6u, 0x00B8u, 0x00B9u, 0x00BAu, 0x00B9u, 0x00B5u, 0x00B6u, 0x00B7u, 0x00B6u,
    0x00A9u, 0x00AAu, 0x00ABu, 0x00AAu, 0x00ACu, 0x00ADu, 0x00AEu, 0x00ADu, 0x00AFu, 0x00B0u, 0x00B1u, 0x00B0u, 0x00ACu, 0x00ADu, 0x00AEu, 0x00ADu,
    0x00BBu, 0x00BCu, 0x00BDu, 0x00BCu, 0x00BEu, 0x00BFu, 0x00C0u, 0x00BFu, 0x00C1u, 0x00C2u, 0x00C3u, 0x00C2u, 0x00BEu, 0x00BFu, 0x00C0u, 0x00BFu,
    0x00C4u, 0x00C5u, 0x00C6u, 0x00C5u, 0x00C7u, 0x0020u, 0x01C7u, 0x0020u, 0x01C6u, 0x01C5u, 0x01C4u, 0x01C5u, 0x00C7u, 0x0020u, 0x01C7u, 0x0020u,
    0x01C3u, 0x01C2u, 0x01C1u, 0x01C2u, 0x01C0u, 0x01BFu, 0x01BEu, 0x01BFu, 0x01BDu, 0x01BCu, 0x01BBu, 0x01BCu, 0x01C0u, 0x01BFu, 0x01BEu, 0x01BFu,
    0x00C4u, 0x00C5u, 0x00C6u, 0x00C5u, 0x00C7u, 0x0020u, 0x01C7u, 0x0020u, 0x01C6u, 0x01C5u, 0x01C4u, 0x01C5u, 0x00C7u, 0x0020u, 0x01C7u, 0x0020u,
    0x01BAu, 0x01B9u, 0x01B8u, 0x01B9u, 0x01B7u, 0x01B6u, 0x01B5u, 0x01B6u, 0x01B4u, 0x01B3u, 0x01B2u, 0x01B3u, 0x01B7u, 0x01B6u, 0x01B5u, 0x01B6u,
    0x01B1u, 0x01B0u, 0x01AFu, 0x01B0u, 0x01AEu, 0x01ADu, 0x01ACu, 0x01ADu, 0x01ABu, 0x01AAu, 0x01A9u, 0x01AAu, 0x01AEu, 0x01ADu, 0x01ACu, 0x01ADu,
    0x01A8u, 0x01A7u, 0x01A6u, 0x01A7u, 0x01A5u, 0x01A4u, 0x01A3u, 0x01A4u, 0x01A2u, 0x01A1u, 0x01A0u, 0x01A1u, 0x01A5u, 0x01A4u, 0x01A3u, 0x01A4u,
    0x01B1u, 0x01B0u, 0x01AFu, 0x01B0u, 0x01AEu, 0x01ADu, 0x01ACu, 0x01ADu, 0x01ABu, 0x01AAu, 0x01A9u, 0x01AAu, 0x01AEu, 0x01ADu, 0x01ACu, 0x01ADu,
    0x00C8u, 0x00C9u, 0x00CAu, 0x00CBu, 0x00CCu, 0x00CDu, 0x00CEu, 0x00CFu, 0x01C8u, 0x01C9u, 0x01CAu, 0x01CBu, 0x01CCu, 0x01CDu, 0x01CEu, 0x01CFu,
    0x00D0u, 0x00D1u, 0x00D2u, 0x00D3u, 0x00D4u, 0x00D5u, 0x00D6u, 0x00D7u, 0x01D0u, 0x01D1u, 0x01D2u, 0x01D3u, 0x01D4u, 0x01D5u, 0x01D6u, 0x01D7u,
    0x00D8u, 0x00D9u, 0x00DAu, 0x00DBu, 0x00DCu, 0x00DDu, 0x01D8u, 0x01D9u, 0x01DAu, 0x01DBu, 0x01DCu, 0x01DDu, 0x00DEu, 0x00DFu, 0x00E0u, 0x01DEu,
    0x00C4u, 0x00C5u, 0x00C6u, 0x00C5u, 0x00C7u, 0x0020u, 0x01C7u, 0x0020u, 0x01C6u, 0x01C5u, 0x01C4u, 0x01C5u, 0x00C7u, 0x0020u, 0x01C7u, 0x0020u,
};

static void rasterGenerateAlphaGlyph(uint8_t slot, uint8_t out[54])
{
    for (uint8_t r = 0; r < 18u; r++) {
        if (slot == 0xDEu) {
            out[r * 3u + 0u] = 0x11u;
            out[r * 3u + 1u] = 0x11u;
            out[r * 3u + 2u] = 0x11u;
        } else if (slot == 0xDFu) {
            const uint8_t v = (r & 1u) ? 0x44u : 0x11u;
            out[r * 3u + 0u] = v;
            out[r * 3u + 1u] = v;
            out[r * 3u + 2u] = v;
        } else {
            static const uint8_t pat[3][3] = {
                { 0x14u, 0x51u, 0x45u },
                { 0x45u, 0x14u, 0x51u },
                { 0x51u, 0x45u, 0x14u },
            };
            const uint8_t m = (uint8_t)(r % 3u);
            out[r * 3u + 0u] = pat[m][0];
            out[r * 3u + 1u] = pat[m][1];
            out[r * 3u + 2u] = pat[m][2];
        }
    }
}

static void rasterGenerateSubGlyph(uint8_t slot, uint8_t out[54])
{
    uint8_t leftPx = 1u, rightPx = 1u, splitK = 6u;
    if (slot >= 0xC8u && slot < 0xD0u) {
        leftPx = 2u; rightPx = 1u; splitK = rasterSubW[slot - 0xC8u];
    } else if (slot >= 0xD0u && slot < 0xD8u) {
        leftPx = 1u; rightPx = 2u; splitK = rasterSubW[slot - 0xD0u];
    } else if (slot >= 0xD8u && slot < 0xDEu) {
        leftPx = 0u; rightPx = 2u; splitK = rasterSubBW[slot - 0xD8u];
    }
    uint8_t rowBytes[3] = { 0, 0, 0 };
    for (uint8_t b = 0; b < 3u; b++) {
        uint8_t v = 0;
        for (uint8_t k = 0; k < 4u; k++) {
            const uint8_t px = (uint8_t)(b * 4u + k);
            v = (uint8_t)((v << 2) | ((px < splitK) ? leftPx : rightPx));
        }
        rowBytes[b] = v;
    }
    for (uint8_t r = 0; r < 18u; r++) {
        out[r * 3u + 0u] = rowBytes[0];
        out[r * 3u + 1u] = rowBytes[1];
        out[r * 3u + 2u] = rowBytes[2];
    }
}

static void rasterGenerate3cGlyph(uint8_t slot, uint8_t out[54])
{
    static const uint8_t pxMap[3] = { 0u, 1u, 2u };
    uint8_t rowBytes[3] = { 0x55u, 0x55u, 0x55u };
    if (slot >= RASTER_GLYPH_BASE && slot < RASTER_GLYPH_BASE + RASTER_GLYPH_COUNT) {
        const uint8_t pat = (uint8_t)(slot - RASTER_GLYPH_BASE);
        uint8_t colPx[4];
        colPx[0] = pxMap[(pat / 27u) % 3u];
        colPx[1] = pxMap[(pat / 9u) % 3u];
        colPx[2] = pxMap[(pat / 3u) % 3u];
        colPx[3] = pxMap[pat % 3u];
        for (uint8_t b = 0; b < 3u; b++) {
            uint8_t v = 0;
            for (uint8_t k = 0; k < 4u; k++) {
                const uint8_t px = (uint8_t)(b * 4u + k);
                v = (uint8_t)((v << 2) | colPx[px / 3u]);
            }
            rowBytes[b] = v;
        }
    }
    for (uint8_t r = 0; r < 18u; r++) {
        out[r * 3u + 0u] = rowBytes[0];
        out[r * 3u + 1u] = rowBytes[1];
        out[r * 3u + 2u] = rowBytes[2];
    }
}

// ============================================================================
// Low-Level SPI & Register Helpers
// ============================================================================
#if !RASTER_SPI_V3 && !defined(AT32F4) && !defined(SPI_CR1_BR_Pos)
#define SPI_CR1_BR_Pos 3u
#endif
#if (defined(STM32F4) || !defined(USE_HAL_DRIVER)) && !defined(AT32F4)
static bool rasterWait(const volatile uint16_t *reg, uint32_t bits, uint32_t expected)
#else
static bool rasterWait(const volatile uint32_t *reg, uint32_t bits, uint32_t expected)
#endif
{
    if (rasterIoFailed) {
        return false;
    }
    const uint32_t start = DWT->CYCCNT;
    const uint32_t limit = rasterCpuClkMhz * 10u;
    for (unsigned i = 0; i < 1024u; i++) {
        if ((*reg & bits) == expected) {
            return true;
        }
        if (DWT->CYCCNT - start > limit) {
            break;
        }
    }
    rasterIoFailed = true;
    return false;
}

static uint32_t rasterSpiBusClockHz(rasterSpi_t *spi)
{
#if defined(AT32F4)
    crm_clocks_freq_type clocks;
    crm_clocks_freq_get(&clocks);
    if (spi == SPI2 || spi == SPI3) {
        return clocks.apb1_freq;
    }
    if (spi == SPI1
#if defined(SPI4)
        || spi == SPI4
#endif
    ) {
        return clocks.apb2_freq;
    }
    return 0u;
#elif defined(STM32H5) || defined(STM32N6)
#if defined(SPI1)
    if (spi == SPI1) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI1);
    }
#endif
#if defined(SPI2)
    if (spi == SPI2) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI2);
    }
#endif
#if defined(SPI3)
    if (spi == SPI3) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI3);
    }
#endif
#if defined(SPI4)
    if (spi == SPI4) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI4);
    }
#endif
#if defined(SPI5)
    if (spi == SPI5) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI5);
    }
#endif
#if defined(SPI6)
    if (spi == SPI6) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI6);
    }
#endif
    return 0u;
#elif defined(STM32C5)
    if (spi == SPI2 || spi == SPI3) {
        return HAL_RCC_GetPCLK1Freq();
    }
    if (spi == SPI1) {
        return HAL_RCC_GetPCLK2Freq();
    }
    return 0u;
#elif defined(STM32H7)
    if (spi == SPI1 || spi == SPI2 || spi == SPI3) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI123);
    }
#if defined(SPI4)
    if (spi == SPI4) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI45);
    }
#endif
#if defined(SPI5)
    if (spi == SPI5) {
        return HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI45);
    }
#endif
    return 0u;
#elif defined(STM32F7) || defined(STM32G4)
    if (spi == SPI2 || spi == SPI3) {
        return HAL_RCC_GetPCLK1Freq();
    }
#if defined(SPI4)
    if (spi == SPI4) {
        return HAL_RCC_GetPCLK2Freq();
    }
#endif
    if (spi == SPI1) {
        return HAL_RCC_GetPCLK2Freq();
    }
    return 0u;
#else
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);
    if (spi == SPI2 || spi == SPI3) {
        return clocks.PCLK1_Frequency;
    }
    if (spi == SPI1) {
        return clocks.PCLK2_Frequency;
    }
    return 0u;
#endif
}

static bool rasterSelectSpiClock(rasterSpi_t *spi)
{
    const uint32_t busClk = rasterSpiBusClockHz(spi);
    if (busClk == 0u) {
        return false;
    }
    uint8_t brFast = 0xFFu;
    uint32_t fastHz = 0u;
    uint8_t brSlow = 7u;
    for (uint8_t i = 0; i < 8u; i++) {
        const uint32_t div = 2u << i;
        const uint32_t f = busClk / div;
        if (brFast == 0xFFu && f <= RASTER_SPI_FAST_MAX_HZ) {
            brFast = i;
            fastHz = f;
        }
        if (f <= RASTER_SPI_SLOW_MAX_HZ) {
            brSlow = i;
            break;
        }
    }
    if (brFast == 0xFFu || fastHz < RASTER_SPI_FAST_MIN_HZ) {
        return false;
    }
    const uint64_t slotNs = (16000000000ULL / (uint64_t)fastHz) + 160ULL;
    const uint32_t rawSlots = (uint32_t)(63555ULL / slotNs);
    const uint8_t slots = (uint8_t)constrain((int)rawSlots, 36, (int)RASTER_SLOTS_PER_LINE_MAX);
    const uint8_t radarEnd = (uint8_t)constrain((int)((slots * 12u + 34u) / 68u), 7, 12);
    rasterHw.brIdxFast = brFast;
    rasterHw.brIdxSlow = brSlow;
    rasterHw.spiClkFastHz = fastHz;
    rasterSlotsPerLine = slots;
    rasterRadarEnd = radarEnd;
    rasterTargetSlot = (uint8_t)(radarEnd / 3u);
    rasterQSlot = (uint8_t)(radarEnd + 8u);
    rasterCpuClkMhz = MAX(SystemCoreClock / 1000000u, 1u);
    return true;
}

static inline uint8_t rasterSpiXfer8(rasterSpi_t *spi, uint8_t b)
{
#if defined(AT32F4)
    if (!rasterWait(&spi->sts, SPI_I2S_TDBE_FLAG, SPI_I2S_TDBE_FLAG)) {
        return 0;
    }
    *((volatile uint8_t *)&spi->dt) = b;
    if (!rasterWait(&spi->sts, SPI_I2S_RDBF_FLAG, SPI_I2S_RDBF_FLAG)) {
        return 0;
    }
    return *((volatile uint8_t *)&spi->dt);
#elif RASTER_SPI_V3
    if (!rasterWait(&spi->SR, SPI_SR_TXP, SPI_SR_TXP)) {
        return 0;
    }
    *((volatile uint8_t *)&spi->TXDR) = b;
    if (!rasterWait(&spi->SR, SPI_SR_RXP, SPI_SR_RXP)) {
        return 0;
    }
    return *((volatile uint8_t *)&spi->RXDR);
#else
    if (!rasterWait(&spi->SR, SPI_SR_TXE, SPI_SR_TXE)) {
        return 0;
    }
    *((volatile uint8_t *)&spi->DR) = b;
    if (!rasterWait(&spi->SR, SPI_SR_RXNE, SPI_SR_RXNE)) {
        return 0;
    }
    return *((volatile uint8_t *)&spi->DR);
#endif
}

static inline void rasterSpiWaitDone(rasterSpi_t *spi)
{
#if defined(AT32F4)
    rasterWait(&spi->sts, SPI_I2S_BF_FLAG, 0);
#elif RASTER_SPI_V3
    if (spi->CR1 & SPI_CR1_SPE) {
        rasterWait(&spi->SR, SPI_SR_TXC, SPI_SR_TXC);
    }
#else
    rasterWait(&spi->SR, SPI_SR_BSY, 0);
#endif
}

static inline bool rasterSpiTxDone(rasterSpi_t *spi)
{
#if defined(AT32F4)
    return (spi->sts & SPI_I2S_BF_FLAG) == 0u;
#elif RASTER_SPI_V3
    return !(spi->CR1 & SPI_CR1_SPE) || ((spi->SR & SPI_SR_TXC) != 0u);
#else
    return (spi->SR & SPI_SR_BSY) == 0u;
#endif
}

static inline uint32_t rasterSpiTxAddr(rasterSpi_t *spi)
{
#if defined(AT32F4)
    return (uint32_t)&spi->dt;
#elif RASTER_SPI_V3
    return (uint32_t)&spi->TXDR;
#else
    return (uint32_t)&spi->DR;
#endif
}

static inline uint32_t rasterSpiRxAddr(rasterSpi_t *spi)
{
#if defined(AT32F4)
    return (uint32_t)&spi->dt;
#elif RASTER_SPI_V3
    return (uint32_t)&spi->RXDR;
#else
    return (uint32_t)&spi->DR;
#endif
}

static void rasterSpiSaveRegs(rasterSpi_t *spi)
{
#if defined(AT32F4)
    rasterSavedCr1 = spi->ctrl1;
    rasterSavedCr2 = spi->ctrl2;
#else
    rasterSavedCr1 = spi->CR1;
    rasterSavedCr2 = spi->CR2;
#if RASTER_SPI_V3
    rasterSavedCfg1 = spi->CFG1;
    rasterSavedCfg2 = spi->CFG2;
#endif
#endif
}

static void rasterSpiRestoreRegs(rasterSpi_t *spi)
{
#if defined(AT32F4)
    spi->ctrl1 = rasterSavedCr1 & ~(1u << 6);
    spi->ctrl2 = rasterSavedCr2;
    spi->ctrl1 = rasterSavedCr1;
#elif RASTER_SPI_V3
    if (spi->CR1 & SPI_CR1_CSTART) {
        spi->CR1 |= SPI_CR1_CSUSP;
        (void)rasterWait(&spi->SR, SPI_SR_SUSP, SPI_SR_SUSP);
    }
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->IFCR = 0xFFFFFFFFu;
    spi->CFG1 = rasterSavedCfg1;
    spi->CFG2 = rasterSavedCfg2;
    spi->CR2 = rasterSavedCr2;
    spi->CR1 = rasterSavedCr1;
#else
    spi->CR1 = rasterSavedCr1 & ~SPI_CR1_SPE;
    spi->CR2 = rasterSavedCr2;
    spi->CR1 = rasterSavedCr1;
#endif
}

static uint32_t rasterSpiBegin8(rasterSpi_t *spi)
{
    rasterSpiWaitDone(spi);
#if defined(AT32F4)
    const uint32_t oldCr1 = spi->ctrl1;
    if (rasterIoFailed) {
        return oldCr1;
    }
    spi->ctrl1 = oldCr1 & ~(1u << 6);
    spi->ctrl2 = 0u;
    const uint32_t newCr1 = (oldCr1 & ~((7u << 3) | (1u << 11) | 3u | (1u << 7)))
        | ((uint32_t)rasterHw.brIdxSlow << 3) | (1u << 2) | (1u << 9) | (1u << 8);
    spi->ctrl1 = newCr1;
    spi->ctrl1 = newCr1 | (1u << 6);
    while (spi->sts & SPI_I2S_RDBF_FLAG) {
        (void)*((volatile uint8_t *)&spi->dt);
    }
    return oldCr1;
#else
    const uint32_t oldCr1 = spi->CR1;
    if (rasterIoFailed) {
        return oldCr1;
    }
#if RASTER_SPI_V3
    if (spi->CR1 & SPI_CR1_CSTART) {
        spi->CR1 |= SPI_CR1_CSUSP;
        (void)rasterWait(&spi->SR, SPI_SR_SUSP, SPI_SR_SUSP);
    }
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->IFCR = 0xFFFFFFFFu;
    spi->CR2 = 0u;
    spi->CFG1 = (7u << SPI_CFG1_DSIZE_Pos) | ((uint32_t)rasterHw.brIdxSlow << SPI_CFG1_MBR_Pos);
    spi->CFG2 = RASTER_SPI_V3_CFG2;
    spi->CR1 = SPI_CR1_SSI;
    spi->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
    spi->CR1 |= SPI_CR1_CSTART;
    while (spi->SR & SPI_SR_RXP) {
        (void)*((volatile uint8_t *)&spi->RXDR);
    }
#elif defined(STM32F7) || defined(STM32G4)
    spi->CR1 = oldCr1 & ~SPI_CR1_SPE;
    spi->CR2 = (7u << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;
    const uint32_t newCr1 = (oldCr1 & ~(SPI_CR1_BR | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_LSBFIRST))
        | ((uint32_t)rasterHw.brIdxSlow << SPI_CR1_BR_Pos) | SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;
    spi->CR1 = newCr1;
    spi->CR1 = newCr1 | SPI_CR1_SPE;
    while (spi->SR & SPI_SR_FRLVL) {
        (void)*((volatile uint8_t *)&spi->DR);
    }
#else
    spi->CR1 = oldCr1 & ~SPI_CR1_SPE;
    const uint32_t newCr1 = (oldCr1 & ~(SPI_CR1_BR | SPI_CR1_DFF | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_LSBFIRST))
        | ((uint32_t)rasterHw.brIdxSlow << SPI_CR1_BR_Pos) | SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;
    spi->CR1 = newCr1;
    spi->CR1 = newCr1 | SPI_CR1_SPE;
    if (spi->SR & SPI_SR_RXNE) {
        (void)spi->DR;
    }
#endif
    return oldCr1;
#endif
}

static void rasterSpiStart16Dma(rasterSpi_t *spi)
{
#if defined(AT32F4)
    spi->ctrl1 = rasterSavedCr1 & ~(1u << 6);
    const uint32_t newCr1 = (rasterSavedCr1 & ~((7u << 3) | (1u << 11) | 3u | (1u << 7)))
        | ((uint32_t)rasterHw.brIdxFast << 3) | (1u << 11) | (1u << 2) | (1u << 9) | (1u << 8);
    spi->ctrl2 = 1u; // dmaren
    spi->ctrl1 = newCr1;
    spi->ctrl1 = newCr1 | (1u << 6);
    while (spi->sts & SPI_I2S_RDBF_FLAG) {
        (void)spi->dt;
    }
    (void)spi->sts;
#elif RASTER_SPI_V3
    if (spi->CR1 & SPI_CR1_CSTART) {
        spi->CR1 |= SPI_CR1_CSUSP;
        (void)rasterWait(&spi->SR, SPI_SR_SUSP, SPI_SR_SUSP);
    }
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->IFCR = 0xFFFFFFFFu;
    spi->CR2 = 0u;
    spi->CFG1 = (15u << SPI_CFG1_DSIZE_Pos) | ((uint32_t)rasterHw.brIdxFast << SPI_CFG1_MBR_Pos)
        | ((rasterHw.rxTimerCc == 0u) ? SPI_CFG1_RXDMAEN : 0u);
    spi->CFG2 = RASTER_SPI_V3_CFG2;
    spi->CR1 = SPI_CR1_SSI;
    spi->CR1 = SPI_CR1_SSI | SPI_CR1_SPE;
    spi->CR1 |= SPI_CR1_CSTART;
    while (spi->SR & SPI_SR_RXP) {
        (void)spi->RXDR;
    }
#elif defined(STM32F7) || defined(STM32G4)
    spi->CR1 = rasterSavedCr1 & ~SPI_CR1_SPE;
    spi->CR2 = (15u << SPI_CR2_DS_Pos) | ((rasterHw.rxTimerCc == 0u) ? SPI_CR2_RXDMAEN : 0u);
    const uint32_t newCr1 = (rasterSavedCr1 & ~(SPI_CR1_BR | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_LSBFIRST))
        | ((uint32_t)rasterHw.brIdxFast << SPI_CR1_BR_Pos) | SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;
    spi->CR1 = newCr1;
    spi->CR1 = newCr1 | SPI_CR1_SPE;
    while (spi->SR & SPI_SR_FRLVL) {
        (void)spi->DR;
    }
    (void)spi->SR;
#else
    spi->CR1 = rasterSavedCr1 & ~SPI_CR1_SPE;
    const uint32_t newCr1 = (rasterSavedCr1 & ~(SPI_CR1_BR | SPI_CR1_DFF | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_LSBFIRST))
        | ((uint32_t)rasterHw.brIdxFast << SPI_CR1_BR_Pos) | SPI_CR1_DFF | SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;
    spi->CR2 = (rasterHw.rxTimerCc == 0u) ? SPI_CR2_RXDMAEN : 0u;
    spi->CR1 = newCr1;
    spi->CR1 = newCr1 | SPI_CR1_SPE;
    if (spi->SR & SPI_SR_RXNE) {
        (void)spi->DR;
    }
    (void)spi->SR;
#endif
}

static void rasterSpiStop16Dma(rasterSpi_t *spi)
{
#if defined(AT32F4)
    spi->ctrl1 &= ~(1u << 6);
    spi->ctrl2 = 0u;
    (void)spi->dt;
    (void)spi->sts;
#elif RASTER_SPI_V3
    if (spi->CR1 & SPI_CR1_CSTART) {
        spi->CR1 |= SPI_CR1_CSUSP;
        (void)rasterWait(&spi->SR, SPI_SR_SUSP, SPI_SR_SUSP);
    }
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->CFG1 &= ~SPI_CFG1_RXDMAEN;
    spi->IFCR = 0xFFFFFFFFu;
    while (spi->SR & SPI_SR_RXP) {
        (void)spi->RXDR;
    }
#elif defined(STM32F7) || defined(STM32G4)
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->CR2 = (7u << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;
    while (spi->SR & SPI_SR_FRLVL) {
        (void)spi->DR;
    }
    (void)spi->SR;
#else
    spi->CR1 &= ~SPI_CR1_SPE;
    spi->CR2 = 0;
    (void)spi->DR;
    (void)spi->SR;
#endif
}

static void rasterSpiEnd8(rasterSpi_t *spi, IO_t csn)
{
    rasterSpiWaitDone(spi);
    IOHi(csn);
    rasterSpiRestoreRegs(spi);
}

static inline void rasterDelayNs(uint32_t ns)
{
    const uint32_t ticks = (ns * rasterCpuClkMhz) / 1000u + 1u;
    const uint32_t t0 = DWT->CYCCNT;
    for (unsigned i = 0; i < 256u; i++) {
        if (DWT->CYCCNT - t0 >= ticks) {
            return;
        }
    }
    rasterIoFailed = true;
}

static NOINLINE uint8_t rasterRegRead(rasterSpi_t *spi, IO_t csn, uint8_t reg);

static uint8_t rasterRegRead(rasterSpi_t *spi, IO_t csn, uint8_t reg)
{
    IOLo(csn);
    (void)rasterSpiXfer8(spi, reg);
    const uint8_t v = rasterSpiXfer8(spi, 0x00u);
    rasterSpiWaitDone(spi);
    IOHi(csn);
    rasterDelayNs(250);
    return v;
}

static NOINLINE void rasterRegWrite(rasterSpi_t *spi, IO_t csn, uint8_t reg, uint8_t val)
{
    IOLo(csn);
    (void)rasterSpiXfer8(spi, reg);
    (void)rasterSpiXfer8(spi, val);
    rasterSpiWaitDone(spi);
    IOHi(csn);
    rasterDelayNs(250);
}

// ============================================================================
// Hybrid Row-Diff Encoder & Raster PLL ISR
// ============================================================================
static RASTER_FAST_CODE RASTER_HOT_OPT inline uint16_t rasterHybridCell(const uint8_t *fbLine, const uint8_t *textRow,
                                              const uint16_t *lut, unsigned c, uint8_t *rawOut)
{
    const uint8_t ch = textRow[c];
    if (ch != 0u) {
        *rawOut = 0xFFu;
        return (uint16_t)ch;
    }
    const uint8_t raw = fbLine[c];
    *rawOut = raw;
    return lut[raw];
}

static RASTER_FAST_CODE RASTER_HOT_OPT bool rasterEmitRowDiffHybrid(uint16_t *dst, uint8_t *pIdx, uint8_t writeEnd,
    int targetRow, const uint8_t *fbLine, const uint8_t *textRow, int mandatoryY)
{
    uint8_t *sentRaw = rasterSentRaw[targetRow];
    uint16_t *sent = rasterSentRow[targetRow];
    unsigned c = 0;
    while (c + 4u <= RASTER_FB_COLS) {
        uint32_t t32;
        memcpy(&t32, textRow + c, 4u);
        if (t32 != 0u) {
            if (((textRow[c] && sent[c] == (uint16_t)textRow[c]) || (!textRow[c] && sentRaw[c] == fbLine[c]))
                && ((textRow[c + 1u] && sent[c + 1u] == (uint16_t)textRow[c + 1u]) || (!textRow[c + 1u] && sentRaw[c + 1u] == fbLine[c + 1u]))
                && ((textRow[c + 2u] && sent[c + 2u] == (uint16_t)textRow[c + 2u]) || (!textRow[c + 2u] && sentRaw[c + 2u] == fbLine[c + 2u]))
                && ((textRow[c + 3u] && sent[c + 3u] == (uint16_t)textRow[c + 3u]) || (!textRow[c + 3u] && sentRaw[c + 3u] == fbLine[c + 3u]))) {
                c += 4u;
                continue;
            }
            break;
        }
        uint32_t a, b;
        memcpy(&a, fbLine + c, 4u);
        memcpy(&b, sentRaw + c, 4u);
        if (a != b) {
            break;
        }
        c += 4u;
    }
    if (c == 28u) {
        const bool ok28 = textRow[28u] ? (sent[28u] == (uint16_t)textRow[28u]) : (sentRaw[28u] == fbLine[28u]);
        const bool ok29 = textRow[29u] ? (sent[29u] == (uint16_t)textRow[29u]) : (sentRaw[29u] == fbLine[29u]);
        if (ok28 && ok29) {
            return true;
        }
    }

    const uint16_t *lut = rasterLut3c;
    unsigned idx = *pIdx;

    while (c < RASTER_FB_COLS) {
        uint8_t raw;
        const uint16_t first = rasterHybridCell(fbLine, textRow, lut, c, &raw);
        if (sent[c] == first) {
            sentRaw[c] = raw;
            c++;
            continue;
        }
        if (idx + 6u > writeEnd) {
            break;
        }
        const unsigned pos = (unsigned)targetRow * RASTER_FB_COLS + c;
        unsigned inv = first >> 8;
        dst[idx++] = (uint16_t)(0x0401u | (inv << 3));
        dst[idx++] = (uint16_t)(0x0500u | (pos >> 8));
        dst[idx++] = (uint16_t)(0x0600u | (pos & 0xffu));
        while (c < RASTER_FB_COLS) {
            uint8_t cellRaw;
            const uint16_t want = rasterHybridCell(fbLine, textRow, lut, c, &cellRaw);
            if (want == sent[c]) {
                unsigned next = c + 1u;
                while (next < RASTER_FB_COLS && next <= c + 4u) {
                    uint8_t tmpRaw;
                    if (sent[next] != rasterHybridCell(fbLine, textRow, lut, next, &tmpRaw)) {
                        break;
                    }
                    next++;
                }
                if (next == RASTER_FB_COLS || next > c + 4u) {
                    break;
                }
            }
            const unsigned nextInv = want >> 8;
            if (idx + 3u + (inv != nextInv) > writeEnd) {
                break;
            }
            if (inv != nextInv) {
                inv = nextInv;
                dst[idx++] = (uint16_t)(0x0401u | (inv << 3));
            }
            dst[idx++] = (uint16_t)(0x0700u | (want & 0xffu));
            sent[c] = want;
            sentRaw[c++] = cellRaw;
        }
        dst[idx++] = 0x07ffu;
        dst[idx++] = 0x0400u;
    }
    const bool complete = c >= RASTER_FB_COLS;
    if (mandatoryY >= 0 && !complete) {
        rasterBudgetClips++;
        rasterLastUnsentY = (uint16_t)mandatoryY;
        for (; c < RASTER_FB_COLS; c++) {
            uint8_t tmpRaw;
            if (sent[c] != rasterHybridCell(fbLine, textRow, lut, c, &tmpRaw)) {
                rasterUnsentColumns |= 1u << c;
                rasterUnsent++;
            }
        }
    }
    *pIdx = (uint8_t)idx;
    return complete;
}

static RASTER_FAST_CODE RASTER_HOT_OPT inline void rasterFillNop32(uint16_t *dst, unsigned from, unsigned to)
{
    if (from < to && (from & 1u)) {
        dst[from++] = 0xA000u;
    }
    uint32_t *d32 = (uint32_t *)&dst[from];
    const unsigned pairs = (to - from) >> 1;
    for (unsigned i = 0; i < pairs; i++) {
        d32[i] = 0xA000A000u;
    }
    from += pairs << 1;
    if (from < to) {
        dst[from] = 0xA000u;
    }
}

static RASTER_FAST_CODE RASTER_HOT_OPT void rasterEncodeLine(uint16_t *dst, int lineNum)
{
    const uint8_t slots = rasterSlotsPerLine;
    const uint8_t bufSlot = (dst == rasterTxBuf) ? 0u
        : ((dst == &rasterTxBuf[slots]) ? 1u : ((dst == &rasterTxBuf[2u * slots]) ? 2u : 3u));
    const uint8_t writeStart = rasterRadarEnd;
    uint8_t prevEnd = rasterPrevEnd[bufSlot];
    const uint8_t (*front)[RASTER_FB_COLS] = rasterImages[rasterFront];

    if (!rasterPllLocked) {
        if (prevEnd > writeStart) {
            rasterFillNop32(dst, writeStart, prevEnd);
            rasterPrevEnd[bufSlot] = writeStart;
        }
        return;
    }

    const uint8_t writeEnd = (uint8_t)(slots - 2u);
    const int maxVy = rasterIsPal ? 288 : 234;
    const int vy = lineNum - (int)rasterLine0;

    if (vy == -4) {
        rasterPreloadedMask = 0;
    }

    // 4-line VBLANK lookahead preload for Row 0.
    if (vy >= -4 && vy < 0) {
        uint8_t idx = writeStart;
        if (!(rasterPreloadedMask & 1u)) {
            if (rasterEmitRowDiffHybrid(dst, &idx, writeEnd, 0, front[0], rasterTextLayers[rasterTextFront][0], -1)) {
                rasterPreloadedMask |= 1u;
            }
        }
        if (idx < prevEnd) {
            rasterFillNop32(dst, idx, prevEnd);
        }
        rasterPrevEnd[bufSlot] = idx;
        return;
    }
    if (vy < 0 || vy >= maxVy) {
        if (prevEnd > writeStart) {
            rasterFillNop32(dst, writeStart, prevEnd);
            rasterPrevEnd[bufSlot] = writeStart;
        }
        return;
    }

    const int charRow = (int)(((uint32_t)vy * 228u) >> 12); // exact vy / 18 for 0..359
    const int subLine = vy - charRow * 18;
    uint8_t idx = writeStart;

    bool complete = true;
    if (vy != rasterRepeatNextY || !(rasterRepeatMap[rasterFront][vy / 32] & (1u << (vy & 31)))) {
        complete = rasterEmitRowDiffHybrid(dst, &idx, writeEnd, charRow, front[vy], rasterTextLayers[rasterTextFront][charRow], vy);
    }
    rasterRepeatNextY = complete ? vy + 1 : -1;

    // 4-line lookahead row preload on subLine 14..17 for next row's subLine 0.
    if (subLine >= 14 && (charRow + 1) < (rasterIsPal ? 16 : 13) && (idx + 6u) < writeEnd) {
        const uint16_t nextBit = (uint16_t)(1u << (charRow + 1));
        if (!(rasterPreloadedMask & nextBit)) {
            if (rasterEmitRowDiffHybrid(dst, &idx, writeEnd, charRow + 1, front[(charRow + 1) * 18], rasterTextLayers[rasterTextFront][charRow + 1], -1)) {
                rasterPreloadedMask |= nextBit;
            }
        }
    }

    if (idx < prevEnd) {
        rasterFillNop32(dst, idx, prevEnd);
    }
    rasterPrevEnd[bufSlot] = idx;
}

static void rasterTrip(rasterFault_e fault)
{
    if (rasterHw.tim) {
#if defined(AT32F4)
        rasterHw.tim->iden = 0u;
        rasterHw.tim->ctrl1 &= ~1u;
#else
        rasterHw.tim->DIER = 0;
        rasterHw.tim->CR1 &= ~TIM_CR1_CEN;
#endif
    }
    rasterPllLocked = false;
    rasterFault = fault;
}

static RASTER_FAST_CODE RASTER_HOT_OPT void rasterLoseLock(void)
{
    rasterRepeatNextY = -1;
    if (rasterPllLocked) {
        memset(rasterSentRow, 0xff, sizeof(rasterSentRow));
        memset(rasterSentRaw, 0xff, sizeof(rasterSentRaw));
    }
    rasterPllLocked = false;
    rasterCurLine = -1;
    rasterHaveRise = false;
    rasterLastParity = 2;
    rasterPreloadedMask = 0;
}

static RASTER_FAST_CODE RASTER_HOT_OPT void rasterTrackLine(bool hs, bool aligned, bool vsLow, uint8_t parity, uint8_t status)
{
    const unsigned period = rasterIsPal ? 312u : 262u;
    if (((status ^ rasterStartStat) & 4u)
        || (!(status & 4u) && (status & 3u) != (rasterIsPal ? 1u : 2u))) {
        rasterTrip(RASTER_SOURCE);
        return;
    }

    rasterMissStreak = hs ? 0 : rasterMissStreak + 1;
    if (!aligned) {
        rasterLockStreak = 0;
    } else if (rasterLockStreak < 12u) {
        rasterLockStreak++;
    }
    if (rasterMissStreak >= 32u) {
        rasterTrip(RASTER_HSYNC);
        return;
    }
    if (rasterMissStreak >= 4u) {
        rasterLoseLock();
    }
    if (!rasterPllLocked && ++rasterUnlockedLines > 3u * period) {
        rasterTrip(RASTER_VSYNC);
        return;
    }
    rasterLinesSinceVsRise++;
    if (rasterCurLine >= 0) {
        rasterCurLine++;
    }
    if (vsLow) {
        if (!rasterPrevVsActive) {
            if (rasterLastParity <= 1u) {
                if (parity == rasterLastParity) {
                    rasterParityAltErr++;
                } else {
                    rasterParityAltOk++;
                }
            }
            rasterLastParity = parity;
        }
        rasterVsWidth++;
    } else if (rasterPrevVsActive) {
        const bool validPulse = rasterVsWidth >= 2u && rasterVsWidth <= 4u && rasterLockStreak >= 12u;
        const bool validInterval = rasterLinesSinceVsRise >= period && rasterLinesSinceVsRise <= period + 1u;
        if (validPulse && rasterHaveRise && validInterval) {
            rasterPllLocked = true;
            rasterUnlockedLines = 0;
            rasterCurLine = 0;
            rasterPreloadedMask = 0;
            rasterFields++;
            rasterRepeatNextY = -1;
            if (rasterLinesSinceVsRise < rasterFieldLenMin) {
                rasterFieldLenMin = rasterLinesSinceVsRise;
            }
            if (rasterLinesSinceVsRise > rasterFieldLenMax) {
                rasterFieldLenMax = rasterLinesSinceVsRise;
            }
            if (rasterReady) {
                __DMB();
                rasterFront ^= 1u;
                rasterAnimFrames++;
                rasterLastAnimField = rasterFields - 1u;
                __DMB();
                rasterReady = false;
            } else if ((rasterFields - rasterLastAnimField) > RASTER_ANIM_DIV) {
                rasterRepeats++;
            }
            if (rasterTextPending) {
                __DMB();
                rasterTextFront ^= 1u;
                __DMB();
                rasterTextPending = false;
            }
        } else {
            rasterLoseLock();
        }
        rasterHaveRise = validPulse;
        rasterVsWidth = 0;
        rasterLinesSinceVsRise = 0;
    }
    rasterPrevVsActive = vsLow;
    if (rasterHaveRise && rasterLinesSinceVsRise > period + 1u) {
        rasterLoseLock();
    }
    if (rasterPllLocked) {
        rasterLockedLines++;
    }
}

#if RASTER_USE_DCACHE
static inline void rasterCacheCleanBuf(void *addr, uint32_t bytes)
{
#if defined(STM32H7)
    if (!isDmaramUncached(addr, bytes))
#endif
    {
        const uintptr_t base = (uintptr_t)addr & ~(uintptr_t)31u;
        const uint32_t len = (uint32_t)((((uintptr_t)addr + bytes + 31u) & ~(uintptr_t)31u) - base);
        SCB_CleanDCache_by_Addr((uint32_t *)base, (int32_t)len);
    }
}

static inline void rasterCacheInvBuf(void *addr, uint32_t bytes)
{
#if defined(STM32H7)
    if (!isDmaramUncached(addr, bytes))
#endif
    {
        const uintptr_t base = (uintptr_t)addr & ~(uintptr_t)31u;
        const uint32_t len = (uint32_t)((((uintptr_t)addr + bytes + 31u) & ~(uintptr_t)31u) - base);
        SCB_InvalidateDCache_by_Addr((uint32_t *)base, (int32_t)len);
    }
}
#endif

static inline uint32_t rasterDmaFlagBit(const dmaChannelDescriptor_t *desc, uint32_t flag)
{
#if RASTER_DMA_XPDMA
    UNUSED(desc);
    return flag;
#elif RASTER_DMA_CH_BASED
    return flag << desc->flagsShift;
#else
    return flag << ((desc->flagsShift > 31) ? (desc->flagsShift - 32) : desc->flagsShift);
#endif
}

static RASTER_FAST_CODE RASTER_HOT_OPT void rasterDmaTxIrq(dmaChannelDescriptor_t *descriptor)
{
    UNUSED(descriptor);
    const uint32_t t0 = DWT->CYCCNT;
    dmaChannelDescriptor_t *const txDesc = rasterHw.txDesc;
    dmaChannelDescriptor_t *const rxDesc = rasterHw.rxDesc;
    rasterSpi_t *const spi = rasterHw.spi;
    const uint32_t flags = DMA_GET_FLAG_STATUS(txDesc, RASTER_DMA_ALL_MASK);
    const uint8_t half = rasterExpectedHalf;
    const uint32_t expectedFlag = half ? DMA_IT_TCIF : DMA_IT_HTIF;
    const uint32_t expected = rasterDmaFlagBit(txDesc, expectedFlag);
    if (flags != expected) {
        rasterTrip(RASTER_DMA);
        DMA_CLEAR_FLAG(txDesc, RASTER_DMA_ALL_MASK);
        DMA_CLEAR_FLAG(rxDesc, RASTER_DMA_ALL_MASK);
        return;
    }
    DMA_CLEAR_FLAG(txDesc, expectedFlag);
    rasterExpectedHalf ^= 1u;
    rasterLastIrqUs = microsISR();
    rasterIsrCount++;
#if defined(AT32F4)
    if (spi->sts & (SPI_I2S_ROERR_FLAG | SPI_MMERR_FLAG)) {
#else
    if (spi->SR & (SPI_SR_OVR | SPI_SR_MODF)) {
#endif
        rasterSpiOvr++;
        rasterTrip(RASTER_DMA);
        return;
    }

    const uint8_t slots = rasterSlotsPerLine;
    const uint16_t halfWords = (uint16_t)(RASTER_BLOCK_LINES * slots);
    uint32_t rxLeft = rasterDmaGetNdtr(rxDesc);
    uint32_t txLeft = rasterDmaGetNdtr(txDesc);
    for (unsigned retry = 0; retry < 3u; retry++) {
        const uint32_t rxCheck = rasterDmaGetNdtr(rxDesc);
        if (rxCheck == rxLeft) {
            break;
        }
        rxLeft = rxCheck;
        txLeft = rasterDmaGetNdtr(txDesc);
    }
    int32_t lag = (int32_t)rxLeft - (int32_t)txLeft;
    if (lag < 0) {
        lag += 2 * halfWords;
    }
    if (lag > 3 || !rasterDmaIsEnabled(rxDesc) || !rasterDmaIsEnabled(txDesc)) {
        rasterTrip(RASTER_DMA);
        return;
    }
    uint16_t *rxHalf = &rasterRxBuf[half ? halfWords : 0];
    uint16_t *txHalf = &rasterTxBuf[half ? halfWords : 0];
#if RASTER_USE_DCACHE
    rasterCacheInvBuf(rxHalf, (uint32_t)halfWords * sizeof(uint16_t));
#endif

    int32_t errSum = 0;
    int32_t errN = 0;
    const uint8_t scanLim = rasterPllLocked ? rasterRadarEnd : (uint8_t)(slots - 2u);

    for (uint8_t bl = 0; bl < RASTER_BLOCK_LINES; bl++) {
        rasterLinesTotal++;
        const uint16_t *rxLine = &rxHalf[bl * slots];
        const bool skipFirstRx = (rasterHw.rxTimerCc != 0u) && (rasterIsrCount == 1u) && (bl == 0u);
        int hsSlot = -1;
        bool vsLow = false;
        int vsSlot = -1;
        const uint16_t *txLine = &txHalf[bl * slots];
        if (rasterPllLocked) {
            for (uint8_t s = 0; s < scanLim; s++) {
                if (!(rxLine[s] & 0x08u)) {
                    hsSlot = s;
                    break;
                }
            }
        } else {
            for (uint8_t s = skipFirstRx ? 1u : 0u; s < scanLim; s++) {
                if (txLine[s] == 0xA000u && !(rxLine[s] & 0x08u)) {
                    hsSlot = s;
                    break;
                }
            }
        }
        bool aligned = false;
        const uint8_t qSlot = rasterQSlot;
        const uint8_t qTxSlot = (uint8_t)(qSlot - ((rasterHw.rxTimerCc != 0u) ? 1u : 0u));
        const int activeEnd = (int)rasterLine0 + (rasterIsPal ? 288 : 234);
        const bool inVblank = (!rasterPllLocked) || (rasterCurLine < 0) || (rasterCurLine >= activeEnd);
        if (inVblank && qSlot < slots && txLine[qTxSlot] == 0xA000u) {
            vsLow = ((rxLine[qSlot] & 0x10u) == 0u);
            if (vsLow) {
                vsSlot = ((rxLine[0] & 0x10u) == 0u) ? (int)(slots / 2) : 0;
            }
        }

        if (hsSlot >= 0) {
            rasterHsHits++;
            int32_t err = hsSlot - (int32_t)rasterTargetSlot;
            const int32_t halfSlots = (int32_t)(slots >> 1);
            if (err > halfSlots) {
                err -= (int32_t)slots;
            } else if (err < -halfSlots) {
                err += (int32_t)slots;
            }
            aligned = err >= -4 && err <= 4;
            errSum += err;
            errN++;
            if (rasterPllLocked) {
                if (hsSlot < rasterSlotMin) {
                    rasterSlotMin = hsSlot;
                }
                if (hsSlot > rasterSlotMax) {
                    rasterSlotMax = hsSlot;
                }
            }
        } else {
            rasterHsMiss++;
        }

        const uint8_t status = (uint8_t)(skipFirstRx ? rxLine[1] : rxLine[0]);
        rasterTrackLine(hsSlot >= 0, aligned, vsLow, vsSlot > 0, status);
        if (rasterFault) {
            return;
        }
    }

    if (errN > 0) {
        const int32_t avgErr = (errSum >= 0) ? ((errSum + errN / 2) / errN) : ((errSum - errN / 2) / errN);
        int32_t deltaArr = 0;
        if (avgErr > 0) {
            deltaArr = 1;
        } else if (avgErr < 0) {
            deltaArr = -1;
        }
#if defined(AT32F4)
        rasterHw.tim->pr = (uint32_t)((int32_t)rasterNomArr + deltaArr);
    } else {
        rasterHw.tim->pr = rasterNomArr;
    }
#else
        rasterHw.tim->ARR = (uint32_t)((int32_t)rasterNomArr + deltaArr);
    } else {
        rasterHw.tim->ARR = rasterNomArr;
    }
#endif

    const int32_t baseLine = (rasterCurLine >= 0) ? (rasterCurLine + 1 + (int32_t)RASTER_BLOCK_LINES) : -100;
    for (uint8_t bl = 0; bl < RASTER_BLOCK_LINES; bl++) {
        rasterEncodeLine(&txHalf[bl * slots], baseLine + (int32_t)bl);
    }
#if RASTER_USE_DCACHE
    rasterCacheCleanBuf(txHalf, (uint32_t)halfWords * sizeof(uint16_t));
#endif

    __DMB();
    if (DMA_GET_FLAG_STATUS(txDesc, RASTER_DMA_ALL_MASK)) {
        rasterTrip(RASTER_DMA);
    }
    const uint32_t dt = DWT->CYCCNT - t0;
    rasterIsrCyclesSum += dt;
    const uint32_t dtUs = dt / (rasterCpuClkMhz ? rasterCpuClkMhz : 1u);
    if (dtUs > rasterIsrUsMax) {
        rasterIsrUsMax = dtUs;
    }
}

// ============================================================================
// Resource Reservation & Lifecycle
// ============================================================================
#if RASTER_DMA_XPDMA
static bool rasterXpDmaStopChannel(DMA_Channel_TypeDef *ch)
{
    ch->CLLR = 0u;
    if (!(ch->CCR & DMA_CCR_EN)) {
        ch->CCR = DMA_CCR_RESET;
        ch->CFCR = RASTER_DMA_ALL_MASK | DMA_CSR_SUSPF;
        return true;
    }
    ch->CCR |= DMA_CCR_SUSP;
    if (ch->CSR & (DMA_CSR_SUSPF | DMA_CSR_IDLEF)) {
        ch->CCR = DMA_CCR_RESET;
        ch->CFCR = RASTER_DMA_ALL_MASK | DMA_CSR_SUSPF;
        return true;
    }
    return false;
}
#endif

static rasterStream_t rasterSaveStream(const dmaChannelDescriptor_t *desc)
{
#if defined(AT32F4)
    const DMA_Channel_TypeDef *ch = (const DMA_Channel_TypeDef *)desc->ref;
    return (rasterStream_t){ ch->ctrl, ch->dtcnt, ch->paddr, ch->maddr };
#elif RASTER_DMA_XPDMA
    const DMA_Channel_TypeDef *ch = (const DMA_Channel_TypeDef *)desc->ref;
    return (rasterStream_t){ ch->CCR, ch->CTR1, ch->CTR2, ch->CBR1, ch->CSAR, ch->CDAR, ch->CLBAR, ch->CLLR };
#elif RASTER_DMA_CH_BASED
    const DMA_Channel_TypeDef *ch = (const DMA_Channel_TypeDef *)desc->ref;
    return (rasterStream_t){ ch->CCR, ch->CNDTR, ch->CPAR, ch->CMAR };
#else
    const DMA_Stream_TypeDef *stream = (const DMA_Stream_TypeDef *)desc->ref;
    return (rasterStream_t){ stream->CR, stream->NDTR, stream->PAR, stream->M0AR, stream->M1AR, stream->FCR };
#endif
}

static void rasterRestoreStream(const dmaChannelDescriptor_t *desc, const rasterStream_t *config)
{
#if defined(AT32F4)
    DMA_Channel_TypeDef *ch = (DMA_Channel_TypeDef *)desc->ref;
    ch->dtcnt = config->cndtr;
    ch->paddr = config->cpar;
    ch->maddr = config->cmar;
    ch->ctrl = config->ccr;
#elif RASTER_DMA_XPDMA
    DMA_Channel_TypeDef *ch = (DMA_Channel_TypeDef *)desc->ref;
    ch->CCR = DMA_CCR_RESET;
    ch->CFCR = RASTER_DMA_ALL_MASK | DMA_CSR_SUSPF;
    ch->CLBAR = config->clbar;
    ch->CTR1 = config->ctr1;
    ch->CTR2 = config->ctr2;
    ch->CBR1 = config->cbr1;
    ch->CSAR = config->csar;
    ch->CDAR = config->cdar;
    ch->CLLR = config->cllr;
    ch->CCR = config->ccr;
#elif RASTER_DMA_CH_BASED
    DMA_Channel_TypeDef *ch = (DMA_Channel_TypeDef *)desc->ref;
    ch->CNDTR = config->cndtr;
    ch->CPAR = config->cpar;
    ch->CMAR = config->cmar;
    ch->CCR = config->ccr;
#else
    DMA_Stream_TypeDef *stream = (DMA_Stream_TypeDef *)desc->ref;
    stream->NDTR = config->ndtr;
    stream->PAR = config->par;
    stream->M0AR = config->m0ar;
    stream->M1AR = config->m1ar;
    stream->FCR = config->fcr;
    stream->CR = config->cr;
#endif
}

#if RASTER_USE_DMAMUX && !defined(AT32F4)
static inline DMAMUX_Channel_TypeDef *rasterDmamuxCh(dmaIdentifier_e id)
{
    const uintptr_t stride = (uintptr_t)DMAMUX1_Channel1 - (uintptr_t)DMAMUX1_Channel0;
    return (DMAMUX_Channel_TypeDef *)((uintptr_t)DMAMUX1_Channel0 + (uintptr_t)DMA_IDENTIFIER_TO_INDEX(id) * stride);
}
#endif

static rccPeriphTag_t rasterFindTimerRcc(const TIM_TypeDef *tim)
{
    for (unsigned i = 0; i < HARDWARE_TIMER_DEFINITION_COUNT; i++) {
        if ((const TIM_TypeDef *)timerDefinitions[i].TIMx == tim) {
            return timerDefinitions[i].rcc;
        }
    }
    return 0;
}

static bool rasterTimerIdle(const TIM_TypeDef *tim, int8_t timNum)
{
#if defined(AT32F4)
    if (tim->ctrl1 || tim->iden || tim->ists) {
        return false;
    }
    if (timNum == 6 || timNum == 7) {
        return true;
    }
    return !(tim->cctrl || tim->stctrl);
#else
    if (tim->CR1 || tim->DIER || tim->SR) {
        return false;
    }
#if defined(TIM6)
    if (timNum == 6) {
        return true;
    }
#endif
#if defined(TIM7)
    if (timNum == 7) {
        return true;
    }
#endif
    UNUSED(timNum);
    return !(tim->CCER || tim->SMCR);
#endif
}

static bool rasterTryClaimRxDma(dmaIdentifier_e id, spiDevice_e spiDev, bool *allocated)
{
    const resourceOwner_t *owner = dmaGetOwner(id);
    dmaChannelDescriptor_t *desc = dmaGetDescriptorByIdentifier(id);
    if (!desc) {
        return false;
    }
    bool owned = dmaAllocate(id, OWNER_OSD, 1);
    if (!owned) {
        if (!(owner->owner == OWNER_SPI_SDI && owner->index == SPI_DEV_TO_CFG(spiDev)
            && max7456Device.bus->dmaRx == desc)) {
            return false;
        }
    }
    *allocated = owned;
    return true;
}

#if !RASTER_FLEX_DMA
static bool rasterTryClaimTxDma(dmaIdentifier_e id, spiDevice_e spiDev, bool *allocated)
{
    const resourceOwner_t *owner = dmaGetOwner(id);
    dmaChannelDescriptor_t *desc = dmaGetDescriptorByIdentifier(id);
    if (!desc) {
        return false;
    }
    bool owned = dmaAllocate(id, OWNER_OSD, 1);
    if (!owned) {
        if (!(owner->owner == OWNER_SPI_SDO && owner->index == SPI_DEV_TO_CFG(spiDev)
            && max7456Device.bus->dmaTx == desc)) {
            return false;
        }
    }
    *allocated = owned;
    return true;
}
#endif

#if RASTER_FLEX_DMA
typedef struct {
    int8_t timNum;
    TIM_TypeDef *tim;
    uint32_t dmaReq;
} rasterMuxTimerCand_t;

static bool rasterSpiRxDmaReq(const rasterSpi_t *spi, uint32_t *reqOut)
{
#if defined(AT32F4)
    if (spi == SPI1) { *reqOut = DMAMUX_DMAREQ_ID_SPI1_RX; return true; }
    if (spi == SPI2) { *reqOut = DMAMUX_DMAREQ_ID_SPI2_RX; return true; }
    if (spi == SPI3) { *reqOut = DMAMUX_DMAREQ_ID_SPI3_RX; return true; }
#if defined(SPI4)
    if (spi == SPI4) { *reqOut = DMAMUX_DMAREQ_ID_SPI4_RX; return true; }
#endif
    return false;
#elif defined(STM32H5)
#if defined(SPI1) && defined(LL_GPDMA1_REQUEST_SPI1_RX)
    if (spi == SPI1) { *reqOut = LL_GPDMA1_REQUEST_SPI1_RX; return true; }
#endif
#if defined(SPI2) && defined(LL_GPDMA1_REQUEST_SPI2_RX)
    if (spi == SPI2) { *reqOut = LL_GPDMA1_REQUEST_SPI2_RX; return true; }
#endif
#if defined(SPI3) && defined(LL_GPDMA1_REQUEST_SPI3_RX)
    if (spi == SPI3) { *reqOut = LL_GPDMA1_REQUEST_SPI3_RX; return true; }
#endif
#if defined(SPI4) && defined(LL_GPDMA1_REQUEST_SPI4_RX)
    if (spi == SPI4) { *reqOut = LL_GPDMA1_REQUEST_SPI4_RX; return true; }
#endif
#if defined(SPI5) && defined(LL_GPDMA1_REQUEST_SPI5_RX)
    if (spi == SPI5) { *reqOut = LL_GPDMA1_REQUEST_SPI5_RX; return true; }
#endif
#if defined(SPI6) && defined(LL_GPDMA1_REQUEST_SPI6_RX)
    if (spi == SPI6) { *reqOut = LL_GPDMA1_REQUEST_SPI6_RX; return true; }
#endif
    return false;
#elif defined(STM32C5)
#if defined(SPI1) && defined(LL_LPDMA1_REQUEST_SPI1_RX)
    if (spi == SPI1) { *reqOut = LL_LPDMA1_REQUEST_SPI1_RX; return true; }
#endif
#if defined(SPI2) && defined(LL_LPDMA1_REQUEST_SPI2_RX)
    if (spi == SPI2) { *reqOut = LL_LPDMA1_REQUEST_SPI2_RX; return true; }
#endif
#if defined(SPI3) && defined(LL_LPDMA1_REQUEST_SPI3_RX)
    if (spi == SPI3) { *reqOut = LL_LPDMA1_REQUEST_SPI3_RX; return true; }
#endif
    return false;
#elif defined(STM32N6)
#if defined(SPI1) && defined(GPDMA1_REQUEST_SPI1_RX)
    if (spi == SPI1) { *reqOut = GPDMA1_REQUEST_SPI1_RX; return true; }
#endif
#if defined(SPI2) && defined(GPDMA1_REQUEST_SPI2_RX)
    if (spi == SPI2) { *reqOut = GPDMA1_REQUEST_SPI2_RX; return true; }
#endif
#if defined(SPI3) && defined(GPDMA1_REQUEST_SPI3_RX)
    if (spi == SPI3) { *reqOut = GPDMA1_REQUEST_SPI3_RX; return true; }
#endif
#if defined(SPI4) && defined(GPDMA1_REQUEST_SPI4_RX)
    if (spi == SPI4) { *reqOut = GPDMA1_REQUEST_SPI4_RX; return true; }
#endif
#if defined(SPI5) && defined(GPDMA1_REQUEST_SPI5_RX)
    if (spi == SPI5) { *reqOut = GPDMA1_REQUEST_SPI5_RX; return true; }
#endif
#if defined(SPI6) && defined(GPDMA1_REQUEST_SPI6_RX)
    if (spi == SPI6) { *reqOut = GPDMA1_REQUEST_SPI6_RX; return true; }
#endif
    return false;
#else
#if defined(SPI1)
    if (spi == SPI1) { *reqOut = DMA_REQUEST_SPI1_RX; return true; }
#endif
#if defined(SPI2)
    if (spi == SPI2) { *reqOut = DMA_REQUEST_SPI2_RX; return true; }
#endif
#if defined(SPI3)
    if (spi == SPI3) { *reqOut = DMA_REQUEST_SPI3_RX; return true; }
#endif
#if defined(SPI4) && defined(DMA_REQUEST_SPI4_RX)
    if (spi == SPI4) { *reqOut = DMA_REQUEST_SPI4_RX; return true; }
#endif
#if defined(SPI5) && defined(DMA_REQUEST_SPI5_RX)
    if (spi == SPI5) { *reqOut = DMA_REQUEST_SPI5_RX; return true; }
#endif
    return false;
#endif
}
#else
typedef struct {
    dmaIdentifier_e dmaId;
    uint8_t dmaCh;
} rasterRxCand_t;

typedef struct {
    int8_t timNum;
    TIM_TypeDef *tim;
    dmaIdentifier_e dmaId;
    uint8_t dmaCh;
} rasterTxCand_t;

typedef struct {
    int8_t timNum;
    TIM_TypeDef *tim;
    dmaIdentifier_e txDmaId;
    uint8_t txCh;
    uint8_t rxCc;
    dmaIdentifier_e rxDmaId;
    uint8_t rxCh;
} rasterTimerRxPair_t;
#endif

static bool rasterAvailable(void)
{
    taskInfo_t task;
    osdDisplayPortDevice_e display;
    getTaskInfo(TASK_OSD, &task);
    if (!task.isEnabled || !osdGetDisplayPort(&display) || display != OSD_DISPLAYPORT_DEVICE_MAX7456
        || !max7456ReadyForRaster() || !max7456Device.bus) {
        return false;
    }
    rasterSpi_t *spi = (rasterSpi_t *)max7456Device.bus->busType_u.spi.instance;
    if (!spi || spiGetExtDeviceCount(&max7456Device) != 1 || spiIsBusy(&max7456Device)) {
        return false;
    }
#if RASTER_FLEX_DMA
    uint32_t rxReqTmp;
    if (!rasterSpiRxDmaReq(spi, &rxReqTmp)) {
        return false;
    }
#endif
    if (!rasterSelectSpiClock(spi)) {
        return false;
    }
#if defined(AT32F4)
    if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) || (spi->sts & (SPI_I2S_ROERR_FLAG | SPI_MMERR_FLAG | SPI_I2S_BF_FLAG))) {
        return false;
    }
#else
    if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) || (spi->SR & (SPI_SR_OVR | SPI_SR_MODF))) {
        return false;
    }
#if !RASTER_SPI_V3
    if (spi->SR & SPI_SR_BSY) {
        return false;
    }
#endif
#endif
    rasterHw.spi = spi;
    rasterHw.spiDev = spiDeviceByInstance((const spiResource_t *)spi);
    return true;
}

static void rasterRelease(void)
{
    if (saved.rxAllocated && rasterHw.rxDmaId) {
        dmaRelease(rasterHw.rxDmaId, OWNER_OSD, 1);
    }
    if (saved.txAllocated && rasterHw.txDmaId) {
        dmaRelease(rasterHw.txDmaId, OWNER_OSD, 1);
    }
    if (rasterHw.timNum > 0) {
        timerReleaseTimebase(rasterHw.timNum, OWNER_OSD);
    }
    saved.txAllocated = false;
    saved.rxAllocated = false;
    saved.hasRoute = false;
    rasterHw.timNum = 0;
    rasterHw.tim = NULL;
    rasterHw.txDmaId = 0;
    rasterHw.rxDmaId = 0;
    rasterHw.txDesc = NULL;
    rasterHw.rxDesc = NULL;
    rasterHw.rxTimerCc = 0u;
}

static NOINLINE bool rasterFindAndClaimRoute(rasterSpi_t *spi, spiDevice_e spiDev)
{
#if RASTER_FLEX_DMA
    static const rasterMuxTimerCand_t timCands[] = {
#if defined(AT32F4)
        { 6, TMR6, DMAMUX_DMAREQ_ID_TMR6_OVERFLOW },
        { 7, TMR7, DMAMUX_DMAREQ_ID_TMR7_OVERFLOW },
        { 2, TMR2, DMAMUX_DMAREQ_ID_TMR2_OVERFLOW },
        { 3, TMR3, DMAMUX_DMAREQ_ID_TMR3_OVERFLOW },
        { 4, TMR4, DMAMUX_DMAREQ_ID_TMR4_OVERFLOW },
        { 5, TMR5, DMAMUX_DMAREQ_ID_TMR5_OVERFLOW },
        { 1, TMR1, DMAMUX_DMAREQ_ID_TMR1_OVERFLOW },
        { 8, TMR8, DMAMUX_DMAREQ_ID_TMR8_OVERFLOW },
        { 20, TMR20, DMAMUX_DMAREQ_ID_TMR20_OVERFLOW },
#elif defined(STM32H5)
#if defined(TIM6) && defined(LL_GPDMA1_REQUEST_TIM6_UP)
        { 6, TIM6, LL_GPDMA1_REQUEST_TIM6_UP },
#endif
#if defined(TIM7) && defined(LL_GPDMA1_REQUEST_TIM7_UP)
        { 7, TIM7, LL_GPDMA1_REQUEST_TIM7_UP },
#endif
#if defined(TIM2) && defined(LL_GPDMA1_REQUEST_TIM2_UP)
        { 2, TIM2, LL_GPDMA1_REQUEST_TIM2_UP },
#endif
#if defined(TIM3) && defined(LL_GPDMA1_REQUEST_TIM3_UP)
        { 3, TIM3, LL_GPDMA1_REQUEST_TIM3_UP },
#endif
#if defined(TIM4) && defined(LL_GPDMA1_REQUEST_TIM4_UP)
        { 4, TIM4, LL_GPDMA1_REQUEST_TIM4_UP },
#endif
#if defined(TIM5) && defined(LL_GPDMA1_REQUEST_TIM5_UP)
        { 5, TIM5, LL_GPDMA1_REQUEST_TIM5_UP },
#endif
#if defined(TIM1) && defined(LL_GPDMA1_REQUEST_TIM1_UP)
        { 1, TIM1, LL_GPDMA1_REQUEST_TIM1_UP },
#endif
#if defined(TIM8) && defined(LL_GPDMA1_REQUEST_TIM8_UP)
        { 8, TIM8, LL_GPDMA1_REQUEST_TIM8_UP },
#endif
#if defined(TIM15) && defined(LL_GPDMA1_REQUEST_TIM15_UP)
        { 15, TIM15, LL_GPDMA1_REQUEST_TIM15_UP },
#endif
#if defined(TIM16) && defined(LL_GPDMA1_REQUEST_TIM16_UP)
        { 16, TIM16, LL_GPDMA1_REQUEST_TIM16_UP },
#endif
#if defined(TIM17) && defined(LL_GPDMA1_REQUEST_TIM17_UP)
        { 17, TIM17, LL_GPDMA1_REQUEST_TIM17_UP },
#endif
#elif defined(STM32C5)
#if defined(TIM6) && defined(LL_LPDMA1_REQUEST_TIM6_UPD)
        { 6, TIM6, LL_LPDMA1_REQUEST_TIM6_UPD },
#endif
#if defined(TIM7) && defined(LL_LPDMA1_REQUEST_TIM7_UPD)
        { 7, TIM7, LL_LPDMA1_REQUEST_TIM7_UPD },
#endif
#if defined(TIM2) && defined(LL_LPDMA1_REQUEST_TIM2_UPD)
        { 2, TIM2, LL_LPDMA1_REQUEST_TIM2_UPD },
#endif
#if defined(TIM3) && defined(LL_LPDMA1_REQUEST_TIM3_UPD)
        { 3, TIM3, LL_LPDMA1_REQUEST_TIM3_UPD },
#endif
#if defined(TIM4) && defined(LL_LPDMA1_REQUEST_TIM4_UPD)
        { 4, TIM4, LL_LPDMA1_REQUEST_TIM4_UPD },
#endif
#if defined(TIM5) && defined(LL_LPDMA1_REQUEST_TIM5_UPD)
        { 5, TIM5, LL_LPDMA1_REQUEST_TIM5_UPD },
#endif
#if defined(TIM1) && defined(LL_LPDMA1_REQUEST_TIM1_UPD)
        { 1, TIM1, LL_LPDMA1_REQUEST_TIM1_UPD },
#endif
#if defined(TIM8) && defined(LL_LPDMA1_REQUEST_TIM8_UPD)
        { 8, TIM8, LL_LPDMA1_REQUEST_TIM8_UPD },
#endif
#if defined(TIM15) && defined(LL_LPDMA1_REQUEST_TIM15_UPD)
        { 15, TIM15, LL_LPDMA1_REQUEST_TIM15_UPD },
#endif
#if defined(TIM16) && defined(LL_LPDMA1_REQUEST_TIM16_UPD)
        { 16, TIM16, LL_LPDMA1_REQUEST_TIM16_UPD },
#endif
#if defined(TIM17) && defined(LL_LPDMA1_REQUEST_TIM17_UPD)
        { 17, TIM17, LL_LPDMA1_REQUEST_TIM17_UPD },
#endif
#elif defined(STM32N6)
#if defined(TIM6) && defined(GPDMA1_REQUEST_TIM6_UP)
        { 6, TIM6, GPDMA1_REQUEST_TIM6_UP },
#endif
#if defined(TIM7) && defined(GPDMA1_REQUEST_TIM7_UP)
        { 7, TIM7, GPDMA1_REQUEST_TIM7_UP },
#endif
#if defined(TIM2) && defined(GPDMA1_REQUEST_TIM2_UP)
        { 2, TIM2, GPDMA1_REQUEST_TIM2_UP },
#endif
#if defined(TIM3) && defined(GPDMA1_REQUEST_TIM3_UP)
        { 3, TIM3, GPDMA1_REQUEST_TIM3_UP },
#endif
#if defined(TIM4) && defined(GPDMA1_REQUEST_TIM4_UP)
        { 4, TIM4, GPDMA1_REQUEST_TIM4_UP },
#endif
#if defined(TIM5) && defined(GPDMA1_REQUEST_TIM5_UP)
        { 5, TIM5, GPDMA1_REQUEST_TIM5_UP },
#endif
#if defined(TIM1) && defined(GPDMA1_REQUEST_TIM1_UP)
        { 1, TIM1, GPDMA1_REQUEST_TIM1_UP },
#endif
#if defined(TIM8) && defined(GPDMA1_REQUEST_TIM8_UP)
        { 8, TIM8, GPDMA1_REQUEST_TIM8_UP },
#endif
#if defined(TIM15) && defined(GPDMA1_REQUEST_TIM15_UP)
        { 15, TIM15, GPDMA1_REQUEST_TIM15_UP },
#endif
#if defined(TIM16) && defined(GPDMA1_REQUEST_TIM16_UP)
        { 16, TIM16, GPDMA1_REQUEST_TIM16_UP },
#endif
#if defined(TIM17) && defined(GPDMA1_REQUEST_TIM17_UP)
        { 17, TIM17, GPDMA1_REQUEST_TIM17_UP },
#endif
#else
#if defined(TIM6) && defined(DMA_REQUEST_TIM6_UP)
        { 6, TIM6, DMA_REQUEST_TIM6_UP },
#endif
#if defined(TIM7) && defined(DMA_REQUEST_TIM7_UP)
        { 7, TIM7, DMA_REQUEST_TIM7_UP },
#endif
#if defined(TIM2) && defined(DMA_REQUEST_TIM2_UP)
        { 2, TIM2, DMA_REQUEST_TIM2_UP },
#endif
#if defined(TIM3) && defined(DMA_REQUEST_TIM3_UP)
        { 3, TIM3, DMA_REQUEST_TIM3_UP },
#endif
#if defined(TIM4) && defined(DMA_REQUEST_TIM4_UP)
        { 4, TIM4, DMA_REQUEST_TIM4_UP },
#endif
#if defined(TIM5) && defined(DMA_REQUEST_TIM5_UP)
        { 5, TIM5, DMA_REQUEST_TIM5_UP },
#endif
#if defined(TIM1) && defined(DMA_REQUEST_TIM1_UP)
        { 1, TIM1, DMA_REQUEST_TIM1_UP },
#endif
#if defined(TIM8) && defined(DMA_REQUEST_TIM8_UP)
        { 8, TIM8, DMA_REQUEST_TIM8_UP },
#endif
#if defined(TIM15) && defined(DMA_REQUEST_TIM15_UP)
        { 15, TIM15, DMA_REQUEST_TIM15_UP },
#endif
#if defined(TIM16) && defined(DMA_REQUEST_TIM16_UP)
        { 16, TIM16, DMA_REQUEST_TIM16_UP },
#endif
#if defined(TIM17) && defined(DMA_REQUEST_TIM17_UP)
        { 17, TIM17, DMA_REQUEST_TIM17_UP },
#endif
#endif
    };
    uint32_t rxReq = 0u;
    if (!rasterSpiRxDmaReq(spi, &rxReq)) {
        return false;
    }

    // Reserve a free timer timebase (preferring pinless TIM6 / TIM7).
    TIM_TypeDef *chosenTim = NULL;
    int8_t chosenTimNum = 0;
    rccPeriphTag_t chosenRcc = 0;
    uint32_t txReq = 0;
    for (unsigned i = 0; i < ARRAYLEN(timCands); i++) {
        const rasterMuxTimerCand_t *tc = &timCands[i];
        const rccPeriphTag_t rcc = rasterFindTimerRcc(tc->tim);
        if (!rcc || !timerReserveTimebase(tc->timNum, OWNER_OSD)) {
            continue;
        }
        RCC_ClockCmd(rcc, ENABLE);
        __DSB();
        if (rasterTimerIdle(tc->tim, tc->timNum)) {
            chosenTim = tc->tim;
            chosenTimNum = tc->timNum;
            chosenRcc = rcc;
            txReq = tc->dmaReq;
            break;
        }
        timerReleaseTimebase(tc->timNum, OWNER_OSD);
    }
    if (!chosenTim) {
        return false;
    }

    // Claim RX DMA (reuse SPI's DMA1/DMA2 RX channel when possible, else first free DMA1/DMA2 channel).
    dmaIdentifier_e rxId = 0;
    bool rxAlloc = false;
#if defined(STM32H7)
    const dmaIdentifier_e firstDma = DMA_FIRST_HANDLER;
    const dmaIdentifier_e lastDma12 = (dmaIdentifier_e)(DMA_FIRST_HANDLER + 15);
#elif defined(STM32N6)
    // Use GPDMA1 exclusively to match GPDMA1_REQUEST_* and AHB PORT0 + AXI PORT1.
    const dmaIdentifier_e firstDma = GPDMA1_CH0_HANDLER;
    const dmaIdentifier_e lastDma12 = GPDMA1_CH15_HANDLER;
#else
    const dmaIdentifier_e firstDma = DMA_FIRST_HANDLER;
    const dmaIdentifier_e lastDma12 = DMA_LAST_HANDLER;
#endif
    for (dmaIdentifier_e id = firstDma; id <= lastDma12; id++) {
        dmaChannelDescriptor_t *desc = dmaGetDescriptorByIdentifier(id);
        if (desc && max7456Device.bus->dmaRx == desc && rasterTryClaimRxDma(id, spiDev, &rxAlloc)) {
            dmaEnable(id);
            if (!rasterDmaIsEnabled(desc) && !NVIC_GetPendingIRQ(desc->irqN)) {
                rxId = id;
                break;
            }
            if (rxAlloc) {
                dmaRelease(id, OWNER_OSD, 1);
                rxAlloc = false;
            }
        }
    }
    if (!rxId) {
        for (dmaIdentifier_e id = firstDma; id <= lastDma12; id++) {
            dmaChannelDescriptor_t *desc = dmaGetDescriptorByIdentifier(id);
            if (!desc || !dmaAllocate(id, OWNER_OSD, 1)) {
                continue;
            }
            dmaEnable(id);
            if (!rasterDmaIsEnabled(desc) && !NVIC_GetPendingIRQ(desc->irqN)) {
                rxId = id;
                rxAlloc = true;
                break;
            }
            dmaRelease(id, OWNER_OSD, 1);
        }
    }
    if (!rxId) {
        timerReleaseTimebase(chosenTimNum, OWNER_OSD);
        return false;
    }

    // Claim TX DMA (any free DMA1/DMA2 channel != rxId).
    dmaIdentifier_e txId = 0;
    bool txAlloc = false;
    for (dmaIdentifier_e id = firstDma; id <= lastDma12; id++) {
        if (id == rxId) {
            continue;
        }
        dmaChannelDescriptor_t *desc = dmaGetDescriptorByIdentifier(id);
        if (!desc || !dmaAllocate(id, OWNER_OSD, 1)) {
            continue;
        }
        dmaEnable(id);
        if (!rasterDmaIsEnabled(desc) && !NVIC_GetPendingIRQ(desc->irqN)) {
            txId = id;
            txAlloc = true;
            break;
        }
        dmaRelease(id, OWNER_OSD, 1);
    }
    if (!txId) {
        if (rxAlloc) {
            dmaRelease(rxId, OWNER_OSD, 1);
        }
        timerReleaseTimebase(chosenTimNum, OWNER_OSD);
        return false;
    }

    rasterHw.tim = chosenTim;
    rasterHw.timNum = chosenTimNum;
    rasterHw.timRcc = chosenRcc;
    rasterHw.txDmaId = txId;
    rasterHw.rxDmaId = rxId;
    rasterHw.txDesc = dmaGetDescriptorByIdentifier(txId);
    rasterHw.rxDesc = dmaGetDescriptorByIdentifier(rxId);
    rasterHw.txDmaReq = txReq;
    rasterHw.rxDmaReq = rxReq;
    rasterHw.rxTimerCc = 0u;
    saved.txAllocated = txAlloc;
    saved.rxAllocated = rxAlloc;
    return true;
#else
    static const rasterRxCand_t rxSpi2[] = { { DMA1_ST3_HANDLER, 0 } };
    static const rasterRxCand_t rxSpi3[] = { { DMA1_ST0_HANDLER, 0 }, { DMA1_ST2_HANDLER, 0 } };
    static const rasterRxCand_t rxSpi1[] = { { DMA2_ST0_HANDLER, 3 }, { DMA2_ST2_HANDLER, 3 } };
#if defined(SPI4)
    static const rasterRxCand_t rxSpi4[] = { { DMA2_ST0_HANDLER, 4 }, { DMA2_ST3_HANDLER, 5 } };
#endif
    static const rasterTxCand_t txDma1[] = {
#if defined(TIM6) && !defined(STM32F411xE)
        { 6, TIM6, DMA1_ST1_HANDLER, 7 },
#endif
#if defined(TIM7) && !defined(STM32F411xE)
        { 7, TIM7, DMA1_ST2_HANDLER, 1 },
        { 7, TIM7, DMA1_ST4_HANDLER, 1 },
#endif
        { 2, TIM2, DMA1_ST1_HANDLER, 3 },
        { 2, TIM2, DMA1_ST7_HANDLER, 3 },
        { 5, TIM5, DMA1_ST0_HANDLER, 6 },
        { 5, TIM5, DMA1_ST6_HANDLER, 6 },
        { 4, TIM4, DMA1_ST6_HANDLER, 2 },
        { 3, TIM3, DMA1_ST2_HANDLER, 5 },
    };
    static const rasterTxCand_t txDma2[] = {
#if defined(TIM8) && !defined(STM32F411xE)
        { 8, TIM8, DMA2_ST1_HANDLER, 7 },
#endif
        { 1, TIM1, DMA2_ST5_HANDLER, 6 },
    };

    const rasterRxCand_t *rxCands = NULL;
    unsigned rxCount = 0;
    const rasterTxCand_t *txCands = NULL;
    unsigned txCount = 0;
    if (spi == SPI2) {
        rxCands = rxSpi2; rxCount = ARRAYLEN(rxSpi2);
        txCands = txDma1; txCount = ARRAYLEN(txDma1);
    } else if (spi == SPI3) {
        rxCands = rxSpi3; rxCount = ARRAYLEN(rxSpi3);
        txCands = txDma1; txCount = ARRAYLEN(txDma1);
    } else if (spi == SPI1) {
        rxCands = rxSpi1; rxCount = ARRAYLEN(rxSpi1);
        txCands = txDma2; txCount = ARRAYLEN(txDma2);
#if defined(SPI4)
    } else if (spi == SPI4) {
        rxCands = rxSpi4; rxCount = ARRAYLEN(rxSpi4);
        txCands = txDma2; txCount = ARRAYLEN(txDma2);
#endif
    } else {
        return false;
    }

    for (unsigned r = 0; r < rxCount; r++) {
        bool rxAlloc = false;
        if (!rasterTryClaimRxDma(rxCands[r].dmaId, spiDev, &rxAlloc)) {
            continue;
        }
        dmaChannelDescriptor_t *rxDesc = dmaGetDescriptorByIdentifier(rxCands[r].dmaId);
        dmaEnable(rxCands[r].dmaId);
        if (rasterDmaIsEnabled(rxDesc) || NVIC_GetPendingIRQ(rxDesc->irqN)) {
            if (rxAlloc) {
                dmaRelease(rxCands[r].dmaId, OWNER_OSD, 1);
            }
            continue;
        }
        for (unsigned t = 0; t < txCount; t++) {
            const rasterTxCand_t *tc = &txCands[t];
            if (tc->dmaId == rxCands[r].dmaId) {
                continue;
            }
            const rccPeriphTag_t rcc = rasterFindTimerRcc(tc->tim);
            if (!rcc || !timerReserveTimebase(tc->timNum, OWNER_OSD)) {
                continue;
            }
            RCC_ClockCmd(rcc, ENABLE);
            __DSB();
            if (!rasterTimerIdle(tc->tim, tc->timNum)) {
                timerReleaseTimebase(tc->timNum, OWNER_OSD);
                continue;
            }
            bool txAlloc = false;
            if (!rasterTryClaimTxDma(tc->dmaId, spiDev, &txAlloc)) {
                timerReleaseTimebase(tc->timNum, OWNER_OSD);
                continue;
            }
            dmaChannelDescriptor_t *txDesc = dmaGetDescriptorByIdentifier(tc->dmaId);
            dmaEnable(tc->dmaId);
            if (rasterDmaIsEnabled(txDesc) || NVIC_GetPendingIRQ(txDesc->irqN)) {
                if (txAlloc) {
                    dmaRelease(tc->dmaId, OWNER_OSD, 1);
                }
                timerReleaseTimebase(tc->timNum, OWNER_OSD);
                continue;
            }
            rasterHw.tim = tc->tim;
            rasterHw.timNum = tc->timNum;
            rasterHw.timRcc = rcc;
            rasterHw.txDmaId = tc->dmaId;
            rasterHw.rxDmaId = rxCands[r].dmaId;
            rasterHw.txDesc = txDesc;
            rasterHw.rxDesc = rxDesc;
            rasterHw.txDmaReq = tc->dmaCh;
            rasterHw.rxDmaReq = rxCands[r].dmaCh;
            rasterHw.rxTimerCc = 0u;
            saved.txAllocated = txAlloc;
            saved.rxAllocated = rxAlloc;
            return true;
        }
        if (rxAlloc) {
            dmaRelease(rxCands[r].dmaId, OWNER_OSD, 1);
        }
    }

    // Pass 2: timer-paced RX DMA fallback when SPIx_RX DMA stream is claimed by
    // another peripheral (e.g. per-channel timer DShot). TIMx_UP drives TX DMA
    // and TIMx_CHy (CCER = 0, no GPIO output) paces RX DMA in 1:1 lockstep.
    static const rasterTimerRxPair_t pairsDma1[] = {
        { 5, TIM5, DMA1_ST6_HANDLER, 6, 1, DMA1_ST2_HANDLER, 6 },
        { 5, TIM5, DMA1_ST6_HANDLER, 6, 2, DMA1_ST4_HANDLER, 6 },
        { 5, TIM5, DMA1_ST0_HANDLER, 6, 1, DMA1_ST2_HANDLER, 6 },
        { 5, TIM5, DMA1_ST0_HANDLER, 6, 2, DMA1_ST4_HANDLER, 6 },
        { 2, TIM2, DMA1_ST1_HANDLER, 3, 1, DMA1_ST5_HANDLER, 3 },
        { 2, TIM2, DMA1_ST1_HANDLER, 3, 2, DMA1_ST6_HANDLER, 3 },
        { 2, TIM2, DMA1_ST7_HANDLER, 3, 1, DMA1_ST5_HANDLER, 3 },
        { 2, TIM2, DMA1_ST7_HANDLER, 3, 2, DMA1_ST6_HANDLER, 3 },
        { 3, TIM3, DMA1_ST2_HANDLER, 5, 1, DMA1_ST4_HANDLER, 5 },
        { 3, TIM3, DMA1_ST2_HANDLER, 5, 2, DMA1_ST5_HANDLER, 5 },
        { 3, TIM3, DMA1_ST2_HANDLER, 5, 3, DMA1_ST7_HANDLER, 5 },
        { 4, TIM4, DMA1_ST6_HANDLER, 2, 1, DMA1_ST0_HANDLER, 2 },
        { 4, TIM4, DMA1_ST6_HANDLER, 2, 3, DMA1_ST7_HANDLER, 2 },
    };
    static const rasterTimerRxPair_t pairsDma2[] = {
#if defined(TIM8) && !defined(STM32F411xE)
        { 8, TIM8, DMA2_ST1_HANDLER, 7, 1, DMA2_ST2_HANDLER, 7 },
        { 8, TIM8, DMA2_ST1_HANDLER, 7, 2, DMA2_ST3_HANDLER, 7 },
        { 8, TIM8, DMA2_ST1_HANDLER, 7, 3, DMA2_ST4_HANDLER, 7 },
#endif
        { 1, TIM1, DMA2_ST5_HANDLER, 6, 1, DMA2_ST1_HANDLER, 6 },
        { 1, TIM1, DMA2_ST5_HANDLER, 6, 2, DMA2_ST2_HANDLER, 6 },
        { 1, TIM1, DMA2_ST5_HANDLER, 6, 4, DMA2_ST4_HANDLER, 6 },
    };
    const rasterTimerRxPair_t *pairs = NULL;
    unsigned pairCount = 0;
    if (spi == SPI2 || spi == SPI3) {
        pairs = pairsDma1; pairCount = ARRAYLEN(pairsDma1);
    } else if (spi == SPI1
#if defined(SPI4)
        || spi == SPI4
#endif
    ) {
        pairs = pairsDma2; pairCount = ARRAYLEN(pairsDma2);
    } else {
        return false;
    }
    for (unsigned i = 0; i < pairCount; i++) {
        const rasterTimerRxPair_t *p = &pairs[i];
        if (p->txDmaId == p->rxDmaId) {
            continue;
        }
        const rccPeriphTag_t rcc = rasterFindTimerRcc(p->tim);
        if (!rcc || !timerReserveTimebase(p->timNum, OWNER_OSD)) {
            continue;
        }
        RCC_ClockCmd(rcc, ENABLE);
        __DSB();
        if (!rasterTimerIdle(p->tim, p->timNum)) {
            timerReleaseTimebase(p->timNum, OWNER_OSD);
            continue;
        }
        bool txAlloc = false;
        if (!rasterTryClaimTxDma(p->txDmaId, spiDev, &txAlloc)) {
            timerReleaseTimebase(p->timNum, OWNER_OSD);
            continue;
        }
        dmaChannelDescriptor_t *txDesc = dmaGetDescriptorByIdentifier(p->txDmaId);
        dmaEnable(p->txDmaId);
        if (rasterDmaIsEnabled(txDesc) || NVIC_GetPendingIRQ(txDesc->irqN)) {
            if (txAlloc) {
                dmaRelease(p->txDmaId, OWNER_OSD, 1);
            }
            timerReleaseTimebase(p->timNum, OWNER_OSD);
            continue;
        }
        bool rxAlloc = false;
        if (!rasterTryClaimTxDma(p->rxDmaId, spiDev, &rxAlloc)) {
            if (txAlloc) {
                dmaRelease(p->txDmaId, OWNER_OSD, 1);
            }
            timerReleaseTimebase(p->timNum, OWNER_OSD);
            continue;
        }
        dmaChannelDescriptor_t *rxDesc = dmaGetDescriptorByIdentifier(p->rxDmaId);
        dmaEnable(p->rxDmaId);
        if (rasterDmaIsEnabled(rxDesc) || NVIC_GetPendingIRQ(rxDesc->irqN)) {
            if (rxAlloc) {
                dmaRelease(p->rxDmaId, OWNER_OSD, 1);
            }
            if (txAlloc) {
                dmaRelease(p->txDmaId, OWNER_OSD, 1);
            }
            timerReleaseTimebase(p->timNum, OWNER_OSD);
            continue;
        }
        rasterHw.tim = p->tim;
        rasterHw.timNum = p->timNum;
        rasterHw.timRcc = rcc;
        rasterHw.txDmaId = p->txDmaId;
        rasterHw.rxDmaId = p->rxDmaId;
        rasterHw.txDesc = txDesc;
        rasterHw.rxDesc = rxDesc;
        rasterHw.txDmaReq = p->txCh;
        rasterHw.rxDmaReq = p->rxCh;
        rasterHw.rxTimerCc = p->rxCc;
        saved.txAllocated = txAlloc;
        saved.rxAllocated = rxAlloc;
        return true;
    }
    return false;
#endif
}

static bool rasterReserve(void)
{
    if (!rasterHw.spi || !rasterFindAndClaimRoute(rasterHw.spi, rasterHw.spiDev)) {
        return false;
    }
    rasterHw.timClkHz = timerClockFromInstance((const timerResource_t *)rasterHw.tim);
    rasterTimClkMhz = MAX(rasterHw.timClkHz / 1000000u, 1u);

#if defined(AT32F4)
    saved.cr1 = rasterHw.tim->ctrl1;
    saved.psc = rasterHw.tim->div;
    saved.arr = rasterHw.tim->pr;
    saved.cnt = rasterHw.tim->cval;
#else
    saved.cr1 = rasterHw.tim->CR1;
    saved.psc = rasterHw.tim->PSC;
    saved.arr = rasterHw.tim->ARR;
    saved.cnt = rasterHw.tim->CNT;
#endif
    saved.tx = rasterSaveStream(rasterHw.txDesc);
    saved.rx = rasterSaveStream(rasterHw.rxDesc);
#if defined(AT32F4)
    saved.txMuxCcr = ((dmamux_channel_type *)rasterHw.txDesc->dmamux)->muxctrl;
    saved.rxMuxCcr = ((dmamux_channel_type *)rasterHw.rxDesc->dmamux)->muxctrl;
#elif RASTER_USE_DMAMUX
    saved.txMuxCcr = rasterDmamuxCh(rasterHw.txDmaId)->CCR;
    saved.rxMuxCcr = rasterDmamuxCh(rasterHw.rxDmaId)->CCR;
#elif !RASTER_FLEX_DMA
    if (rasterHw.rxTimerCc != 0u) {
        saved.ccer = rasterHw.tim->CCER;
        saved.ccmr1 = rasterHw.tim->CCMR1;
        saved.ccmr2 = rasterHw.tim->CCMR2;
        switch (rasterHw.rxTimerCc) {
        case 1u: saved.ccr = rasterHw.tim->CCR1; break;
        case 2u: saved.ccr = rasterHw.tim->CCR2; break;
        case 3u: saved.ccr = rasterHw.tim->CCR3; break;
        case 4u: saved.ccr = rasterHw.tim->CCR4; break;
        default: saved.ccr = 0u; break;
        }
    }
#endif
    saved.priority = NVIC_GetPriority(rasterHw.txDesc->irqN);
    saved.txEnabled = NVIC_GetEnableIRQ(rasterHw.txDesc->irqN);
    saved.rxEnabled = NVIC_GetEnableIRQ(rasterHw.rxDesc->irqN);
    saved.callback = rasterHw.txDesc->irqHandlerCallback;
    saved.userParam = rasterHw.txDesc->userParam;
    saved.completeFlag = rasterHw.txDesc->completeFlag;
    saved.hasRoute = true;
    NVIC_DisableIRQ(rasterHw.txDesc->irqN);
    NVIC_DisableIRQ(rasterHw.rxDesc->irqN);
    return true;
}

static NOINLINE void rasterRestoreResources(void)
{
    if (!saved.hasRoute) {
        return;
    }
    TIM_TypeDef *tim = rasterHw.tim;
    dmaChannelDescriptor_t *txDesc = rasterHw.txDesc;
    dmaChannelDescriptor_t *rxDesc = rasterHw.rxDesc;
#if defined(AT32F4)
    tim->ctrl1 = saved.cr1;
    tim->div = saved.psc;
    tim->pr = saved.arr;
    tim->swevt = 1u;
    tim->cval = saved.cnt;
    tim->ists = 0u;
#else
    tim->CR1 = saved.cr1;
    tim->PSC = saved.psc;
    tim->ARR = saved.arr;
#if !RASTER_FLEX_DMA
    if (rasterHw.rxTimerCc != 0u) {
        tim->CCER = saved.ccer;
        tim->CCMR1 = saved.ccmr1;
        tim->CCMR2 = saved.ccmr2;
        switch (rasterHw.rxTimerCc) {
        case 1u: tim->CCR1 = saved.ccr; break;
        case 2u: tim->CCR2 = saved.ccr; break;
        case 3u: tim->CCR3 = saved.ccr; break;
        case 4u: tim->CCR4 = saved.ccr; break;
        default: break;
        }
    }
#endif
    tim->EGR = TIM_EGR_UG;
    tim->CNT = saved.cnt;
    tim->SR = 0;
#endif
    DMA_CLEAR_FLAG(txDesc, RASTER_DMA_ALL_MASK);
    DMA_CLEAR_FLAG(rxDesc, RASTER_DMA_ALL_MASK);
#if defined(AT32F4)
    ((dmamux_channel_type *)txDesc->dmamux)->muxctrl = saved.txMuxCcr;
    ((dmamux_channel_type *)rxDesc->dmamux)->muxctrl = saved.rxMuxCcr;
#elif RASTER_USE_DMAMUX
    rasterDmamuxCh(rasterHw.txDmaId)->CCR = saved.txMuxCcr;
    rasterDmamuxCh(rasterHw.rxDmaId)->CCR = saved.rxMuxCcr;
#endif
    rasterRestoreStream(txDesc, &saved.tx);
    rasterRestoreStream(rxDesc, &saved.rx);
    txDesc->irqHandlerCallback = saved.callback;
    txDesc->userParam = saved.userParam;
    txDesc->completeFlag = saved.completeFlag;
    NVIC_ClearPendingIRQ(txDesc->irqN);
    NVIC_ClearPendingIRQ(rxDesc->irqN);
    NVIC_SetPriority(txDesc->irqN, saved.priority);
    if (saved.rxEnabled) {
        NVIC_EnableIRQ(rxDesc->irqN);
    }
    if (saved.txEnabled) {
        NVIC_EnableIRQ(txDesc->irqN);
    }
    rasterRelease();
}

static void rasterFinish(void);
static void rasterBeginStop(void);
static void rasterStopStep(IO_t csn);

bool max7456RasterStopSync(void)
{
    rasterFontVerified = false;
    rasterBootSplashPending = false;
    rasterBootAutoStartPending = false;
    if (phase == RASTER_OFF && !max7456RasterIsActive()) {
        return true;
    }
    const IO_t csn = max7456Device.busType_u.spi.csnPin;
    if (phase == RASTER_RUNNING) {
        rasterBeginStop();
    } else if (phase != RASTER_DRAIN && phase != RASTER_RESTORE) {
        cancel = true;
        if (phase <= RASTER_SAVE) {
            rasterFinish();
        } else {
            phase = RASTER_RESTORE;
            step = 0;
        }
    }
    const uint32_t t0 = micros();
    while ((phase != RASTER_OFF || max7456RasterIsActive()) && (uint32_t)(micros() - t0) < 5000u) {
        if (phase == RASTER_DRAIN || phase == RASTER_RESTORE) {
            rasterStopStep(csn);
        } else {
            rasterFinish();
        }
    }
    return (phase == RASTER_OFF && !max7456RasterIsActive());
}

void max7456RasterInvalidateFont(void)
{
    (void)max7456RasterStopSync();
}

static void rasterFinish(void)
{
    const IO_t csn = max7456Device.busType_u.spi.csnPin;
    rasterSpiEnd8(rasterHw.spi, csn);
    IOHi(csn);
    if (rasterIoFailed) {
        rasterFault = RASTER_IO;
        rasterIoFailed = false;
    }
    if (phase >= RASTER_PREPARE) {
        rasterRestoreResources();
        max7456RepaintAfterRaster();
    }
    rasterDmaActive = false;
    rasterHoldOsd = false;
    rasterBootSplashActive = false;
    rasterBootLogoDrawn = false;
    rasterBootLogoSlice = 0u;
    rasterSuppressWidgets = false;
    rasterTextCopyRequested = false;
    rasterTextState = RASTER_TEXT_IDLE;
    rasterTextCopyRow = 0u;
    phase = RASTER_OFF;
}

static void rasterFontStep(IO_t csn)
{
    rasterSpi_t *const spi = rasterHw.spi;
    switch (phase) {
    case RASTER_FONT_BEGIN:
        rasterSavedVm0 = rasterRegRead(spi, csn, 0x80);
        rasterRegWrite(spi, csn, 0, rasterSavedVm0 & ~8u);
        fontSlot = RASTER_GLYPH_BASE;
        since = millis();
        phase = RASTER_FONT_SELECT;
        break;
    case RASTER_FONT_SELECT:
        if (millis() - since < 2) {
            break;
        }
        rasterRegWrite(spi, csn, 0x09, fontSlot);
        rasterRegWrite(spi, csn, 0x08, 0x50); // NVM to shadow RAM only (0 NVM writes)
        since = millis();
        phase = RASTER_FONT_BUSY;
        break;
    case RASTER_FONT_BUSY:
        if (rasterRegRead(spi, csn, 0xA0) & 0x20) {
            if (millis() - since > 50) {
                rasterFault = RASTER_IO;
                cancel = true;
            }
            break;
        }
        if (fontSlot < RASTER_SUB_BASE) {
            rasterGenerate3cGlyph(fontSlot, expectedGlyph);
        } else if (fontSlot < RASTER_ALPHA_BASE) {
            rasterGenerateSubGlyph(fontSlot, expectedGlyph);
        } else {
            rasterGenerateAlphaGlyph(fontSlot, expectedGlyph);
        }
        step = 0;
        phase = RASTER_FONT_READ;
        break;
    case RASTER_FONT_READ:
        for (unsigned i = 0; i < 2u && step < sizeof(expectedGlyph); i++) {
            rasterRegWrite(spi, csn, 0x0A, step);
            if (rasterRegRead(spi, csn, 0xC0) != expectedGlyph[step] || rasterIoFailed) {
                cancel = true;
                break;
            }
            step++;
        }
        if (step == sizeof(expectedGlyph)) {
            if (++fontSlot == RASTER_ALPHA_BASE + RASTER_ALPHA_COUNT) {
                rasterFontVerified = true;
                cancel = true;
            } else {
                phase = RASTER_FONT_SELECT;
            }
        }
        break;
    default:
        break;
    }
    if (cancel) {
        const bool autoChain = rasterBootAutoStartPending && rasterFontVerified && !rasterIoFailed;
        const bool keepSplash = autoChain && rasterBootSplashActive;
        rasterBootAutoStartPending = false;
        rasterRegWrite(spi, csn, 0, rasterSavedVm0);
        const bool writeFailed = rasterIoFailed;
        rasterFinish();
        if (writeFailed) {
            rasterFontVerified = false;
            rasterBootSplashActive = false;
            rasterBootLogoDrawn = false;
        } else if (autoChain) {
            rasterBootSplashActive = keepSplash;
            if (!rasterRequest(false)) {
                rasterBootSplashActive = false;
                rasterBootLogoDrawn = false;
            }
        } else {
            rasterBootSplashActive = false;
            rasterBootLogoDrawn = false;
        }
    }
}

static NOINLINE void rasterStartStreams(IO_t csn)
{
    rasterSpi_t *const spi = rasterHw.spi;
    TIM_TypeDef *const tim = rasterHw.tim;
    dmaChannelDescriptor_t *const txDesc = rasterHw.txDesc;
    dmaChannelDescriptor_t *const rxDesc = rasterHw.rxDesc;
    const uint64_t lineNs = rasterIsPal ? 64000ULL : 63556ULL;
    const uint32_t ticks = (uint32_t)((lineNs * (uint64_t)rasterHw.timClkHz)
        / ((uint64_t)rasterSlotsPerLine * 1000000000ULL));
    rasterNomArr = (ticks > 1u) ? (uint16_t)(ticks - 1u) : 1u;

    rasterPllLocked = 0; rasterLockStreak = 0; rasterPrevVsActive = false; rasterCurLine = -1; rasterLastParity = 2;
    rasterFields = 0; rasterLinesTotal = 0; rasterLockedLines = 0; rasterHsHits = 0; rasterHsMiss = 0;
    rasterParityAltOk = 0; rasterParityAltErr = 0; rasterBudgetClips = 0; rasterSpiOvr = 0;
    rasterIsrCount = 0; rasterIsrUsMax = 0; rasterIsrCyclesSum = 0; rasterSlotMin = 999; rasterSlotMax = -999;
    rasterFieldLenMin = 9999; rasterFieldLenMax = 0; rasterLinesSinceVsRise = 0;
    rasterLastAnimField = 0;

    const uint16_t totalWords = (uint16_t)(2u * RASTER_BLOCK_LINES * rasterSlotsPerLine);
    for (uint16_t i = 0; i < totalWords; i++) {
        rasterTxBuf[i] = 0xA000u;
        rasterRxBuf[i] = 0x0000u;
    }
#if RASTER_USE_DCACHE
    rasterCacheCleanBuf(rasterTxBuf, (uint32_t)totalWords * sizeof(uint16_t));
    rasterCacheCleanBuf(rasterRxBuf, (uint32_t)totalWords * sizeof(uint16_t));
    rasterCacheInvBuf(rasterRxBuf, (uint32_t)totalWords * sizeof(uint16_t));
#endif
    for (uint8_t i = 0; i < 2u * RASTER_BLOCK_LINES; i++) {
        rasterPrevEnd[i] = rasterRadarEnd;
    }
    rasterPreloadedMask = 0;

    rasterExpectedHalf = 0;
    rasterVsWidth = rasterMissStreak = rasterUnlockedLines = 0;
    rasterHaveRise = false;
    rasterAnimFrames = rasterRepeats = rasterUnsent = rasterUnsentColumns = rasterLastUnsentY = 0;

    DMA_CLEAR_FLAG(txDesc, RASTER_DMA_ALL_MASK);
    DMA_CLEAR_FLAG(rxDesc, RASTER_DMA_ALL_MASK);
    rasterSpiStart16Dma(spi);

#if defined(AT32F4)
    ((dmamux_channel_type *)rxDesc->dmamux)->muxctrl = rasterHw.rxDmaReq;
    ((dmamux_channel_type *)txDesc->dmamux)->muxctrl = rasterHw.txDmaReq;
#elif RASTER_USE_DMAMUX
    rasterDmamuxCh(rasterHw.rxDmaId)->CCR = rasterHw.rxDmaReq;
    rasterDmamuxCh(rasterHw.txDmaId)->CCR = rasterHw.txDmaReq;
#endif

#if defined(AT32F4)
    DMA_Channel_TypeDef *const rxCh = (DMA_Channel_TypeDef *)rxDesc->ref;
    DMA_Channel_TypeDef *const txCh = (DMA_Channel_TypeDef *)txDesc->ref;
    const uint32_t rxCtrl = (1u << 10) | (1u << 8) | (1u << 7) | (1u << 5) | (2u << 12);
    rxCh->paddr = rasterSpiRxAddr(spi);
    rxCh->maddr = (uint32_t)rasterRxBuf;
    rxCh->dtcnt = totalWords;
    rxCh->ctrl  = rxCtrl;

    txCh->paddr = rasterSpiTxAddr(spi);
    txCh->maddr = (uint32_t)rasterTxBuf;
    txCh->dtcnt = totalWords;
    txCh->ctrl  = rxCtrl | (1u << 4) | (1u << 2) | (1u << 1) | (1u << 3);
#elif RASTER_DMA_XPDMA
    DMA_Channel_TypeDef *const rxCh = (DMA_Channel_TypeDef *)rxDesc->ref;
    DMA_Channel_TypeDef *const txCh = (DMA_Channel_TypeDef *)txDesc->ref;
    const uint32_t totalBytes = (uint32_t)totalWords * sizeof(uint16_t);
#if defined(STM32N6) || defined(STM32H5)
    const uint32_t rxPortBits = DMA_CTR1_DAP;
    const uint32_t txPortBits = DMA_CTR1_SAP;
    const uint32_t linkPortBits = DMA_CCR_LAP;
#else
    const uint32_t rxPortBits = 0u;
    const uint32_t txPortBits = 0u;
    const uint32_t linkPortBits = 0u;
#endif
    rxCh->CCR = DMA_CCR_RESET;
    rxCh->CFCR = RASTER_DMA_ALL_MASK | DMA_CSR_SUSPF;
    const uint32_t rxNodeAddr = (uint32_t)&rasterRxNode;
    const uint32_t rxCllr = (rxNodeAddr & DMA_CLLR_LA) | DMA_CLLR_UB1 | DMA_CLLR_UDA | DMA_CLLR_ULL;
    rasterRxNode.cbr1 = totalBytes & DMA_CBR1_BNDT;
    rasterRxNode.addr = (uint32_t)rasterRxBuf;
    rasterRxNode.cllr = rxCllr;
    rxCh->CLBAR = rxNodeAddr & DMA_CLBAR_LBA;
    rxCh->CTR1  = DMA_CTR1_DINC | (1u << DMA_CTR1_SDW_LOG2_Pos) | (1u << DMA_CTR1_DDW_LOG2_Pos) | rxPortBits;
    rxCh->CTR2  = (rasterHw.rxDmaReq & DMA_CTR2_REQSEL);
    rxCh->CBR1  = totalBytes & DMA_CBR1_BNDT;
    rxCh->CSAR  = rasterSpiRxAddr(spi);
    rxCh->CDAR  = (uint32_t)rasterRxBuf;
    rxCh->CLLR  = rxCllr;
    rxCh->CCR   = DMA_CCR_PRIO_1 | linkPortBits;

    txCh->CCR = DMA_CCR_RESET;
    txCh->CFCR = RASTER_DMA_ALL_MASK | DMA_CSR_SUSPF;
    const uint32_t txNodeAddr = (uint32_t)&rasterTxNode;
    const uint32_t txCllr = (txNodeAddr & DMA_CLLR_LA) | DMA_CLLR_UB1 | DMA_CLLR_USA | DMA_CLLR_ULL;
    rasterTxNode.cbr1 = totalBytes & DMA_CBR1_BNDT;
    rasterTxNode.addr = (uint32_t)rasterTxBuf;
    rasterTxNode.cllr = txCllr;
    txCh->CLBAR = txNodeAddr & DMA_CLBAR_LBA;
    txCh->CTR1  = DMA_CTR1_SINC | (1u << DMA_CTR1_SDW_LOG2_Pos) | (1u << DMA_CTR1_DDW_LOG2_Pos) | txPortBits;
#if defined(DMA_CTR2_DREQ)
    txCh->CTR2  = DMA_CTR2_DREQ | (rasterHw.txDmaReq & DMA_CTR2_REQSEL);
#else
    txCh->CTR2  = (rasterHw.txDmaReq & DMA_CTR2_REQSEL);
#endif
    txCh->CBR1  = totalBytes & DMA_CBR1_BNDT;
    txCh->CSAR  = (uint32_t)rasterTxBuf;
    txCh->CDAR  = rasterSpiTxAddr(spi);
    txCh->CLLR  = txCllr;
    txCh->CCR   = DMA_CCR_PRIO_1 | linkPortBits
        | DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_DTEIE | DMA_CCR_ULEIE | DMA_CCR_USEIE;
#if RASTER_USE_DCACHE
    rasterCacheCleanBuf(&rasterTxNode, sizeof(rasterTxNode));
    rasterCacheCleanBuf(&rasterRxNode, sizeof(rasterRxNode));
#endif
    __DSB();
#elif RASTER_DMA_CH_BASED
    DMA_Channel_TypeDef *const rxCh = (DMA_Channel_TypeDef *)rxDesc->ref;
    DMA_Channel_TypeDef *const txCh = (DMA_Channel_TypeDef *)txDesc->ref;
    rxCh->CPAR  = rasterSpiRxAddr(spi);
    rxCh->CMAR  = (uint32_t)rasterRxBuf;
    rxCh->CNDTR = totalWords;
    rxCh->CCR   = DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PL_1;

    txCh->CPAR  = rasterSpiTxAddr(spi);
    txCh->CMAR  = (uint32_t)rasterTxBuf;
    txCh->CNDTR = totalWords;
    txCh->CCR   = DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_CIRC
        | DMA_CCR_DIR | DMA_CCR_PL_1 | DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_TEIE;
#else
    DMA_Stream_TypeDef *const rxSt = (DMA_Stream_TypeDef *)rxDesc->ref;
    DMA_Stream_TypeDef *const txSt = (DMA_Stream_TypeDef *)txDesc->ref;
#if RASTER_USE_DMAMUX
    const uint32_t rxChSel = 0u;
    const uint32_t txChSel = 0u;
#else
    const uint32_t rxChSel = (rasterHw.rxDmaReq << 25);
    const uint32_t txChSel = (rasterHw.txDmaReq << 25);
#endif
    rxSt->PAR  = rasterSpiRxAddr(spi);
    rxSt->M0AR = (uint32_t)rasterRxBuf;
    rxSt->NDTR = totalWords;
    rxSt->FCR  = 0;
    rxSt->CR   = rxChSel | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_1;

    txSt->PAR  = rasterSpiTxAddr(spi);
    txSt->M0AR = (uint32_t)rasterTxBuf;
    txSt->NDTR = totalWords;
    txSt->FCR  = 0;
    txSt->CR   = txChSel | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC
        | DMA_SxCR_DIR_0 | DMA_SxCR_PL_1 | DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
#endif

    dmaSetHandler(rasterHw.txDmaId, rasterDmaTxIrq, NVIC_BUILD_PRIORITY(6, 0), 0);

    IOLo(csn);
    rasterDmaActive = true;
    rasterLastIrqUs = micros();
    phase = RASTER_RUNNING;

#if defined(AT32F4)
    rxCh->ctrl |= DMA_CCR_EN;
    txCh->ctrl |= DMA_CCR_EN;
#elif RASTER_DMA_CH_BASED || RASTER_DMA_XPDMA
    rxCh->CCR |= DMA_CCR_EN;
    txCh->CCR |= DMA_CCR_EN;
#else
    rxSt->CR |= DMA_SxCR_EN;
    txSt->CR |= DMA_SxCR_EN;
#endif

#if defined(AT32F4)
    tim->ctrl1 = 0u;
    tim->div   = 0u;
    tim->pr    = rasterNomArr;
    tim->cval  = 0u;
    tim->swevt = 1u;
    tim->ists  = 0u;
    tim->iden  = (1u << 8); // ovfden
    tim->ctrl1 = (1u << 7) | 1u; // prben | tmren
#else
    tim->CR1  = 0;
    tim->PSC  = 0;
    tim->ARR  = rasterNomArr;
#if !RASTER_FLEX_DMA
    if (rasterHw.rxTimerCc != 0u) {
        const uint32_t rxCcVal = MAX((uint32_t)(rasterNomArr / 4u), 4u);
        uint32_t rxCcDier = 0u;
        tim->CCER = 0u;
        tim->CCMR1 = 0u;
        tim->CCMR2 = 0u;
        switch (rasterHw.rxTimerCc) {
        case 1u: tim->CCR1 = rxCcVal; rxCcDier = TIM_DIER_CC1DE; break;
        case 2u: tim->CCR2 = rxCcVal; rxCcDier = TIM_DIER_CC2DE; break;
        case 3u: tim->CCR3 = rxCcVal; rxCcDier = TIM_DIER_CC3DE; break;
        case 4u: tim->CCR4 = rxCcVal; rxCcDier = TIM_DIER_CC4DE; break;
        default: break;
        }
        tim->EGR  = TIM_EGR_UG;
        tim->SR   = 0;
        tim->CNT  = rasterNomArr;
        tim->DIER = TIM_DIER_UDE | rxCcDier;
        tim->CR1  = TIM_CR1_ARPE | TIM_CR1_CEN;
        return;
    }
#endif
    tim->CNT  = 0;
    tim->EGR  = TIM_EGR_UG;
    tim->SR   = 0;
    tim->DIER = TIM_DIER_UDE;
    tim->CR1  = TIM_CR1_ARPE | TIM_CR1_CEN;
#endif
}

static void rasterBeginStop(void)
{
    NVIC_DisableIRQ(rasterHw.txDesc->irqN);
#if defined(AT32F4)
    rasterHw.tim->iden = 0u;
    rasterHw.tim->ctrl1 = 0u;
    ((DMA_Channel_TypeDef *)rasterHw.txDesc->ref)->ctrl &= ~DMA_CCR_EN;
#else
    rasterHw.tim->DIER = 0;
    rasterHw.tim->CR1 = 0;
#if RASTER_DMA_XPDMA
    (void)rasterXpDmaStopChannel((DMA_Channel_TypeDef *)rasterHw.txDesc->ref);
#elif RASTER_DMA_CH_BASED
    ((DMA_Channel_TypeDef *)rasterHw.txDesc->ref)->CCR &= ~DMA_CCR_EN;
#else
    ((DMA_Stream_TypeDef *)rasterHw.txDesc->ref)->CR &= ~DMA_SxCR_EN;
#endif
#endif
    since = micros();
    phase = RASTER_DRAIN;
    rasterPllLocked = false;
}

static void rasterStopStep(IO_t csn)
{
    rasterSpi_t *const spi = rasterHw.spi;
    if (phase == RASTER_DRAIN) {
#if RASTER_DMA_XPDMA
        if (rasterDmaIsEnabled(rasterHw.txDesc)) {
            (void)rasterXpDmaStopChannel((DMA_Channel_TypeDef *)rasterHw.txDesc->ref);
        }
#endif
        if (!rasterDmaIsEnabled(rasterHw.txDesc) && rasterSpiTxDone(spi)) {
#if defined(AT32F4)
            ((DMA_Channel_TypeDef *)rasterHw.rxDesc->ref)->ctrl &= ~DMA_CCR_EN;
#elif RASTER_DMA_XPDMA
            (void)rasterXpDmaStopChannel((DMA_Channel_TypeDef *)rasterHw.rxDesc->ref);
#elif RASTER_DMA_CH_BASED
            ((DMA_Channel_TypeDef *)rasterHw.rxDesc->ref)->CCR &= ~DMA_CCR_EN;
#else
            ((DMA_Stream_TypeDef *)rasterHw.rxDesc->ref)->CR &= ~DMA_SxCR_EN;
#endif
            if (!rasterDmaIsEnabled(rasterHw.rxDesc)) {
                IOHi(csn);
                rasterSpiStop16Dma(spi);
                rasterSpiBegin8(spi);
                rasterDmaActive = false;
                phase = RASTER_RESTORE;
                step = 0;
                return;
            }
        }
        if ((uint32_t)micros() - since > 2000u) {
            // Keep polling until DMA and SPI go quiescent; never release live DMA.
            rasterFault = RASTER_IO;
            since = micros();
        }
        return;
    }
    if (step == 0) {
        IOLo(csn);
        rasterSpiXfer8(spi, 0xffu);
        rasterSpiWaitDone(spi);
        IOHi(csn);
        rasterDelayNs(250);
    } else if (step == 1) {
        rasterRegWrite(spi, csn, 4, saved.dmm);
    } else if (step == 2) {
        rasterRegWrite(spi, csn, 1, saved.vm1);
    } else if (step == 3) {
        rasterRegWrite(spi, csn, 0x0c, saved.osdm);
    } else if (step <= 19) {
        rasterRegWrite(spi, csn, 0x10 + step - 4, saved.rb[step - 4]);
    } else {
        rasterRegWrite(spi, csn, 0, rasterSavedVm0);
        rasterFinish();
    }
    step++;
}

static void rasterStartStep(IO_t csn)
{
    rasterSpi_t *const spi = rasterHw.spi;
    switch (phase) {
    case RASTER_PREPARE:
        if (step < 18u) {
            memset(&rasterFb[step++ * 16u], 0x55, 16u * RASTER_FB_COLS);
        } else {
            memset(rasterSentRow, 0xff, sizeof(rasterSentRow));
            memset(rasterSentRaw, 0xff, sizeof(rasterSentRaw));
            step = 0;
            phase = RASTER_SCENE;
        }
        break;
    case RASTER_SCENE:
        osdAnalyzeActiveElements();
        step = 0;
        phase = RASTER_SAVE;
        break;
    case RASTER_SAVE:
        if (step == 0) {
            rasterSavedVm0 = rasterRegRead(spi, csn, 0x80);
        } else if (step == 1) {
            saved.vm1 = rasterRegRead(spi, csn, 0x81);
        } else if (step == 2) {
            saved.dmm = rasterRegRead(spi, csn, 0x84);
        } else if (step == 3) {
            saved.osdm = rasterRegRead(spi, csn, 0x8c);
        } else {
            saved.rb[step - 4] = rasterRegRead(spi, csn, 0x90 + step - 4);
        }
        if (++step > 19u) {
            since = millis();
            phase = RASTER_SETTLE;
        }
        break;
    case RASTER_SETTLE:
        if (millis() - since < 20) {
            break;
        }
        rasterStartStat = rasterRegRead(spi, csn, 0xa0);
        if (rasterIsPal != ((rasterSavedVm0 & 0x40) != 0)) {
            rasterFault = RASTER_SOURCE;
            break;
        }
        if (!(rasterStartStat & 4u) && (rasterStartStat & 3u) != (rasterIsPal ? 1u : 2u)) {
            rasterFault = RASTER_SOURCE;
            break;
        }
        rasterLine0 = rasterIsPal ? 16u : 12u;
        rasterRegWrite(spi, csn, 4, 4); // Clear display memory
        phase = RASTER_CLEAR;
        since = millis();
        break;
    case RASTER_CLEAR:
        if (rasterRegRead(spi, csn, 0x84) & 4u) {
            if (millis() - since > 50) {
                rasterFault = RASTER_IO;
            }
            break;
        }
        rasterRegWrite(spi, csn, 4, 0);
        step = 0;
        phase = RASTER_SETUP;
        break;
    case RASTER_SETUP:
        if (step == 0) {
            rasterRegWrite(spi, csn, 1, 0x47);
        } else if (step == 1) {
            rasterRegWrite(spi, csn, 0x0c, RASTER_OSDM_REG);
        } else {
            rasterRegWrite(spi, csn, 0x10 + step - 2, 1);
        }
        if (++step == 18u) {
            phase = RASTER_INITIAL;
        }
        break;
    case RASTER_INITIAL:
        rasterStartStreams(csn);
        break;
    default:
        break;
    }
}

static bool rasterStalled(void)
{
    const uint32_t last = rasterLastIrqUs;
    return (uint32_t)micros() - last > 2000u;
}

// ============================================================================
// Public Canvas & Boot Splash API
// ============================================================================
bool max7456RasterGetCanvas(displayCanvas_t *canvas)
{
    if (!canvas || !rasterDmaActive || !rasterPllLocked) {
        return false;
    }
    const uint16_t h = rasterIsPal ? MAX7456_RASTER_PAL_HEIGHT : MAX7456_RASTER_NTSC_HEIGHT;
    max7456RasterCanvasInit(&rasterCanvasCtx, rasterImages[rasterFront ^ 1u], h, rasterIsPal);
    max7456RasterCanvasBind(canvas, &rasterCanvasCtx);
    return true;
}

bool max7456RasterIsBootSplashActive(void)
{
    return rasterBootSplashActive && max7456RasterIsActive();
}

void max7456RasterStartBootSplash(timeUs_t splashDurationUs)
{
    if (max7456RasterIsActive() || !osdGraphicsConfig()->enabled) {
        return;
    }
    rasterBootSplashDurationUs = splashDurationUs;
    rasterBootSplashPending = true;
    rasterBootSplashAttempts = 0u;
}

void max7456RasterPollBootSplash(void)
{
    if (!rasterBootSplashPending) {
        return;
    }
    if (max7456RasterIsActive() || !osdGraphicsConfig()->enabled) {
        rasterBootSplashPending = false;
        return;
    }
    if (!max7456ReadyForRaster() || spiIsBusy(&max7456Device)) {
        return;
    }
    if (rasterBootSplashAttempts >= 50u) {
        rasterBootSplashPending = false;
        return;
    }
    rasterBootSplashAttempts++;
    rasterBootSplashEndUs = micros() + rasterBootSplashDurationUs;
    rasterBootSplashActive = true;
    rasterBootLogoDrawn = false;
    rasterBootLogoSlice = 0u;
    if (rasterFontVerified) {
        rasterBootAutoStartPending = false;
        if (rasterRequest(false)) {
            rasterBootSplashPending = false;
        } else {
            rasterBootSplashActive = false;
        }
    } else {
        rasterBootAutoStartPending = true;
        if (rasterRequest(true)) {
            rasterBootSplashPending = false;
        } else {
            rasterBootAutoStartPending = false;
            rasterBootSplashActive = false;
        }
    }
}

// ============================================================================
// Hybrid Hardware-Font Overlay & Cooperative Retained-Layer Renderer
// ============================================================================
void max7456RasterPublishTextFrame(bool suppressWidgets, bool bootSplash)
{
    rasterSuppressWidgets = suppressWidgets;
    if (rasterBootSplashActive && !bootSplash) {
        rasterBootSplashActive = false;
        rasterBootLogoDrawn = false;
        rasterBootLogoSlice = 0u;
#if RASTER_USE_BASE_LAYER
        rasterBaseValid = false;
#endif
        rasterLastAnimField = rasterFields - RASTER_ANIM_DIV;
    } else if (bootSplash && max7456RasterIsActive()) {
        rasterBootSplashActive = true;
    }
    if (phase == RASTER_RUNNING && !rasterTextPending) {
        rasterTextCopyRequested = true;
    }
}

static bool rasterHybridTextNeedsTick(void)
{
    if (!rasterPllLocked || rasterTextPending) {
        return false;
    }
    return rasterTextState == RASTER_TEXT_COPY
        || rasterTextCopyRequested
        || (rasterBootSplashActive && !rasterTextPrimed);
}

static void rasterHybridTextStep(void)
{
    if (rasterTextState == RASTER_TEXT_IDLE) {
        rasterTextCopyRow = 0u;
        rasterTextState = RASTER_TEXT_COPY;
    }

    const uint8_t *src = max7456GetForegroundBuffer();
    const uint8_t rows = rasterIsPal ? 16u : 13u;
    const uint8_t end = MIN(rows, rasterTextCopyRow + 8u);
    uint8_t (*dstLayer)[RASTER_FB_COLS] = rasterTextLayers[rasterTextFront ^ 1u];
    for (uint8_t r = rasterTextCopyRow; r < end; r++) {
        uint8_t *dstRow = dstLayer[r];
        const uint8_t *srcRow = &src[r * RASTER_FB_COLS];
        for (uint8_t c = 0; c < RASTER_FB_COLS; c++) {
            const uint8_t ch = srcRow[c];
            const bool isBlank = (ch == 0x00u || ch == 0x20u);
            const bool isRasterSlot = (ch >= RASTER_GLYPH_BASE && ch < (RASTER_ALPHA_BASE + RASTER_ALPHA_COUNT));
            dstRow[c] = (isBlank || isRasterSlot || ch == 0xFFu) ? 0x00u : ch;
        }
    }
    if (end < rows) {
        rasterTextCopyRow = end;
        return;
    }
    if (rasterBootSplashActive) {
        const uint8_t labelRow = (uint8_t)((rows / 2u) - 1u);
        static const char rasterLabel[] = "RASTER GRAPHICS";
        const uint8_t labelLen = (uint8_t)(sizeof(rasterLabel) - 1u);
        const uint8_t col0 = (uint8_t)((RASTER_FB_COLS - labelLen) / 2u);
        for (uint8_t i = 0u; i < labelLen; i++) {
            dstLayer[labelRow][col0 + i] = (uint8_t)rasterLabel[i];
        }
    }
    rasterTextCopyRow = 0u;
    rasterTextCopyRequested = false;
    __DMB();
    rasterTextPending = true;
    rasterTextPrimed = true;
    rasterTextState = RASTER_TEXT_IDLE;
}

static RASTER_HOT_OPT inline bool rasterRowsEqual30(const uint8_t *a, const uint8_t *b)
{
    for (unsigned i = 0; i < 28u; i += 4u) {
        uint32_t wa, wb;
        memcpy(&wa, a + i, 4u);
        memcpy(&wb, b + i, 4u);
        if (wa != wb) {
            return false;
        }
    }
    uint16_t ta, tb;
    memcpy(&ta, a + 28u, 2u);
    memcpy(&tb, b + 28u, 2u);
    return ta == tb;
}

static RASTER_HOT_OPT void rasterBuildRepeatWord(unsigned back, unsigned word, unsigned height)
{
    const unsigned start = word * 32u;
    const unsigned end = MIN(start + 32u, height);
    const uint8_t (*rows)[RASTER_FB_COLS] = rasterImages[back];
    uint32_t mask = 0;
    unsigned sub = start % 18u;
    for (unsigned y = start; y < end; y++) {
        if (sub && rasterRowsEqual30(rows[y], rows[y - 1u])) {
            mask |= 1u << (y - start);
        }
        if (++sub == 18u) {
            sub = 0u;
        }
    }
    rasterRepeatMap[back][word] = mask;
}

static bool rasterGraphicsDue(void)
{
    if (!rasterPllLocked || rasterReady) {
        return false;
    }
    if (rasterBootSplashActive && rasterBootLogoDrawn) {
        return cmp32(micros(), rasterBootSplashEndUs) >= 0;
    }
    return rasterGfxSlice || (rasterFields - rasterLastAnimField) >= RASTER_ANIM_DIV;
}

static bool rasterGraphicsExpired(void)
{
    if (rasterBootSplashActive && rasterBootLogoDrawn) {
        return false;
    }
    return rasterPllLocked && !rasterReady && (rasterFields - rasterLastAnimField) >= RASTER_ANIM_DIV + 30u;
}

bool max7456RasterBoostPriority(void)
{
    return phase == RASTER_RUNNING && rasterPllLocked && !rasterReady
        && !(rasterBootSplashActive && rasterBootLogoDrawn) && rasterGraphicsDue();
}

static uint8_t rasterPeekNextKey(void)
{
    if (phase != RASTER_RUNNING) {
        return 0u;
    }
    const bool gfxDue = rasterGraphicsDue();
    if (rasterHybridTextNeedsTick() && (!gfxDue || rasterGraphicsSteps >= 4u || rasterTextState == RASTER_TEXT_COPY)) {
        return (rasterTextState == RASTER_TEXT_COPY) ? 25u : 24u;
    }
    if (gfxDue) {
        const uint16_t h = rasterIsPal ? MAX7456_RASTER_PAL_HEIGHT : MAX7456_RASTER_NTSC_HEIGHT;
        const uint8_t clearSlices = (uint8_t)((h + 119u) / 120u);
        if (rasterGfxSlice == 0u) {
            return 23u;
        }
        if (rasterGfxSlice <= clearSlices) {
            return 1u;
        }
        if (rasterGfxSlice > clearSlices + 1u) {
            return rasterTagToKey(42u);
        }
        if (rasterBootSplashActive) {
            return rasterTagToKey(41u);
        }
        const uint8_t nextTag = osdGraphicsPeekNextSliceTagLayer(
            rasterGfxItemCursor, &rasterGfxTel, rasterGfxFrameIndex, rasterGfxOverloaded, false,
#if RASTER_USE_BASE_LAYER
            rasterBaseBuilding ? OSD_GFX_LAYER_SLOW : OSD_GFX_LAYER_FAST
#else
            OSD_GFX_LAYER_ALL
#endif
        );
        return rasterTagToKey(nextTag ? nextTag : 41u);
    }
    return 23u;
}

bool max7456RasterNeedsTick(void)
{
    if (phase != RASTER_RUNNING) {
        if (phase == RASTER_OFF || phase == RASTER_FAILED) {
            return false;
        }
        if (phase == RASTER_DRAIN || phase == RASTER_RESTORE) {
            return true;
        }
        const uint16_t needUs = rasterSlicePredictUs(0u);
        return schedulerHasGyroBudget((needUs > 55u) ? 55u : needUs);
    }
    if (cancel || rasterFault || rasterStalled() || !osdGraphicsConfig()->enabled || rasterGraphicsExpired()) {
        return true;
    }
    if (!rasterGraphicsDue() && !rasterHybridTextNeedsTick()) {
        return false;
    }
    return rasterGraphicsWindow(rasterSlicePredictUs(rasterPeekNextKey()));
}

static RASTER_BULK_OPT void rasterFastFill32(uint8_t *dst, uint32_t wordVal, size_t bytes)
{
    size_t i = 0;
    for (; i + 16u <= bytes; i += 16u) {
        memcpy(dst + i, &wordVal, 4u);
        memcpy(dst + i + 4u, &wordVal, 4u);
        memcpy(dst + i + 8u, &wordVal, 4u);
        memcpy(dst + i + 12u, &wordVal, 4u);
    }
    for (; i + 4u <= bytes; i += 4u) {
        memcpy(dst + i, &wordVal, 4u);
    }
    for (; i < bytes; i++) {
        dst[i] = (uint8_t)wordVal;
    }
}

#if RASTER_USE_BASE_LAYER
static RASTER_BULK_OPT void rasterFastCopy32(uint8_t *dst, const uint8_t *src, size_t bytes)
{
    size_t i = 0;
    for (; i + 16u <= bytes; i += 16u) {
        uint32_t w0, w1, w2, w3;
        memcpy(&w0, src + i, 4u);
        memcpy(&w1, src + i + 4u, 4u);
        memcpy(&w2, src + i + 8u, 4u);
        memcpy(&w3, src + i + 12u, 4u);
        memcpy(dst + i, &w0, 4u);
        memcpy(dst + i + 4u, &w1, 4u);
        memcpy(dst + i + 8u, &w2, 4u);
        memcpy(dst + i + 12u, &w3, 4u);
    }
    for (; i + 4u <= bytes; i += 4u) {
        uint32_t w;
        memcpy(&w, src + i, 4u);
        memcpy(dst + i, &w, 4u);
    }
    for (; i < bytes; i++) {
        dst[i] = src[i];
    }
}
#endif

static void rasterAnimateStep(void)
{
    if (!rasterPllLocked || rasterReady) {
        return;
    }
    const uint16_t h = rasterIsPal ? MAX7456_RASTER_PAL_HEIGHT : MAX7456_RASTER_NTSC_HEIGHT;
    const uint8_t clearSlices = (uint8_t)((h + 119u) / 120u);
    if (rasterGfxSlice == 0u) {
        if (rasterBootSplashActive && cmp32(micros(), rasterBootSplashEndUs) >= 0) {
            rasterBootSplashActive = false;
            rasterBootLogoDrawn = false;
            rasterBootLogoSlice = 0u;
            resumeRefreshAt = 0;
            rasterTextPrimed = false;
#if RASTER_USE_BASE_LAYER
            rasterBaseValid = false;
#endif
            rasterLastAnimField = rasterFields - RASTER_ANIM_DIV;
        }
        if (rasterBootSplashActive) {
            if (rasterBootLogoDrawn || (rasterFields - rasterLastAnimField) < RASTER_ANIM_DIV) {
                return;
            }
            rasterCurSliceTag = 40u;
#if RASTER_USE_BASE_LAYER
            rasterBaseBuilding = false;
#endif
            uint8_t (*targetBuf)[RASTER_FB_COLS] = rasterImages[rasterFront ^ 1u];
            if (rasterGfxFrameIndex == 0u) {
                max7456RasterCanvasInit(&rasterCanvasCtx, targetBuf, h, rasterIsPal);
                max7456RasterCanvasBind(&rasterCanvas, &rasterCanvasCtx);
            } else {
                max7456RasterCanvasSetBuffer(&rasterCanvasCtx, targetBuf);
                displayCanvasResetDrawingState(&rasterCanvas);
            }
            displayCanvasBeginFrame(&rasterCanvas);
            rasterBootLogoSlice = 0u;
            rasterGfxSlice = 1u;
            return;
        }
        if ((rasterFields - rasterLastAnimField) < RASTER_ANIM_DIV) {
            return;
        }
        rasterCurSliceTag = 40u;
        __DMB();
        const uint32_t clipsNow = rasterBudgetClips;
        rasterGfxOverloaded = (clipsNow != rasterGfxLastClips);
        rasterGfxLastClips = clipsNow;
        osdGraphicsCaptureTelemetry(&rasterGfxTel);
#if RASTER_USE_BASE_LAYER
        const uint32_t alarmBits = (rasterGfxTel.batteryWarning ? 1u : 0u)
            | (rasterGfxTel.batteryCritical ? 2u : 0u)
            | (rasterGfxTel.linkQualityWarning ? 4u : 0u);
        const uint32_t cfgHash = osdGraphicsConfigHash()
            ^ (alarmBits << 24)
            ^ (rasterGfxOverloaded ? 0x40000000u : 0u);
        const bool refreshBase = !rasterSuppressWidgets && (!rasterBaseValid || (cfgHash != rasterBaseHash) || ((rasterGfxFrameIndex & 3u) == 0u));
        if (refreshBase) {
            rasterBaseHash = cfgHash;
            rasterBaseBuilding = true;
        } else {
            rasterBaseBuilding = false;
        }
        uint8_t (*targetBuf)[RASTER_FB_COLS] = rasterBaseBuilding ? rasterBaseLayer : rasterImages[rasterFront ^ 1u];
#else
        uint8_t (*targetBuf)[RASTER_FB_COLS] = rasterImages[rasterFront ^ 1u];
#endif
        if (rasterGfxFrameIndex == 0u) {
            max7456RasterCanvasInit(&rasterCanvasCtx, targetBuf, h, rasterIsPal);
            max7456RasterCanvasBind(&rasterCanvas, &rasterCanvasCtx);
        } else {
            max7456RasterCanvasSetBuffer(&rasterCanvasCtx, targetBuf);
            displayCanvasResetDrawingState(&rasterCanvas);
        }
        displayCanvasBeginFrame(&rasterCanvas);
        rasterGfxItemCursor = 0u;
        rasterGfxSlice = 1u;
        return;
    }
    if (rasterGfxSlice <= clearSlices) {
        rasterCurSliceTag = rasterGfxSlice;
        const uint16_t y0 = (uint16_t)((rasterGfxSlice - 1u) * 120u);
        const uint16_t rows = (y0 + 120u <= h) ? 120u : (uint16_t)(h - y0);
        uint8_t *dstBytes = rasterCanvasCtx.fb[y0];
        const size_t totalBytes = (size_t)rows * MAX7456_RASTER_FB_COLS;
#if RASTER_USE_BASE_LAYER
        if (rasterBaseBuilding || rasterBootSplashActive || rasterSuppressWidgets) {
            rasterFastFill32(dstBytes, 0x55555555u, totalBytes);
        } else {
            rasterFastCopy32(dstBytes, rasterBaseLayer[y0], totalBytes);
        }
#else
        rasterFastFill32(dstBytes, 0x55555555u, totalBytes);
#endif
        rasterGfxSlice++;
        return;
    }
    if (rasterGfxSlice == clearSlices + 1u) {
        rasterCurSliceTag = 41u;
        if (rasterSuppressWidgets && !rasterBootSplashActive) {
            displayCanvasCommitFrame(&rasterCanvas);
            rasterGfxSlice++;
            return;
        }
        if (rasterBootSplashActive) {
            const uint16_t rows = (uint16_t)(h / 18u);
            const uint16_t yBase = (uint16_t)(((rows / 2u) - 5u) * 18u);
            const uint8_t col0 = (uint8_t)((RASTER_FB_COLS - OSD_GFX_BOOT_LOGO_COLS) / 2u);
            const uint8_t r0 = (uint8_t)(rasterBootLogoSlice * 18u);
            const uint8_t back = rasterFront ^ 1u;
            for (uint8_t r = r0; r < (uint8_t)(r0 + 18u) && r < OSD_GFX_BOOT_LOGO_ROWS; r++) {
                const uint8_t *srcRow = osdGraphicsGetStockBootLogoRow(r);
                if (srcRow) {
                    memcpy(&rasterImages[back][yBase + r][col0], srcRow, OSD_GFX_BOOT_LOGO_COLS);
                }
            }
            rasterBootLogoSlice++;
            if (rasterBootLogoSlice >= OSD_GFX_BOOT_LOGO_SLICES) {
                displayCanvasCommitFrame(&rasterCanvas);
                rasterGfxSlice++;
            }
            return;
        }
#if RASTER_USE_BASE_LAYER
        const osdGfxLayer_e layer = rasterBaseBuilding ? OSD_GFX_LAYER_SLOW : OSD_GFX_LAYER_FAST;
        if (osdGraphicsRenderActiveSliceLayer(&rasterCanvas, &rasterGfxTel, &rasterGfxItemCursor, rasterGfxFrameIndex, rasterGfxOverloaded, false, layer, &rasterCurSliceTag)) {
            if (rasterBaseBuilding) {
                rasterBaseValid = true;
                rasterBaseBuilding = false;
                max7456RasterCanvasSetBuffer(&rasterCanvasCtx, rasterImages[rasterFront ^ 1u]);
                displayCanvasResetDrawingState(&rasterCanvas);
                rasterGfxItemCursor = 0u;
                rasterGfxSlice = 1u;
            } else {
                displayCanvasCommitFrame(&rasterCanvas);
                rasterGfxSlice++;
            }
        }
#else
        if (osdGraphicsRenderActiveSliceLayer(&rasterCanvas, &rasterGfxTel, &rasterGfxItemCursor, rasterGfxFrameIndex, rasterGfxOverloaded, false, OSD_GFX_LAYER_ALL, &rasterCurSliceTag)) {
            displayCanvasCommitFrame(&rasterCanvas);
            rasterGfxSlice++;
        }
#endif
        return;
    }
    rasterCurSliceTag = 42u;
    const uint8_t back = rasterFront ^ 1u;
    const unsigned w0 = (rasterGfxSlice - clearSlices - 2u) * 2u;
    rasterBuildRepeatWord(back, w0, h);
    if ((w0 + 1u) * 32u < h) {
        rasterBuildRepeatWord(back, w0 + 1u, h);
    }
    rasterGfxSlice++;
    if ((w0 + 2u) * 32u >= h) {
        if (rasterBootSplashActive && rasterTextPrimed) {
            rasterBootLogoDrawn = true;
        }
        rasterGfxFrameIndex++;
        rasterGfxSlice = 0u;
        rasterGfxItemCursor = 0u;
        __DMB();
        rasterReady = true;
    }
}

void max7456RasterMainTick(void)
{
    const IO_t csn = max7456Device.busType_u.spi.csnPin;
    if (!osdGraphicsConfig()->enabled) {
        cancel = true;
    }
    if (phase == RASTER_RUNNING && !rasterFault && rasterStalled()) {
        rasterTrip(RASTER_STALL);
    }
    if (phase == RASTER_RUNNING && !rasterFault && rasterGraphicsExpired()) {
        rasterTrip(RASTER_BUDGET);
    }
    if (phase == RASTER_RUNNING && (cancel || rasterFault)) {
        rasterBeginStop();
        return;
    }

    const uint32_t start = DWT->CYCCNT;
    const uint32_t isrStart0 = (uint32_t)rasterIsrCyclesSum;
    const uint8_t curKey = rasterPeekNextKey();
    const bool frameStart = (phase == RASTER_RUNNING && curKey == 23u && rasterPllLocked && !rasterReady
        && !(rasterBootSplashActive && rasterBootLogoDrawn)
        && (rasterFields - rasterLastAnimField) >= RASTER_ANIM_DIV);
    if (!frameStart) {
        schedulerIgnoreTaskExecRate();
    }
    const uint16_t curNeedUs = rasterSlicePredictUs(curKey);
    const timeDelta_t schedEstUs = schedulerGetNextStateTime();
    const bool winOpen = (phase == RASTER_RUNNING) ? rasterGraphicsWindow(curNeedUs)
        : schedulerHasGyroBudget((curNeedUs > 55u) ? 55u : curNeedUs);
    const bool estShort = (phase == RASTER_RUNNING) && winOpen && schedEstUs < (timeDelta_t)curNeedUs && rasterSyncRetries < 2u;
    if (estShort) {
        rasterSyncRetries++;
    }
    if (!winOpen || estShort) {
        schedulerIgnoreTaskExecTime();
        schedulerIgnoreTaskExecRate();
        schedulerSetNextStateTime(curNeedUs);
        rasterDeferrals++;
        return;
    }
    rasterSyncRetries = 0u;
    rasterCurSliceTag = 0u;
    if (phase >= RASTER_FONT_BEGIN && phase <= RASTER_FONT_READ) {
        rasterFontStep(csn);
    } else if (phase == RASTER_RUNNING) {
        if (curKey == 24u || curKey == 25u) {
            rasterCurSliceTag = curKey == 25u ? 52u : 50u;
            rasterHybridTextStep();
            rasterGraphicsSteps = 0;
        } else {
            rasterAnimateStep();
            if (rasterGraphicsSteps < 4u) {
                rasterGraphicsSteps++;
            }
        }
    } else if (phase == RASTER_DRAIN || phase == RASTER_RESTORE) {
        rasterStopStep(csn);
    } else if (cancel || rasterFault) {
        if (phase <= RASTER_SAVE) {
            rasterFinish();
        } else {
            phase = RASTER_RESTORE;
            step = 0;
        }
    } else {
        rasterStartStep(csn);
    }
    if (rasterIoFailed) {
        rasterFault = RASTER_IO;
        rasterFontVerified = false;
        rasterFinish();
    }
    const uint32_t wallCyc0 = DWT->CYCCNT - start;
    const uint32_t isrCyc0 = (uint32_t)rasterIsrCyclesSum - isrStart0;
    const uint32_t cpuMhz = rasterCpuClkMhz ? rasterCpuClkMhz : 1u;
    uint32_t wallUs = (wallCyc0 + cpuMhz - 1u) / cpuMhz;
    uint32_t pureUs = (wallCyc0 > isrCyc0) ? ((wallCyc0 - isrCyc0 + cpuMhz - 1u) / cpuMhz) : 0u;
    uint8_t execKey = rasterTagToKey(rasterCurSliceTag);
    if (wallUs > rasterRenderUsMax) {
        rasterRenderUsMax = wallUs;
        rasterRenderMaxTag = rasterCurSliceTag;
    }
    rasterSliceUpdateDur(execKey, pureUs);
    rasterSlices++;

    // Cooperative multi-slice batching within already-reserved gyro/DMA headroom.
    if (phase == RASTER_RUNNING && curKey != 24u && curKey != 25u) {
        for (unsigned batch = 1u; batch < 6u; batch++) {
            if (rasterReady || rasterIoFailed || rasterGfxSlice == 0u) {
                break;
            }
            const uint32_t cycNow = DWT->CYCCNT;
            if (cycNow == start) {
                break;
            }
            const uint8_t nextKey = rasterPeekNextKey();
            if (nextKey == 23u || nextKey == 24u || nextKey == 25u) {
                break;
            }
            const uint16_t nextEst = (nextKey < RASTER_SLICE_KEYS) ? (uint16_t)(rasterSliceDurFrac[nextKey] >> RASTER_SLICE_SHIFT) : 20u;
            const uint32_t totalUs = (cycNow - start + cpuMhz - 1u) / cpuMhz;
            const uint32_t batchCapUs = (schedEstUs > 8) ? MIN((uint32_t)(schedEstUs - 8), 56u) : 0u;
            if (totalUs + (uint32_t)nextEst > batchCapUs || !rasterGraphicsWindow((uint16_t)(nextEst + 12u))) {
                break;
            }
            const uint32_t sliceStart = cycNow;
            const uint32_t isrStart = (uint32_t)rasterIsrCyclesSum;
            rasterCurSliceTag = 0u;
            rasterAnimateStep();
            if (rasterGraphicsSteps < 4u) {
                rasterGraphicsSteps++;
            }
            if (rasterIoFailed) {
                rasterFault = RASTER_IO;
                rasterFontVerified = false;
                rasterFinish();
                break;
            }
            const uint32_t wallCyc = DWT->CYCCNT - sliceStart;
            const uint32_t isrCyc = (uint32_t)rasterIsrCyclesSum - isrStart;
            wallUs = (wallCyc + cpuMhz - 1u) / cpuMhz;
            pureUs = (wallCyc > isrCyc) ? ((wallCyc - isrCyc + cpuMhz - 1u) / cpuMhz) : 0u;
            execKey = rasterTagToKey(rasterCurSliceTag);
            if (wallUs > rasterRenderUsMax) {
                rasterRenderUsMax = wallUs;
                rasterRenderMaxTag = rasterCurSliceTag;
            }
            rasterSliceUpdateDur(execKey, pureUs);
            rasterSlices++;
        }
    }

    const uint8_t postKey = rasterPeekNextKey();
    uint16_t postBudget = rasterSlicePredictUs(postKey);
    if (phase == RASTER_RUNNING && !rasterReady && rasterGfxSlice > 0u
        && postKey != 24u && postKey != 25u && postBudget < 64u) {
        postBudget = 64u;
    }
    schedulerSetNextStateTime(postBudget);
}

static bool rasterRequest(bool verify)
{
    if (!rasterAvailable() || (!verify && !rasterReserve())) {
        return false;
    }
    rasterHoldOsd = true;
    rasterRenderUsMax = rasterSlices = rasterDeferrals = 0;
    rasterRenderMaxTag = 0;
    rasterSyncRetries = 0;
    rasterSliceInitDurations();
    cancel = false;
    rasterFault = RASTER_OK;
    rasterIoFailed = false;
    rasterSpiSaveRegs(rasterHw.spi);
    (void)rasterSpiBegin8(rasterHw.spi);
    if (rasterIoFailed) {
        rasterSpiRestoreRegs(rasterHw.spi);
        if (!verify) {
            rasterRestoreResources();
        }
        rasterHoldOsd = false;
        rasterFault = RASTER_IO;
        return false;
    }
    if (verify) {
        rasterFontVerified = false;
        phase = RASTER_FONT_BEGIN;
        return true;
    }

    rasterIsPal = max7456GetRowsCount() == 16;
    rasterFront = 0;
    rasterReady = false;
    rasterLastParity = 2;
    rasterGfxFrameIndex = 0;
    rasterRepeatNextY = -1;
    memset(rasterRepeatMap, 0, sizeof(rasterRepeatMap));
    rasterGfxLastClips = 0;
    rasterGfxSlice = 0;
    rasterGfxItemCursor = 0;
    rasterGfxOverloaded = false;
#if RASTER_USE_BASE_LAYER
    rasterBaseValid = false;
    rasterBaseBuilding = false;
    rasterBaseHash = 0;
#endif
    rasterTextState = RASTER_TEXT_IDLE;
    rasterTextPrimed = false;
    rasterTextCopyRequested = true;
    rasterSuppressWidgets = false;
    rasterTextCopyRow = 0;
    rasterTextFront = 0u;
    rasterTextPending = false;
    rasterGraphicsSteps = 0;
    memset(rasterTextLayers, 0, sizeof(rasterTextLayers));
    rasterFb = rasterImages[0];
    step = 0;
    phase = RASTER_PREPARE;
    return true;
}

#endif // ENABLE_MAX7456_RASTER
