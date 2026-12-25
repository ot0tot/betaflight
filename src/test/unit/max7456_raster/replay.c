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

// Hosted peripheral replay for the AT7456E raster engine.
#include "mock.h"
#include "raster.inc"

static void until(rasterPhase_e target)
{
    for (int i = 0; i < 10000 && phase != target; i++) {
        now += 100;
        if (max7456RasterNeedsTick()) {
            max7456RasterMainTick();
        }
    }
    assert(phase == target);
}

static void start(bool isPal)
{
    pal = isPal;
    mockGfxCfg.enabled = 1u;
    chip[0] = isPal ? 0x48 : 0x08;
    chip[0x20] = isPal ? 1 : 2;
    rasterFontVerified = true;
    assert(rasterRequest(false));
    until(RASTER_RUNNING);
}

static void stop(void)
{
    cancel = true;
    until(RASTER_OFF);
    assert(!max7456RasterIsActive());
    for (int t = 1; t <= 8; t++) {
        assert(!timReserved[t]);
    }
    assert(!dmaGetOwner(DMA1_ST1_HANDLER)->owner);
    assert(!enabled[1] && enabled[3] && priority[1] == 7);
    assert(descriptors[1].userParam == 321 && !descriptors[1].irqHandlerCallback);
    assert(dmaGetOwner(DMA1_ST3_HANDLER)->owner == OWNER_SPI_SDI);
    assert(spiRegs[1].CR1 == 0x44 && spiRegs[1].CR2 == 3 && timRegs[6].ARR == 1234);
    assert(dmaRegs[3].M0AR == 42 && dmaRegs[1].M0AR == 43);
    assert(chip[0] == (pal ? 0x48 : 8) && chip[1] == 0x13 && chip[12] == 0x1b);
    for (int i = 0; i < 16; i++) {
        assert(chip[16 + i] == i);
    }
}

static void fontAndGuards(void)
{
    busy = true; assert(!rasterAvailable()); busy = false;
    devices = 2; assert(!rasterAvailable()); devices = 1;
    assert(rasterAvailable());

    // Reserve prefers pinless TIM6 + DMA1_ST1 + reused SPI2_RX (DMA1_ST3).
    assert(rasterReserve());
    assert(rasterHw.tim == TIM6 && rasterHw.txDmaId == DMA1_ST1_HANDLER && rasterHw.rxDmaId == DMA1_ST3_HANDLER);
    rasterRestoreResources();

    // Busy SPI2_RX stream falls back to timer-paced RX; rejects when DMA1 is exhausted.
    dmaGetOwner(DMA1_ST3_HANDLER)->index = 3;
    assert(rasterReserve());
    assert(rasterHw.rxTimerCc != 0u);
    rasterRestoreResources();
    for (int i = 0; i < 8; i++) dmaRegs[i].CR = 1;
    assert(!rasterReserve());
    for (int i = 0; i < 8; i++) dmaRegs[i].CR = 0;
    dmaGetOwner(DMA1_ST3_HANDLER)->index = SPI_DEV_TO_CFG(SPIDEV_2);
    dmaRegs[3].CR = 1;
    assert(rasterReserve());
    assert(rasterHw.rxTimerCc != 0u);
    rasterRestoreResources();
    dmaRegs[3].CR = 0;
    assert(!dmaGetOwner(DMA1_ST1_HANDLER)->owner);

    // Invalid font stops after first mismatch without writing NVM or starting DMA.
    assert(rasterAvailable());
    badFont = true;
    assert(rasterRequest(true));
    until(RASTER_OFF);
    assert(!rasterFontVerified && nvmReads == 1 && chip[0] == 8);

    // Valid 65-glyph read-only verification succeeds with 0 NVM writes.
    badFont = false;
    assert(rasterRequest(true));
    until(RASTER_OFF);
    assert(rasterFontVerified && nvmReads == 66 && chip[0] == 8);

    // Source mismatch cleanly aborts and restores resources.
    assert(rasterRequest(false));
    chip[0x20] = 1;
    until(RASTER_OFF);
    assert(rasterFault == RASTER_SOURCE && !timReserved[6]);
    stop();

    // Font invalidation synchronously quiesces active raster before returning.
    start(false);
    max7456RasterInvalidateFont();
    assert(!rasterFontVerified && phase == RASTER_OFF && !max7456RasterIsActive());
    for (int t = 1; t <= 8; t++) {
        assert(!timReserved[t]);
    }
    assert(!dmaGetOwner(DMA1_ST1_HANDLER)->owner);
    assert(spiRegs[1].CR1 == 0x44 && spiRegs[1].CR2 == 3 && timRegs[6].ARR == 1234);
}

static void routeSelectionFallback(void)
{
    // 1. Default SPI2 picks pinless TIM6 + DMA1_ST1 (68 slots @ 21 MHz SPI2).
    mockBus.busType_u.spi.instance = SPI2;
    mockBus.dmaRx = &descriptors[3];
    mockBus.dmaTx = &descriptors[4];
    mockClocks.PCLK1_Frequency = 42000000u;
    mockClocks.PCLK2_Frequency = 84000000u;
    mockTimClkHz = 84000000u;
    SystemCoreClock = 168000000u;
    assert(rasterAvailable());
    assert(rasterSlotsPerLine == 68u);
    assert(rasterReserve());
    assert(rasterHw.tim == TIM6 && rasterHw.txDmaId == DMA1_ST1_HANDLER && rasterHw.rxDmaId == DMA1_ST3_HANDLER);
    rasterRestoreResources();

    // 2. When TIM6 is busy, automatically falls back to pinless TIM7 + DMA1_ST2.
    timRegs[6].CR1 = 1u;
    assert(rasterAvailable());
    assert(rasterReserve());
    assert(rasterHw.tim == TIM7 && rasterHw.txDmaId == DMA1_ST2_HANDLER && rasterHw.rxDmaId == DMA1_ST3_HANDLER);
    rasterRestoreResources();
    timRegs[6].CR1 = 0u;

    // 3. When TIM6 and TIM7 are both busy, falls back to TIM2.
    timReserved[6] = true;
    timReserved[7] = true;
    assert(rasterAvailable());
    assert(rasterReserve());
    assert(rasterHw.tim == TIM2 && rasterHw.txDmaId == DMA1_ST1_HANDLER);
    rasterRestoreResources();
    timReserved[6] = false;
    timReserved[7] = false;

    // 4. Switching to SPI3 selects DMA1_ST0 RX + pinless TIM6 TX.
    mockBus.busType_u.spi.instance = SPI3;
    descriptors[0].resourceOwner = (resourceOwner_t){ OWNER_SPI_SDI, SPI_DEV_TO_CFG(SPIDEV_3) };
    mockBus.dmaRx = &descriptors[0];
    assert(rasterAvailable());
    assert(rasterReserve());
    assert(rasterHw.spi == SPI3 && rasterHw.tim == TIM6 && rasterHw.rxDmaId == DMA1_ST0_HANDLER && rasterHw.txDmaId == DMA1_ST1_HANDLER);
    rasterRestoreResources();
    descriptors[0].resourceOwner = (resourceOwner_t){ 0, 0 };

    // 5. Slow SPI clock (e.g. STM32F411 @ 96 MHz, PCLK1 = 48 MHz -> /4 = 12 MHz fast SPI)
    //    dynamically scales slotsPerLine down from 68 and still renders cleanly.
    mockBus.busType_u.spi.instance = SPI2;
    mockBus.dmaRx = &descriptors[3];
    mockClocks.PCLK1_Frequency = 48000000u;
    mockClocks.PCLK2_Frequency = 96000000u;
    mockTimClkHz = 96000000u;
    SystemCoreClock = 96000000u;
    assert(rasterAvailable());
    assert(rasterHw.spiClkFastHz == 12000000u);
    assert(rasterSlotsPerLine == 42u);
    assert(rasterReserve());
    rasterRestoreResources();

    // 6. Timer-paced RX DMA fallback when SPI2_RX (DMA1_ST3) is owned by a motor
    //    (e.g. per-channel timer DShot on TIM4_CH2) and TIM2/3/4 are busy.
    mockClocks.PCLK1_Frequency = 42000000u;
    mockClocks.PCLK2_Frequency = 84000000u;
    mockTimClkHz = 84000000u;
    SystemCoreClock = 168000000u;
    descriptors[3].resourceOwner = (resourceOwner_t){ OWNER_MOTOR, 3 };
    timReserved[2] = true;
    timReserved[3] = true;
    timReserved[4] = true;
    timRegs[5].CCR1 = 0x1234u;
    timRegs[5].CCER = 0u;
    timRegs[5].CCMR1 = 0u;
    assert(rasterAvailable());
    assert(rasterReserve());
    assert(rasterHw.tim == TIM5 && rasterHw.txDmaId == DMA1_ST6_HANDLER
        && rasterHw.rxDmaId == DMA1_ST2_HANDLER && rasterHw.rxTimerCc == 1u);
    assert(saved.txAllocated && saved.rxAllocated);
    rasterSpiSaveRegs(SPI2);
    rasterStartStreams(0);
    assert(timRegs[5].CNT == rasterNomArr);
    assert(timRegs[5].CCR1 == MAX((uint32_t)(rasterNomArr / 4u), 4u));
    assert(timRegs[5].DIER == (TIM_DIER_UDE | TIM_DIER_CC1DE));
    assert(timRegs[5].CCER == 0u);
    assert(!(spiRegs[1].CR2 & SPI_CR2_RXDMAEN));
    // Verify 1-word startup pipeline offset on isr==1 (rxBuf[0] == 0x0000) does not trip RASTER_SOURCE.
    pal = false;
    rasterIsPal = false;
    rasterStartStat = 0x9Au;
    rasterFault = RASTER_OK;
    rasterRxBuf[0] = 0x0000u;
    rasterRxBuf[1] = 0x009Au;
    rasterRxBuf[rasterSlotsPerLine] = 0x009Au;
    dmaFlags[rasterHw.txDesc->irqN] = rasterDmaFlagBit(rasterHw.txDesc, DMA_IT_HTIF);
    ((DMA_Stream_TypeDef *)rasterHw.txDesc->ref)->NDTR = 135u;
    ((DMA_Stream_TypeDef *)rasterHw.rxDesc->ref)->NDTR = 136u;
    ((DMA_Stream_TypeDef *)rasterHw.txDesc->ref)->CR |= DMA_SxCR_EN;
    ((DMA_Stream_TypeDef *)rasterHw.rxDesc->ref)->CR |= DMA_SxCR_EN;
    rasterDmaTxIrq(NULL);
    assert(rasterFault == RASTER_OK && rasterIsrCount == 1u && rasterExpectedHalf == 1u);
    ((DMA_Stream_TypeDef *)rasterHw.txDesc->ref)->CR &= ~DMA_SxCR_EN;
    ((DMA_Stream_TypeDef *)rasterHw.rxDesc->ref)->CR &= ~DMA_SxCR_EN;
    rasterDmaActive = false;
    phase = RASTER_OFF;
    timRegs[5].DIER = 0u;
    timRegs[5].CR1 = 0u;
    rasterSpiRestoreRegs(SPI2);
    rasterRestoreResources();
    assert(timRegs[5].CCR1 == 0x1234u);
    assert(rasterHw.rxTimerCc == 0u);
    assert(!timReserved[5]);
    assert(!dmaGetOwner(DMA1_ST6_HANDLER)->owner && !dmaGetOwner(DMA1_ST2_HANDLER)->owner);
    assert(dmaGetOwner(DMA1_ST3_HANDLER)->owner == OWNER_MOTOR);

    // 7. Timer-paced RX DMA can reuse SPI2_TX (DMA1_ST4) via TIM5_CH2 when DMA1_ST2 is busy.
    descriptors[2].resourceOwner = (resourceOwner_t){ OWNER_MOTOR, 1 };
    descriptors[4].resourceOwner = (resourceOwner_t){ OWNER_SPI_SDO, SPI_DEV_TO_CFG(SPIDEV_2) };
    assert(rasterReserve());
    assert(rasterHw.tim == TIM5 && rasterHw.txDmaId == DMA1_ST6_HANDLER
        && rasterHw.rxDmaId == DMA1_ST4_HANDLER && rasterHw.rxTimerCc == 2u);
    assert(saved.txAllocated && !saved.rxAllocated);
    rasterRestoreResources();
    assert(dmaGetOwner(DMA1_ST4_HANDLER)->owner == OWNER_SPI_SDO);
    assert(!dmaGetOwner(DMA1_ST6_HANDLER)->owner);
    descriptors[2].resourceOwner = (resourceOwner_t){ 0, 0 };
    descriptors[4].resourceOwner = (resourceOwner_t){ 0, 0 };
    descriptors[3].resourceOwner = (resourceOwner_t){ OWNER_SPI_SDI, SPI_DEV_TO_CFG(SPIDEV_2) };
    timReserved[2] = false;
    timReserved[3] = false;
    timReserved[4] = false;
    assert(rasterAvailable());
}

static void line(bool hs, bool low)
{
    rasterTrackLine(hs, hs, low, 0, pal ? 1 : 2);
}

static void field(void)
{
    const int period = pal ? 312 : 262;
    for (int i = 1; i <= period; i++) {
        line(true, i >= period - 3 && i < period);
    }
}

static void acquire(void)
{
    field();
    assert(!rasterPllLocked);
    field();
    assert(rasterPllLocked);
}

static void syncTests(bool isPal)
{
    for (int odd = 0; odd <= 1; odd++) {
        start(isPal);
        acquire();
        if (odd) { line(false, false); line(true, false); }
        for (int i = 0; i < 32; i++) line(false, false);
        assert(rasterFault == RASTER_HSYNC && !rasterPllLocked);
        until(RASTER_OFF);
        stop();
    }
    start(isPal);
    for (int i = 0; i < 1000 && !rasterFault; i++) {
        line(true, false);
        assert(!rasterPllLocked);
    }
    assert(rasterFault == RASTER_VSYNC);
    stop();

    start(isPal);
    acquire();
    for (int i = 0; i < 4; i++) line(false, false);
    assert(!rasterPllLocked && rasterSentRow[0][0] == 0xffff);
    acquire();
    rasterTrackLine(true, true, false, 0, pal ? 2 : 1);
    assert(rasterFault == RASTER_SOURCE);
    stop();

    start(isPal);
    dmaFlags[rasterHw.txDesc->irqN] = rasterDmaFlagBit(rasterHw.txDesc, DMA_IT_HTIF | DMA_IT_TCIF);
    rasterDmaTxIrq(NULL);
    assert(rasterFault == RASTER_DMA && !rasterHw.tim->DIER);
    stop();

    start(isPal);
    dmaFlags[rasterHw.txDesc->irqN] = rasterDmaFlagBit(rasterHw.txDesc, DMA_IT_HTIF);
    ((DMA_Stream_TypeDef *)rasterHw.txDesc->ref)->NDTR = 136;
    ((DMA_Stream_TypeDef *)rasterHw.rxDesc->ref)->NDTR = 142;
    rasterDmaTxIrq(NULL);
    assert(rasterFault == RASTER_DMA && !rasterHw.tim->DIER);
    stop();

    // Exact expected HTIF on a stream with non-zero flagsShift (DMA1_ST1 shift=6) succeeds and clears only HTIF.
    start(isPal);
    rasterRxBuf[0] = isPal ? 1u : 2u;
    rasterRxBuf[rasterSlotsPerLine] = isPal ? 1u : 2u;
    dmaFlags[rasterHw.txDesc->irqN] = rasterDmaFlagBit(rasterHw.txDesc, DMA_IT_HTIF);
    ((DMA_Stream_TypeDef *)rasterHw.txDesc->ref)->NDTR = 136;
    ((DMA_Stream_TypeDef *)rasterHw.rxDesc->ref)->NDTR = 136;
    rasterDmaTxIrq(NULL);
    assert(rasterFault == RASTER_OK && dmaFlags[rasterHw.txDesc->irqN] == 0u && rasterExpectedHalf == 1u);
    stop();

    start(isPal);
    spiRegs[1].SR = SPI_SR_OVR;
    rasterDmaTxIrq(NULL);
    assert(rasterFault == RASTER_DMA && !rasterHw.tim->DIER);
    spiRegs[1].SR = 0;
    stop();

    // Disabling osd_gfx_enabled shuts down cleanly and restores stock OSD.
    start(isPal);
    mockGfxCfg.enabled = 0u;
    until(RASTER_OFF);
    assert(!max7456RasterIsActive() && !timReserved[6]);
    mockGfxCfg.enabled = 1u;

    // Stall watchdog fires when DMA IRQ stops advancing.
    start(isPal);
    now += 3000;
    assert(max7456RasterNeedsTick());
    until(RASTER_OFF);
    assert(rasterFault == RASTER_STALL);
    stop();
}

static void drainTimeoutRecoveryAndStopSync(void)
{
    // Synchronous stop quiesces live DMA/timer before any font NVM write.
    start(false);
    assert(max7456RasterIsRunning());
    assert(max7456RasterStopSync());
    assert(phase == RASTER_OFF && !max7456RasterIsActive() && !timReserved[6]);
    assert(!dmaGetOwner(DMA1_ST1_HANDLER)->owner);

    // Temporary SPI_SR_BSY drain timeout must NOT release live DMA or wedge OSD.
    start(false);
    const unsigned repaintsBefore = repaints;
    cancel = true;
    until(RASTER_DRAIN);
    spiRegs[1].SR |= SPI_SR_BSY;
    for (int i = 0; i < 30; i++) {
        now += 100;
        assert(max7456RasterNeedsTick());
        max7456RasterMainTick();
    }
    assert(phase == RASTER_DRAIN);
    assert(max7456RasterIsActive());
    assert(timReserved[6]);
    assert(dmaGetOwner(DMA1_ST1_HANDLER)->owner == OWNER_OSD);
    assert(rasterFault == RASTER_IO);

    // Once SPI clears, bounded recovery finishes and requests stock repaint.
    spiRegs[1].SR &= (uint16_t)~SPI_SR_BSY;
    for (int i = 0; i < 1000 && phase != RASTER_OFF; i++) {
        now += 100;
        if (max7456RasterNeedsTick()) {
            max7456RasterMainTick();
        }
    }
    assert(phase == RASTER_OFF);
    assert(!max7456RasterIsActive());
    assert(!timReserved[6]);
    assert(!dmaGetOwner(DMA1_ST1_HANDLER)->owner);
    assert(repaints == repaintsBefore + 1u);
}

static void bootSplashAndHybridFrames(bool isPal)
{
    pal = isPal;
    mockGfxCfg.enabled = 1u;
    chip[0] = isPal ? 0x48 : 0x08;
    chip[0x20] = isPal ? 1 : 2;
    rasterFontVerified = false;
    badFont = false;
    max7456RasterStartBootSplash(2000000);
    max7456RasterPollBootSplash();
    assert(max7456RasterIsBootSplashActive());
    // Auto-chains from read-only font verification straight into RASTER_RUNNING.
    until(RASTER_RUNNING);
    acquire();

    // Draw boot splash logo once and confirm RASTER GRAPHICS label is placed.
    for (int i = 0; i < 64 && !rasterBootLogoDrawn; i++) {
        dwt.CYCCNT += 1680;
        now += 100;
        rasterLastIrqUs = now;
        if (max7456RasterNeedsTick()) {
            max7456RasterMainTick();
        }
    }
    assert(rasterBootLogoDrawn);
    const uint8_t labelRow = (uint8_t)(((isPal ? 16 : 13) / 2) - 1);
    assert(rasterTextLayers[rasterTextFront ^ (rasterTextPending ? 1u : 0u)][labelRow][7] == 'R');

    // Expire boot splash while keeping DMA line-pair heartbeats active.
    const unsigned period = isPal ? 312u : 262u;
    const int baseLine = isPal ? 16 : 12;
    uint32_t framesStart = rasterAnimFrames;
    rasterBootSplashEndUs = now;
    max7456RasterPublishTextFrame(false, false);
    for (int f = 0; f < 6; f++) {
        for (unsigned i = 0; i < period / 2u; i++) {
            const int l0 = (int)(i * 2u) - baseLine;
            rasterEncodeLine(rasterTxBuf, l0);
            rasterEncodeLine(&rasterTxBuf[rasterSlotsPerLine], l0 + 1);
            dwt.CYCCNT += 16800;
            now += 128;
            rasterLastIrqUs = now;
            for (int t = 0; t < 4; t++) {
                if (max7456RasterNeedsTick()) {
                    max7456RasterMainTick();
                }
            }
        }
        field();
    }
    assert(phase == RASTER_RUNNING);
    assert(rasterFault == RASTER_OK);
    assert(!rasterBootSplashActive);
    assert(rasterBudgetClips == 0);
    assert(rasterAnimFrames >= framesStart + 5u);
    // Live widget painted non-transparent pixels onto the front buffer.
    assert(rasterImages[rasterFront][0][0] == 0xaa);

    // Suppressing widgets (e.g. CMS/BOXOSD/stats) clears the graphics layer cleanly.
    max7456RasterPublishTextFrame(true, false);
    for (int f = 0; f < 2; f++) {
        for (unsigned i = 0; i < period / 2u; i++) {
            dwt.CYCCNT += 16800;
            now += 128;
            rasterLastIrqUs = now;
            for (int t = 0; t < 4; t++) {
                if (max7456RasterNeedsTick()) {
                    max7456RasterMainTick();
                }
            }
        }
        field();
    }
    assert(rasterImages[rasterFront][0][0] == 0x55);
    stop();
}

int main(void)
{
    mockInitDescriptors();
    spiRegs[1].CR1 = 0x44;
    spiRegs[1].CR2 = 3;
    timRegs[6].ARR = 1234;
    dmaRegs[3].M0AR = 42;
    dmaRegs[1].M0AR = 43;
    enabled[1] = false;
    enabled[3] = true;
    priority[1] = 7;
    descriptors[1].userParam = 321;
    descriptors[1].irqHandlerCallback = NULL;
    descriptors[3].resourceOwner = (resourceOwner_t){ OWNER_SPI_SDI, SPI_DEV_TO_CFG(SPIDEV_2) };
    chip[0] = 0x08;
    chip[1] = 0x13;
    chip[12] = 0x1b;
    for (int i = 0; i < 16; i++) chip[16 + i] = (uint8_t)i;

    fontAndGuards();
    routeSelectionFallback();
    syncTests(false);
    syncTests(true);
    drainTimeoutRecoveryAndStopSync();
    bootSplashAndHybridFrames(false);
    bootSplashAndHybridFrames(true);
    puts("max7456_raster replay PASS");
    return 0;
}
