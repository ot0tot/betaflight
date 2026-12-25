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

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern "C" {

    #include "platform.h"

    #include "common/maths.h"
    #include "drivers/display.h"
    #include "drivers/display_canvas.h"
    #include "drivers/max7456_raster_canvas.h"
    #include "drivers/time.h"
    #include "fc/gps_lap_timer.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/position.h"
    #include "io/gps.h"
    #include "osd/osd.h"
    #include "osd/osd_graphics.h"
    #include "pg/osd_graphics.h"
    #include "pg/pg_ids.h"
    #include "rx/rx.h"
    #include "sensors/battery.h"
    #include "sensors/sensors.h"

    static uint8_t testBatteryPct = 80;
    static uint16_t testCellVoltageCv = 385;
    static int32_t testMahDrawn = 450;
    static batteryProfile_t testProfile;
    static uint16_t testGpsStamp;
    static timeMs_t testNowMs;
    static uint32_t testGateCm;
    static int32_t testCurrent;
    static bool testGpsHealthy;
    static bool testLapReset;
    static batteryState_e testBatteryState = BATTERY_OK;
    static uint16_t testLqPct = 95;
    static int testThrottlePct = 42;
    static bool testBlink = false;
    static uint32_t testSensorsMask = SENSOR_ACC;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static uint8_t testFb[MAX7456_RASTER_PAL_HEIGHT][MAX7456_RASTER_FB_COLS];

static int countNonTransparentPixels(const max7456RasterCanvas_t *ctx)
{
    int count = 0;
    for (int y = 0; y < (int)ctx->height; y++) {
        for (int x = 0; x < (int)MAX7456_RASTER_FB_WIDTH; x++) {
            if (max7456RasterCanvasGetPixel(ctx, x, y) != DISPLAY_CANVAS_COLOR_TRANSPARENT) {
                count++;
            }
        }
    }
    return count;
}

static int countNonTransparentInRect(const max7456RasterCanvas_t *ctx, int x0, int y0, int w, int h)
{
    int count = 0;
    for (int y = y0; y < y0 + h; y++) {
        for (int x = x0; x < x0 + w; x++) {
            if (max7456RasterCanvasGetPixel(ctx, x, y) != DISPLAY_CANVAS_COLOR_TRANSPARENT) {
                count++;
            }
        }
    }
    return count;
}

class OsdGraphicsTest : public ::testing::Test {
protected:
    max7456RasterCanvas_t rasterCtx;
    displayCanvas_t canvas;
    osdGraphicsConfig_t cfg;
    osdGraphicsTelemetry_t tel;

    void SetUp() override
    {
        memset(testFb, 0x55, sizeof(testFb));
        max7456RasterCanvasInit(&rasterCtx, testFb, MAX7456_RASTER_NTSC_HEIGHT, false);
        max7456RasterCanvasBind(&canvas, &rasterCtx);

        memset(&cfg, 0, sizeof(cfg));
        cfg.enabled = 1;
        cfg.crosshair_style = OSD_GFX_CROSSHAIR_OPEN_RETICLE;
        cfg.ahi_style = OSD_GFX_AHI_MINIMAL_WINGS;
        cfg.ahi_camera_uptilt = 0;
        cfg.ahi_fov_deg = 90;
        cfg.battery_style = OSD_GFX_BATTERY_PERIPHERAL_BAR;
        cfg.lq_style = OSD_GFX_LQ_PERIPHERAL_BAR;
        cfg.throttle_style = OSD_GFX_THROTTLE_VERTICAL_BAR;
        cfg.home_arrow_style = OSD_GFX_HOME_ARROW_VECTOR;
        cfg.compass_style = OSD_GFX_COMPASS_TAPE;
        cfg.radar_style = OSD_GFX_RADAR_HEADING_UP;
        cfg.sticks_style = OSD_GFX_STICKS_BOX_TRAIL;
        cfg.framing_style = OSD_GFX_FRAMING_THIRDS;
        cfg.lap_delta_style = OSD_GFX_LAP_DELTA_SIGNED_BAR;

        memset(&tel, 0, sizeof(tel));
        tel.hasAttitude = true;
        tel.batteryPercent = 75;
        tel.cellVoltageCv = 385;
        tel.batteryCapMah = 1500;
        tel.mahPerKm = 380;
        tel.linkQualityPct = 98;
        tel.linkQualityAlarmPct = 80;
        tel.throttlePct = 40;
        tel.throttlePeakPct = 65;
        tel.hasGpsHome = true;
        tel.homeDirectionDeg = 45.0f;
        tel.homeDistanceM = 250;
        tel.radarTrailCount = 3;
        tel.radarTrail[0] = { 50, 50 };
        tel.radarTrail[1] = { 120, 90 };
        tel.radarTrail[2] = { 180, 150 };
        tel.leftStick = { -20, 40 };
        tel.rightStick = { 60, -35 };
        tel.stickTrailCount = 2;
        tel.leftStickTrail[0] = { -10, 20 };
        tel.leftStickTrail[1] = { -20, 40 };
        tel.rightStickTrail[0] = { 30, -15 };
        tel.rightStickTrail[1] = { 60, -35 };
        tel.hasLapDelta = true;
        tel.lapDeltaMs = -1250;
        tel.ahMaxPitchDeg = 45;
        tel.ahMaxRollDeg = 90;

        *osdGraphicsConfigMutable() = cfg;
        memset(osdElementConfigMutable(), 0, sizeof(osdElementConfig_t));
        osdConfigMutable()->ahMaxPitch = 45;
        osdConfigMutable()->ahMaxRoll = 90;
        osdConfigMutable()->ahInvert = 0;
        osdConfigMutable()->link_quality_alarm = 70;
        osdConfigMutable()->overlay_radio_mode = 2;
        memset(rcData, 0, sizeof(rcData));
        testBatteryPct = 80;
        testCellVoltageCv = 385;
        testBatteryState = BATTERY_OK;
        testLqPct = 95;
        testThrottlePct = 42;
        testBlink = false;
        stateFlags = 0;
        armingFlags = 0;
        testProfile.batteryCapacity = 2000;
        currentBatteryProfile = &testProfile;
        batteryConfigMutable()->currentMeterSource = CURRENT_METER_ADC;
        testCurrent = 720;
        testMahDrawn = 0;
        testGpsHealthy = true;
        testNowMs = 0;
        GPS_distanceFlownInCm = 0;
        GPS_distanceToHomeCm = 0;
        testLapReset = false;
        gpsLapTimerConfigMutable()->gateToleranceM = 9;
        gpsLapTimerConfigMutable()->minimumLapTimeSeconds = 10;
        gpsLapTimerInit();
        osdGraphicsTelemetry_t reset;
        osdGraphicsCaptureTelemetry(&reset);
        attitude.values.roll = 0;
        attitude.values.pitch = 0;
        attitude.values.yaw = 0;
        GPS_directionToHome = 0;
        GPS_distanceToHome = 0;
    }
};

// Minimal mock canvas vtable without extended hooks (simulates legacy FrSky OSD backend)
static displayCanvasColor_e legacyLastStrokeColor;
static int legacyLineSegments;

static void legacySetStrokeColor(displayCanvas_t *c, displayCanvasColor_e color)
{
    UNUSED(c);
    legacyLastStrokeColor = color;
}

static void legacyMoveTo(displayCanvas_t *c, int x, int y)
{
    UNUSED(c);
    UNUSED(x);
    UNUSED(y);
}

static void legacyLineTo(displayCanvas_t *c, int x, int y)
{
    UNUSED(c);
    UNUSED(x);
    UNUSED(y);
    legacyLineSegments++;
}

TEST_F(OsdGraphicsTest, LegacyCanvasFallbacksWorkSafely)
{
    displayCanvasVTable_t legacyVTable = {};
    legacyVTable.setStrokeColor = legacySetStrokeColor;
    legacyVTable.moveToPoint = legacyMoveTo;
    legacyVTable.strokeLineToPoint = legacyLineTo;

    displayCanvas_t legacyCanvas;
    memset(&legacyCanvas, 0, sizeof(legacyCanvas));
    legacyCanvas.vTable = &legacyVTable;
    legacyCanvas.width = 360;
    legacyCanvas.height = 288;

    displayCanvasCapabilities_t caps;
    EXPECT_TRUE(displayCanvasGetCapabilities(&legacyCanvas, &caps));
    EXPECT_EQ(360u, caps.width);
    EXPECT_EQ(288u, caps.height);
    EXPECT_EQ(360u, caps.subpixelWidth);
    EXPECT_EQ(4u, caps.grayLevels);
    EXPECT_TRUE((caps.flags & DISPLAY_CANVAS_CAP_PIXELS) != 0);

    // Gray quantization fallback
    displayCanvasSetGrayLevel(&legacyCanvas, 20);
    EXPECT_EQ(DISPLAY_CANVAS_COLOR_BLACK, legacyLastStrokeColor);
    displayCanvasSetGrayLevel(&legacyCanvas, 128);
    EXPECT_EQ(DISPLAY_CANVAS_COLOR_GRAY, legacyLastStrokeColor);
    displayCanvasSetGrayLevel(&legacyCanvas, 230);
    EXPECT_EQ(DISPLAY_CANVAS_COLOR_WHITE, legacyLastStrokeColor);

    // Software strokeArc polyline fallback
    legacyLineSegments = 0;
    displayCanvasStrokeArc(&legacyCanvas, 180, 144, 40, 40, -135, 135);
    EXPECT_GT(legacyLineSegments, 10);

    // NULL-safe optional hooks
    displayCanvasSetAlpha(&legacyCanvas, 128);
    displayCanvasBeginFrame(&legacyCanvas);
    displayCanvasCommitFrame(&legacyCanvas);
}

TEST_F(OsdGraphicsTest, RasterCanvasCapabilitiesAndClipping)
{
    displayCanvasCapabilities_t caps;
    EXPECT_TRUE(displayCanvasGetCapabilities(&canvas, &caps));
    EXPECT_EQ(120u, caps.width);
    EXPECT_EQ(234u, caps.height);
    EXPECT_EQ(360u, caps.subpixelWidth);
    EXPECT_EQ(17u, caps.grayLevels);
    EXPECT_EQ(3u, caps.alphaLevels);
    EXPECT_EQ(60u, caps.maxFps);
    EXPECT_TRUE((caps.flags & DISPLAY_CANVAS_CAP_ALPHA) != 0);
    EXPECT_TRUE((caps.flags & DISPLAY_CANVAS_CAP_SUBPIXEL_X) != 0);

    // Clip to [20..30) x [40..50) and draw outside
    displayCanvasContextPush(&canvas);
    displayCanvasClipToRect(&canvas, 20, 40, 10, 10);
    displayCanvasSetFillColor(&canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasFillRect(&canvas, 0, 0, 120, 234);
    displayCanvasContextPop(&canvas);

    EXPECT_EQ(100, countNonTransparentPixels(&rasterCtx));
    EXPECT_EQ(DISPLAY_CANVAS_COLOR_WHITE, max7456RasterCanvasGetPixel(&rasterCtx, 25, 45));
    EXPECT_EQ(DISPLAY_CANVAS_COLOR_TRANSPARENT, max7456RasterCanvasGetPixel(&rasterCtx, 19, 45));
    EXPECT_EQ(DISPLAY_CANVAS_COLOR_TRANSPARENT, max7456RasterCanvasGetPixel(&rasterCtx, 30, 45));
}

TEST_F(OsdGraphicsTest, RasterCanvasMicroAlphaAndCtm)
{
    // 33% dark alpha should write native 0xEE smoked glass code into aligned bytes
    displayCanvasSetFillColor(&canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetAlpha(&canvas, 80);
    displayCanvasFillRect(&canvas, 8, 10, 16, 4);
    EXPECT_EQ(MAX7456_RASTER_CODE_ALPHA_33_SMOKED, testFb[10][2]);
    EXPECT_EQ(MAX7456_RASTER_CODE_ALPHA_33_SMOKED, testFb[10][5]);

    // CTM translate + 90 deg rotation maps (10, 0) -> (60, 110)
    max7456RasterCanvasClear(&rasterCtx);
    displayCanvasResetDrawingState(&canvas);
    displayCanvasCtmTranslate(&canvas, 60.0f, 100.0f);
    displayCanvasCtmRotate(&canvas, M_PIf * 0.5f);
    displayCanvasSetPixel(&canvas, 10, 0, DISPLAY_CANVAS_COLOR_WHITE);
    EXPECT_EQ(DISPLAY_CANVAS_COLOR_WHITE, max7456RasterCanvasGetPixel(&rasterCtx, 60, 110));
}

TEST_F(OsdGraphicsTest, PrioritySchedulerAndOverloadBackoff)
{
    // Critical runs every frame even when overloaded
    for (uint32_t f = 0; f < 24; f++) {
        EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_CRITICAL, f, false));
        EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_CRITICAL, f, true));
    }

    // High runs every frame normally, every 2nd frame when overloaded
    EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_HIGH, 1, false));
    EXPECT_FALSE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_HIGH, 1, true));
    EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_HIGH, 2, true));

    // Normal runs every 4th normally, every 8th when overloaded
    EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_NORMAL, 4, false));
    EXPECT_FALSE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_NORMAL, 4, true));
    EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_NORMAL, 8, true));

    // Low runs every 12th normally, every 24th when overloaded
    EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_LOW, 12, false));
    EXPECT_FALSE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_LOW, 12, true));
    EXPECT_TRUE(osdGraphicsShouldUpdate(DISPLAY_CANVAS_PRIORITY_LOW, 24, true));

    // Warning escalates battery and LQ to CRITICAL
    tel.batteryWarning = false;
    EXPECT_EQ(DISPLAY_CANVAS_PRIORITY_NORMAL, osdGraphicsElementPriority(OSD_MAIN_BATT_USAGE, &tel));
    tel.batteryWarning = true;
    EXPECT_EQ(DISPLAY_CANVAS_PRIORITY_CRITICAL, osdGraphicsElementPriority(OSD_MAIN_BATT_USAGE, &tel));

    tel.linkQualityWarning = false;
    EXPECT_EQ(DISPLAY_CANVAS_PRIORITY_NORMAL, osdGraphicsElementPriority(OSD_LINK_QUALITY, &tel));
    tel.linkQualityWarning = true;
    EXPECT_EQ(DISPLAY_CANVAS_PRIORITY_CRITICAL, osdGraphicsElementPriority(OSD_LINK_QUALITY, &tel));
}

TEST_F(OsdGraphicsTest, CameraAwareArtificialHorizonUptiltShift)
{
    // Level frame with 0 deg uptilt -> 0 deg compensated pitch
    EXPECT_NEAR(0.0f, osdGraphicsComputeCameraPitchDeg(0.0f, 0, false, 45), 0.01f);
    // Level frame with 30 deg camera uptilt -> horizon sits 30 deg below screen center
    EXPECT_NEAR(-30.0f, osdGraphicsComputeCameraPitchDeg(0.0f, 30, false, 45), 0.01f);
    // Nose pitched down 30 deg with 30 deg uptilt -> camera looks level at horizon (0 deg)
    EXPECT_NEAR(0.0f, osdGraphicsComputeCameraPitchDeg(30.0f, 30, false, 45), 0.01f);
    // Respects maxPitch clamp
    EXPECT_NEAR(-45.0f, osdGraphicsComputeCameraPitchDeg(-30.0f, 30, false, 45), 0.01f);

    // Render full horizon at 0 deg uptilt (should land near center y=117)
    cfg.ahi_style = OSD_GFX_AHI_FULL_LINE;
    cfg.ahi_camera_uptilt = 0;
    tel.pitchDeg = 0.0f;
    tel.rollDeg = 0.0f;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_ARTIFICIAL_HORIZON, 14, 6, &tel));
    const int centerBand0 = countNonTransparentInRect(&rasterCtx, 40, 114, 40, 7);
    EXPECT_GT(centerBand0, 20);

    // Render with 20 deg uptilt (horizon shifts downward below center)
    max7456RasterCanvasClear(&rasterCtx);
    cfg.ahi_camera_uptilt = 20;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_ARTIFICIAL_HORIZON, 14, 6, &tel));
    const int centerBand20 = countNonTransparentInRect(&rasterCtx, 40, 114, 40, 7);
    const int lowerBand20 = countNonTransparentInRect(&rasterCtx, 40, 150, 40, 35);
    EXPECT_EQ(0, centerBand20);
    EXPECT_GT(lowerBand20, 20);
}

TEST_F(OsdGraphicsTest, EverydayGraphicalElementsRenderAndFallback)
{
    // Disabled config falls back to character OSD
    cfg.enabled = 0;
    EXPECT_FALSE(osdGraphicsRenderElement(&canvas, &cfg, OSD_CROSSHAIRS, 14, 6, &tel));
    EXPECT_EQ(0, countNonTransparentPixels(&rasterCtx));
    cfg.enabled = 1;

    // Crosshair (all 4 styles)
    for (int s = OSD_GFX_CROSSHAIR_DOT; s < OSD_GFX_CROSSHAIR_COUNT; s++) {
        max7456RasterCanvasClear(&rasterCtx);
        cfg.crosshair_style = (uint8_t)s;
        EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_CROSSHAIRS, 14, 6, &tel));
        EXPECT_GT(countNonTransparentPixels(&rasterCtx), 5);
    }

    // Battery (peripheral bar, horizontal bar, center arc)
    for (int s = OSD_GFX_BATTERY_PERIPHERAL_BAR; s < OSD_GFX_BATTERY_COUNT; s++) {
        max7456RasterCanvasClear(&rasterCtx);
        cfg.battery_style = (uint8_t)s;
        EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_MAIN_BATT_USAGE, 2, 11, &tel));
        EXPECT_GT(countNonTransparentPixels(&rasterCtx), 20);
    }

    // Peripheral LQ strip (right edge)
    max7456RasterCanvasClear(&rasterCtx);
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_LINK_QUALITY, 24, 11, &tel));
    EXPECT_GT(countNonTransparentInRect(&rasterCtx, 110, 40, 10, 150), 20);

    // Throttle vertical gauge
    max7456RasterCanvasClear(&rasterCtx);
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_THROTTLE_POS, 24, 8, &tel));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 20);

    // Shaded ground AHI + pitch ladder
    max7456RasterCanvasClear(&rasterCtx);
    cfg.ahi_style = OSD_GFX_AHI_SHADED_GROUND;
    tel.rollDeg = 15.0f;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_ARTIFICIAL_HORIZON, 14, 6, &tel));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 200);

    // Smooth rotating home pointer & scrolling compass tape
    max7456RasterCanvasClear(&rasterCtx);
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_HOME_DIR, 14, 2, &tel));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 10);

    max7456RasterCanvasClear(&rasterCtx);
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_COMPASS_BAR, 10, 1, &tel));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 20);

    // Unhandled element returns false for character fallback
    EXPECT_FALSE(osdGraphicsRenderElement(&canvas, &cfg, OSD_CRAFT_NAME, 10, 12, &tel));
}

TEST_F(OsdGraphicsTest, ActiveFrameOverloadShedsLowPriority)
{
    // Enable crosshair (LOW) and battery (NORMAL, escalated to CRITICAL on warning)
    osdElementConfigMutable()->item_pos[OSD_CROSSHAIRS] = OSD_POS(14, 6) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_USAGE] = OSD_POS(2, 11) | OSD_PROFILE_1_FLAG;
    testBatteryState = BATTERY_CRITICAL;

    // Double-buffered overloaded frame sheds LOW (crosshair) while preserving CRITICAL (battery)
    max7456RasterCanvasClear(&rasterCtx);
    osdGraphicsRenderActiveFrame(&canvas, 1, true, false);
    EXPECT_EQ(0, countNonTransparentInRect(&rasterCtx, 50, 105, 20, 24));
    EXPECT_GT(countNonTransparentInRect(&rasterCtx, 0, 40, 10, 150), 20);
}

TEST_F(OsdGraphicsTest, SlicedRadarKeepsNavigationUnderLoad)
{
    osdElementConfigMutable()->item_pos[OSD_HOME_DIST] = OSD_POS(15, 5) | OSD_PROFILE_1_FLAG;
    ASSERT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_HOME_DIST, 15, 5, &tel));
    uint8_t reference[sizeof(testFb)];
    memcpy(reference, testFb, sizeof(reference));

    for (int pass = 0; pass < 3; pass++) {
        const bool overloaded = pass == 1;
        max7456RasterCanvasClear(&rasterCtx);
        uint8_t cursor = 0;
        unsigned steps = 0;
        bool done = false;
        while (!done) {
            ASSERT_LT(steps, 5u);
            uint8_t tag = 0;
            const uint8_t predicted = osdGraphicsPeekNextSliceTag(cursor, &tel, pass, overloaded, false);
            done = osdGraphicsRenderActiveSlice(&canvas, &tel, &cursor, pass, overloaded, false, &tag);
            EXPECT_EQ(predicted, tag);
            if (tag) steps++;
        }
        if (overloaded) {
            EXPECT_EQ(3u, steps);
            EXPECT_GT(countNonTransparentInRect(&rasterCtx, 71, 90, 9, 80), 5);
        } else {
            EXPECT_EQ(4u, steps);
            EXPECT_EQ(0, memcmp(reference, testFb, sizeof(reference)));
        }
    }
    tel.hasGpsHome = false;
    EXPECT_EQ(0, osdGraphicsPeekNextSliceTag(0, &tel, 1, true, false));
}

TEST_F(OsdGraphicsTest, ShadedHorizonBatchesMatchingRows)
{
    osdGraphicsConfigMutable()->ahi_style = OSD_GFX_AHI_SHADED_GROUND;
    osdElementConfigMutable()->item_pos[OSD_ARTIFICIAL_HORIZON] = OSD_POS(14, 6) | OSD_PROFILE_1_FLAG;
    static unsigned calls, rows;
    static displayCanvasVTable_t original;
    original = *canvas.vTable;
    displayCanvasVTable_t counted = original;
    counted.fillRect = [](displayCanvas_t *c, int x, int y, int w, int h) {
        calls++;
        rows += h;
        original.fillRect(c, x, y, w, h);
    };
    canvas.vTable = &counted;
    for (int roll : {-90, -30, 30, 90}) {
        calls = rows = 0;
        tel.rollDeg = roll;
        uint8_t cursor = 0;
        max7456RasterCanvasClear(&rasterCtx);
        for (int i = 0; i < 4; i++) {
            uint8_t tag = 0;
            ASSERT_FALSE(osdGraphicsRenderActiveSlice(&canvas, &tel, &cursor, 1, false, false, &tag));
            EXPECT_EQ(i + 10, tag);
        }
        EXPECT_GT(rows, 50u);
        EXPECT_LT(calls, rows);
        if (abs(roll) == 90) {
            EXPECT_EQ(4u, calls);
            EXPECT_EQ(131u, rows);
        }
    }
}

TEST_F(OsdGraphicsTest, ReturnEstimateUsesChargeOverTravelInsteadOfDistanceHome)
{
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    armingFlags = ARMED;
    testBatteryPct = 70;
    testMahDrawn = 580;
    GPS_distanceToHome = 1000;
    testNowMs = UINT32_MAX - 5000;
    ++testGpsStamp;
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_EQ(0u, tel.mahPerKm);

    // Fly across the home bearing for 100 m, using 20 mAh.
    for (int i = 1; i <= 10; i++) {
        testNowMs += 1000;
        ++testGpsStamp;
        GPS_distanceFlownInCm += 1000;
        testMahDrawn += 2;
        osdGraphicsCaptureTelemetry(&tel);
        EXPECT_EQ(i < 10 ? 0 : 200, tel.mahPerKm);
    }
    auto margin = [this]() {
        return osdGraphicsComputeReturnMarginPct(tel.batteryPercent, tel.homeDistanceM,
            tel.mahPerKm, tel.batteryCapMah, OSD_GFX_RETURN_RESERVE_PCT);
    };
    EXPECT_EQ(45, margin());
    GPS_distanceToHome = 4000;
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_EQ(200u, tel.mahPerKm);
    EXPECT_EQ(15, margin());

    // An inbound leg uses a different amount of charge per km.
    for (int i = 0; i < 10; i++) {
        testNowMs += 1000;
        ++testGpsStamp;
        GPS_distanceFlownInCm += 1000;
        GPS_distanceToHome -= 10;
        ++testMahDrawn;
        osdGraphicsCaptureTelemetry(&tel);
    }
    EXPECT_EQ(100u, tel.mahPerKm);
    EXPECT_EQ(35, margin());
    testNowMs += 3000;
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_EQ(0u, tel.mahPerKm);
    EXPECT_EQ(OSD_GFX_RETURN_MARGIN_INVALID, margin());
}

TEST_F(OsdGraphicsTest, ReturnEstimateDropsInvalidAndResetSamples)
{
    for (int reason = 0; reason < 10; reason++) {
        stateFlags = GPS_FIX | GPS_FIX_HOME;
        armingFlags = ARMED;
        testProfile.batteryCapacity = 2000;
        currentBatteryProfile = &testProfile;
        batteryConfigMutable()->currentMeterSource = CURRENT_METER_ADC;
        testGpsHealthy = true;
        testCurrent = 720;
        GPS_distanceToHome = 500;
        GPS_distanceFlownInCm = 0;
        testMahDrawn = 200;
        ++testGpsStamp;
        osdGraphicsCaptureTelemetry(&tel);
        EXPECT_EQ(0u, tel.mahPerKm);
        for (int i = 0; i < 10; i++) {
            testNowMs += 1000;
            ++testGpsStamp;
            GPS_distanceFlownInCm += 1000;
            testMahDrawn += 2;
            osdGraphicsCaptureTelemetry(&tel);
        }
        ASSERT_EQ(200u, tel.mahPerKm);
        switch (reason) {
        case 0: stateFlags = GPS_FIX_HOME; break;
        case 1: stateFlags = GPS_FIX; break;
        case 2: armingFlags = 0; break;
        case 3: testCurrent = 0; break;
        case 4: batteryConfigMutable()->currentMeterSource = CURRENT_METER_VIRTUAL; break;
        case 5: testMahDrawn = 0; break;
        case 6: GPS_distanceFlownInCm = 0; break;
        case 7: testGpsHealthy = false; break;
        case 8: currentBatteryProfile = nullptr; break;
        case 9: testProfile.batteryCapacity = 0; break;
        }
        osdConfigMutable()->cap_alarm = 1500;
        ++testGpsStamp;
        osdGraphicsCaptureTelemetry(&tel);
        EXPECT_EQ(0u, tel.mahPerKm) << reason;
        if (reason >= 8) EXPECT_EQ(0u, tel.batteryCapMah);
    }
    cfg.battery_style = OSD_GFX_BATTERY_RETURN_MARGIN;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_MAIN_BATT_USAGE, 2, 5, &tel));
    EXPECT_GT(countNonTransparentInRect(&rasterCtx, 8, 90, 30, 7), 0);
    EXPECT_EQ(0, countNonTransparentInRect(&rasterCtx, 8, 99, 30, 5));
}

TEST_F(OsdGraphicsTest, HomeFallbackDoesNotChangeTelemetry)
{
    displayPort_t port = {};
    osdGraphicsSetDeferredRender(true);
    EXPECT_FALSE(osdGraphicsIsItemHandled(&port, OSD_HOME_DIST));
    EXPECT_FALSE(osdGraphicsIsItemHandled(&port, OSD_HOME_DIR));
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_FALSE(osdGraphicsRenderElement(&canvas, &cfg, OSD_HOME_DIR, 14, 2, &tel));
    EXPECT_FALSE(osdGraphicsIsItemHandled(&port, OSD_HOME_DIR));
    EXPECT_TRUE(osdGraphicsIsItemHandled(&port, OSD_HOME_DIST));
    GPS_distanceToHome = 250;
    GPS_distanceToHomeCm = 25000;
    testThrottlePct = 100;
    osdGraphicsCaptureTelemetry(&tel);
    testThrottlePct = 0;
    EXPECT_TRUE(osdGraphicsIsItemHandled(&port, OSD_HOME_DIR));
    EXPECT_TRUE(osdGraphicsIsItemHandled(&port, OSD_HOME_DIST));
    EXPECT_FALSE(osdGraphicsIsItemHandled(&port, OSD_GPS_LAP_TIME_PREVIOUS));
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_EQ(99, tel.throttlePeakPct);
    EXPECT_EQ(2, tel.radarTrailCount);
    stateFlags = GPS_FIX_HOME;
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_FALSE(tel.hasGpsHome);
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_HOME_DIR, &tel));
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_EQ(1, tel.radarTrailCount);
    GPS_distanceToHomeCm = 6553700;
    GPS_distanceToHome = 1;
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_FALSE(tel.hasGpsHome);
    osdGraphicsSetDeferredRender(false);
}

TEST_F(OsdGraphicsTest, LapDeltaUsesBestBeforeGateCrossing)
{
    auto cross = [](uint32_t time) {
        gpsSol.time = time;
        testGateCm = 100;
        gpsLapTimerNewGpsData();
        testGateCm = 1000;
        gpsSol.time += 500;
        gpsLapTimerNewGpsData();
    };
    cross(1000);
    cross(61000);
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_FALSE(tel.hasLapDelta);
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_GPS_LAP_TIME_PREVIOUS, &tel));
    cross(119000);
    osdGraphicsCaptureTelemetry(&tel);
    ASSERT_TRUE(tel.hasLapDelta);
    EXPECT_EQ(-2000, tel.lapDeltaMs);
    EXPECT_EQ(58000u, gpsLapTimerData.bestLapTime);
    cross(177000);
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_TRUE(tel.hasLapDelta);
    EXPECT_EQ(0, tel.lapDeltaMs);
    cross(238000);
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_EQ(3000, tel.lapDeltaMs);
    // Two more laps without an OSD update must still use the latest record.
    cross(295000);
    cross(351000);
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_EQ(-1000, tel.lapDeltaMs);
    gpsSol.time += 15000;
    testGateCm = 100;
    gpsLapTimerNewGpsData();
    testLapReset = true;
    gpsLapTimerNewGpsData();
    testLapReset = false;
    testGateCm = 1000;
    gpsLapTimerNewGpsData();
    osdGraphicsCaptureTelemetry(&tel);
    EXPECT_FALSE(gpsLapTimerData.timerRunning);
    EXPECT_FALSE(tel.hasLapDelta);
}

TEST_F(OsdGraphicsTest, ReturnEnergyMarginAndHomeRadar)
{
    // Plan example: 62% remaining, 1500m home, 380 mAh/km, 1500 mAh pack, 15% reserve -> 38% return, +9% margin
    EXPECT_EQ(9, osdGraphicsComputeReturnMarginPct(62, 1500, 380, 1500, 15));
    EXPECT_EQ(OSD_GFX_RETURN_MARGIN_INVALID, osdGraphicsComputeReturnMarginPct(62, 0, 380, 1500, 15));
    EXPECT_EQ(OSD_GFX_RETURN_MARGIN_INVALID, osdGraphicsComputeReturnMarginPct(62, 1500, 0, 1500, 15));
    EXPECT_EQ(OSD_GFX_RETURN_MARGIN_INVALID, osdGraphicsComputeReturnMarginPct(62, 1500, 380, 0, 15));

    // Render advisory return margin bar
    max7456RasterCanvasClear(&rasterCtx);
    cfg.battery_style = OSD_GFX_BATTERY_RETURN_MARGIN;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_MAIN_BATT_USAGE, 2, 11, &tel));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 50);

    // Radar auto-range tiers
    EXPECT_EQ(100u, osdGraphicsSelectRadarRangeM(50));
    EXPECT_EQ(500u, osdGraphicsSelectRadarRangeM(250));
    EXPECT_EQ(2000u, osdGraphicsSelectRadarRangeM(1200));
    EXPECT_EQ(5000u, osdGraphicsSelectRadarRangeM(3000));

    // Heading-up & North-up radar rendering + fallback without GPS home
    for (int s = OSD_GFX_RADAR_HEADING_UP; s < OSD_GFX_RADAR_COUNT; s++) {
        max7456RasterCanvasClear(&rasterCtx);
        cfg.radar_style = (uint8_t)s;
        EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_HOME_DIST, 20, 2, &tel));
        EXPECT_GT(countNonTransparentPixels(&rasterCtx), 80);
    }
    tel.hasGpsHome = false;
    EXPECT_FALSE(osdGraphicsRenderElement(&canvas, &cfg, OSD_HOME_DIST, 20, 2, &tel));
}

TEST_F(OsdGraphicsTest, FreestyleAndRacingWidgetsRender)
{
    // Graphical stick overlays (left & right, dot and trail)
    for (int s = OSD_GFX_STICKS_BOX_DOT; s < OSD_GFX_STICKS_COUNT; s++) {
        max7456RasterCanvasClear(&rasterCtx);
        cfg.sticks_style = (uint8_t)s;
        EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_STICK_OVERLAY_LEFT, 2, 8, &tel));
        EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_STICK_OVERLAY_RIGHT, 22, 8, &tel));
        EXPECT_GT(countNonTransparentPixels(&rasterCtx), 100);
    }

    // Cinematic framing guides (Thirds, 16:9, 2.39:1)
    for (int s = OSD_GFX_FRAMING_THIRDS; s < OSD_GFX_FRAMING_COUNT; s++) {
        max7456RasterCanvasClear(&rasterCtx);
        cfg.framing_style = (uint8_t)s;
        EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_CAMERA_FRAME, 0, 0, &tel));
        EXPECT_GT(countNonTransparentPixels(&rasterCtx), 20);
    }

    // Racing lap delta bar (faster negative, slower positive, and fallback when unavailable)
    max7456RasterCanvasClear(&rasterCtx);
    tel.hasLapDelta = true;
    tel.lapDeltaMs = -1800;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_GPS_LAP_TIME_PREVIOUS, 10, 11, &tel));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 40);

    max7456RasterCanvasClear(&rasterCtx);
    tel.lapDeltaMs = 2200;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_GPS_LAP_TIME_PREVIOUS, 10, 11, &tel));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 40);

    tel.hasLapDelta = false;
    EXPECT_FALSE(osdGraphicsRenderElement(&canvas, &cfg, OSD_GPS_LAP_TIME_PREVIOUS, 10, 11, &tel));
}

TEST_F(OsdGraphicsTest, HybridTextCapabilitiesAndOutlinedGlyphs)
{
    // AT7456E raster canvas advertises native hybrid hardware-text compositing
    displayCanvasCapabilities_t caps;
    EXPECT_TRUE(displayCanvasGetCapabilities(&canvas, &caps));
    EXPECT_NE(0u, caps.flags & DISPLAY_CANVAS_CAP_TEXT_HYBRID);

    // Outlined software widget text writes both white foreground and black halo pixels
    max7456RasterCanvasClear(&rasterCtx);
    displayCanvasResetDrawingState(&canvas);
    displayCanvasSetStrokeColor(&canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasSetLineOutlineType(&canvas, (displayCanvasOutlineType_e)(DISPLAY_CANVAS_OUTLINE_TYPE_TOP | DISPLAY_CANVAS_OUTLINE_TYPE_RIGHT | DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM | DISPLAY_CANVAS_OUTLINE_TYPE_LEFT));
    displayCanvasSetLineOutlineColor(&canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasDrawCharacter(&canvas, 20, 40, 'N', (displayCanvasBitmapOption_t)0);

    int whitePx = 0;
    int blackPx = 0;
    for (int y = 38; y < 58; y++) {
        for (int x = 18; x < 28; x++) {
            const uint8_t px = max7456RasterCanvasGetPixel(&rasterCtx, x, y);
            if (px == 2u) {
                whitePx++;
            } else if (px == 0u) {
                blackPx++;
            }
        }
    }
    EXPECT_GT(whitePx, 10);
    EXPECT_GT(blackPx, 10);

    // Hybrid item dispatch: graphical items handled, stock text elements fall through
    EXPECT_TRUE(osdGraphicsHandlesItem(&cfg, OSD_ARTIFICIAL_HORIZON, &tel));
    EXPECT_TRUE(osdGraphicsHandlesItem(&cfg, OSD_CROSSHAIRS, &tel));
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_MAIN_BATT_VOLTAGE, &tel));
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_CRAFT_NAME, &tel));
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_WARNINGS, &tel));
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_ITEM_TIMER_1, &tel));

    cfg.crosshair_style = OSD_GFX_CROSSHAIR_OFF;
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_CROSSHAIRS, &tel));

    cfg.enabled = 0;
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_ARTIFICIAL_HORIZON, &tel));
}

TEST_F(OsdGraphicsTest, NextGenAvionicsWidgetsRender)
{
    osdGraphicsTelemetry_t avionics = tel;
    avionics.gForce = 2.4f;
    avionics.yawRateDegS = 65.0f;
    avionics.varioCms = 210;
    avionics.batteryPercent = 72u;
    avionics.batterySagPct = 58u;
    avionics.motorCount = 4u;
    avionics.motorPct[0] = 48u;
    avionics.motorPct[1] = 56u;
    avionics.motorPct[2] = 44u;
    avionics.motorPct[3] = 52u;
    avionics.throttleHistoryCount = OSD_GFX_HISTORY_LEN;
    avionics.lqHistoryCount = OSD_GFX_HISTORY_LEN;
    for (uint8_t i = 0; i < OSD_GFX_HISTORY_LEN; i++) {
        avionics.throttleHistory[i] = (uint8_t)(25u + (i * 2u));
        avionics.lqHistory[i] = (uint8_t)(98u - (i / 2u));
    }

    // Fighter HUD (bank-angle arc, ground-cue wings, flight path marker, variometer)
    max7456RasterCanvasClear(&rasterCtx);
    cfg.ahi_style = OSD_GFX_AHI_FIGHTER_HUD;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_ARTIFICIAL_HORIZON, 14, 6, &avionics));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 120);

    // Sliced rendering path completes cleanly with Fighter HUD active
    max7456RasterCanvasClear(&rasterCtx);
    memset(osdElementConfigMutable(), 0, sizeof(osdElementConfig_t));
    osdElementConfigMutable()->item_pos[OSD_ARTIFICIAL_HORIZON] = OSD_POS(14, 6) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_THROTTLE_POS] = OSD_POS(1, 5) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_LINK_QUALITY] = OSD_POS(20, 9) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_USAGE] = OSD_POS(11, 11) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_CROSSHAIRS] = OSD_POS(14, 6) | OSD_PROFILE_1_FLAG;
    *osdGraphicsConfigMutable() = cfg;
    osdGraphicsConfigMutable()->crosshair_style = OSD_GFX_CROSSHAIR_DYNAMIC_G;
    osdGraphicsConfigMutable()->battery_style = OSD_GFX_BATTERY_SAG_BAR;
    osdGraphicsConfigMutable()->lq_style = OSD_GFX_LQ_SPARKLINE;
    osdGraphicsConfigMutable()->throttle_style = OSD_GFX_THROTTLE_SPARKLINE;
    uint8_t cursor = 0;
    int slices = 0;
    while (!osdGraphicsRenderActiveSlice(&canvas, &avionics, &cursor, 0, false, false, NULL)) {
        slices++;
        ASSERT_LT(slices, 32);
    }
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 200);

    // 2x2 Quad-X live 4-motor monitor
    max7456RasterCanvasClear(&rasterCtx);
    cfg.throttle_style = OSD_GFX_THROTTLE_MOTORS;
    EXPECT_TRUE(osdGraphicsRenderElement(&canvas, &cfg, OSD_THROTTLE_POS, 1, 5, &avionics));
    EXPECT_GT(countNonTransparentPixels(&rasterCtx), 100);
}

TEST_F(OsdGraphicsTest, RetainedTwoLayerSplitCoversAllWidgetsAndPromotesAlarms)
{
    memset(osdElementConfigMutable(), 0, sizeof(osdElementConfig_t));
    osdElementConfigMutable()->item_pos[OSD_CAMERA_FRAME] = OSD_POS(0, 0) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_ARTIFICIAL_HORIZON] = OSD_POS(14, 6) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_COMPASS_BAR] = OSD_POS(7, 2) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_HOME_DIST] = OSD_POS(21, 5) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_HOME_DIR] = OSD_POS(2, 2) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_MAIN_BATT_USAGE] = OSD_POS(11, 11) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_LINK_QUALITY] = OSD_POS(24, 9) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_THROTTLE_POS] = OSD_POS(1, 6) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_STICK_OVERLAY_LEFT] = OSD_POS(4, 8) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_STICK_OVERLAY_RIGHT] = OSD_POS(22, 8) | OSD_PROFILE_1_FLAG;
    osdElementConfigMutable()->item_pos[OSD_CROSSHAIRS] = OSD_POS(14, 6) | OSD_PROFILE_1_FLAG;

    *osdGraphicsConfigMutable() = cfg;
    osdGraphicsConfigMutable()->enabled = 1;
    osdGraphicsConfigMutable()->ahi_style = OSD_GFX_AHI_SHADED_GROUND;
    osdGraphicsConfigMutable()->crosshair_style = OSD_GFX_CROSSHAIR_DOT;
    osdGraphicsConfigMutable()->battery_style = OSD_GFX_BATTERY_CENTER_ARC;
    osdGraphicsConfigMutable()->lq_style = OSD_GFX_LQ_PERIPHERAL_BAR;
    osdGraphicsConfigMutable()->throttle_style = OSD_GFX_THROTTLE_VERTICAL_BAR;
    osdGraphicsConfigMutable()->compass_style = OSD_GFX_COMPASS_TAPE;
    osdGraphicsConfigMutable()->radar_style = OSD_GFX_RADAR_HEADING_UP;
    osdGraphicsConfigMutable()->home_arrow_style = OSD_GFX_HOME_ARROW_VECTOR;
    osdGraphicsConfigMutable()->sticks_style = OSD_GFX_STICKS_BOX_TRAIL;
    osdGraphicsConfigMutable()->framing_style = OSD_GFX_FRAMING_16_9;

    auto collect = [&](osdGfxLayer_e layer, const osdGraphicsTelemetry_t *t) {
        uint32_t mask = 0;
        uint8_t cursor = 0;
        for (int i = 0; i < 64; i++) {
            uint8_t tag = 0;
            bool done = osdGraphicsRenderActiveSliceLayer(&canvas, t, &cursor, 1, false, false, layer, &tag);
            if (tag) {
                EXPECT_EQ(0u, mask & (1u << tag));
                mask |= (1u << tag);
            }
            if (done) {
                break;
            }
        }
        return mask;
    };

    tel.batteryWarning = false;
    tel.batteryCritical = false;
    tel.linkQualityWarning = false;
    const uint32_t allMask = collect(OSD_GFX_LAYER_ALL, &tel);
    const uint32_t slowMask = collect(OSD_GFX_LAYER_SLOW, &tel);
    const uint32_t fastMask = collect(OSD_GFX_LAYER_FAST, &tel);
    EXPECT_EQ(allMask, slowMask | fastMask);
    EXPECT_EQ(0u, slowMask & fastMask);
    // Normal static/slow items live in SLOW
    EXPECT_NE(0u, slowMask & (1u << 22)); // compass
    EXPECT_NE(0u, slowMask & (1u << 25)); // battery
    EXPECT_NE(0u, slowMask & (1u << 18)); // battery arc 2nd half
    EXPECT_NE(0u, slowMask & (1u << 26)); // LQ
    EXPECT_NE(0u, slowMask & (1u << 31)); // static crosshair
    EXPECT_NE(0u, slowMask & (1u << 23)); // radar
    // High-rate items live in FAST
    EXPECT_NE(0u, fastMask & (1u << 21)); // AHI horizon
    EXPECT_NE(0u, fastMask & (1u << 24)); // home arrow
    EXPECT_NE(0u, fastMask & (1u << 27)); // throttle
    EXPECT_NE(0u, fastMask & (1u << 28)); // stick L
    EXPECT_NE(0u, fastMask & (1u << 29)); // stick R

    // Warning/critical escalates battery, LQ, and corner-warning crosshair to FAST
    tel.batteryCritical = true;
    tel.linkQualityWarning = true;
    const uint32_t fastWarn = collect(OSD_GFX_LAYER_FAST, &tel);
    EXPECT_NE(0u, fastWarn & (1u << 25));
    EXPECT_NE(0u, fastWarn & (1u << 18));
    EXPECT_NE(0u, fastWarn & (1u << 26));
    EXPECT_NE(0u, fastWarn & (1u << 31));

    // Dynamic-G crosshair always renders in FAST
    tel.batteryCritical = false;
    tel.linkQualityWarning = false;
    osdGraphicsConfigMutable()->crosshair_style = OSD_GFX_CROSSHAIR_DYNAMIC_G;
    EXPECT_NE(0u, collect(OSD_GFX_LAYER_FAST, &tel) & (1u << 31));

    // Config hash changes on style or position edits
    const uint32_t h0 = osdGraphicsConfigHash();
    osdGraphicsConfigMutable()->crosshair_style = OSD_GFX_CROSSHAIR_DOT;
    const uint32_t h1 = osdGraphicsConfigHash();
    EXPECT_NE(h0, h1);
    osdElementConfigMutable()->item_pos[OSD_COMPASS_BAR] = OSD_POS(8, 2) | OSD_PROFILE_1_FLAG;
    const uint32_t h2 = osdGraphicsConfigHash();
    EXPECT_NE(h1, h2);
}

TEST_F(OsdGraphicsTest, StockBootLogoRendersCleanlyInSlicesAboveSplashText)
{
    static uint8_t fullFb[MAX7456_RASTER_PAL_HEIGHT][MAX7456_RASTER_FB_COLS];
    static uint8_t sliceFb[MAX7456_RASTER_PAL_HEIGHT][MAX7456_RASTER_FB_COLS];

    const uint16_t heights[2] = { MAX7456_RASTER_NTSC_HEIGHT, MAX7456_RASTER_PAL_HEIGHT };
    const int yBases[2] = { 18, 54 };
    const int yLimits[2] = { 90, 126 };

    for (int m = 0; m < 2; m++) {
        const uint16_t h = heights[m];
        const bool isPal = (m == 1);
        const int yBase = yBases[m];
        const int yLimit = yLimits[m];
        const size_t activeBytes = (size_t)h * MAX7456_RASTER_FB_COLS;

        max7456RasterCanvas_t ctx;
        displayCanvas_t c;

        memset(fullFb, 0x55, sizeof(fullFb));
        max7456RasterCanvasInit(&ctx, fullFb, h, isPal);
        max7456RasterCanvasBind(&c, &ctx);
        osdGraphicsRenderBootLogo(&c);

        // Both black and white pixels render strictly inside the stock 4-row logo band
        int blackCount = 0;
        int whiteCount = 0;
        for (int y = yBase; y < yLimit; y++) {
            for (int x = 0; x < (int)MAX7456_RASTER_FB_WIDTH; x++) {
                const uint8_t px = max7456RasterCanvasGetPixel(&ctx, x, y);
                if (px == DISPLAY_CANVAS_COLOR_BLACK) {
                    blackCount++;
                } else if (px == DISPLAY_CANVAS_COLOR_WHITE) {
                    whiteCount++;
                }
            }
        }
        EXPECT_GT(blackCount, 300);
        EXPECT_GT(whiteCount, 300);

        // Zero non-transparent pixels in "RASTER GRAPHICS" row (midRow - 1) or below
        EXPECT_EQ(countNonTransparentInRect(&ctx, 0, yLimit, MAX7456_RASTER_FB_WIDTH, h - yLimit), 0);

        // Sliced render matches full render bit-for-bit
        memset(sliceFb, 0x55, sizeof(sliceFb));
        max7456RasterCanvasInit(&ctx, sliceFb, h, isPal);
        max7456RasterCanvasBind(&c, &ctx);
        for (uint8_t s = 0u; s < OSD_GFX_BOOT_LOGO_SLICES; s++) {
            osdGraphicsRenderBootLogoSlice(&c, s);
        }
        EXPECT_EQ(memcmp(fullFb, sliceFb, activeBytes), 0);
    }

    // Raw 360-px row API bounds and presence of native 1-OSD-px sub-cell edge bytes
    EXPECT_EQ(osdGraphicsGetStockBootLogoRow(OSD_GFX_BOOT_LOGO_ROWS), nullptr);
    int subCellCount = 0;
    for (uint8_t r = 0u; r < OSD_GFX_BOOT_LOGO_ROWS; r++) {
        const uint8_t *row = osdGraphicsGetStockBootLogoRow(r);
        ASSERT_NE(row, nullptr);
        for (uint8_t col = 0u; col < OSD_GFX_BOOT_LOGO_COLS; col++) {
            if (row[col] >= 0xC0u && row[col] < 0xECu) {
                subCellCount++;
            }
        }
    }
    EXPECT_GT(subCellCount, 250);

    // Wordmark top/bottom boundaries must be clean (no stray 1-px speckles on subLine=17 rows 24 and 53)
    const uint8_t *wTop = osdGraphicsGetStockBootLogoRow(24u);
    const uint8_t *wBot = osdGraphicsGetStockBootLogoRow(53u);
    ASSERT_NE(wTop, nullptr);
    ASSERT_NE(wBot, nullptr);
    for (uint8_t col = 6u; col < OSD_GFX_BOOT_LOGO_COLS; col++) {
        EXPECT_EQ(wTop[col], 0x55u);
        EXPECT_EQ(wBot[col], 0x55u);
    }
}

TEST_F(OsdGraphicsTest, HorizonHiddenWhenAttitudeUnavailable)
{
    osdGraphicsConfigMutable()->enabled = 1;
    osdGraphicsConfigMutable()->ahi_style = OSD_GFX_AHI_SHADED_GROUND;
    osdElementConfigMutable()->item_pos[OSD_ARTIFICIAL_HORIZON] = OSD_POS(14, 6) | OSD_PROFILE_1_FLAG;
    cfg.ahi_style = OSD_GFX_AHI_SHADED_GROUND;

    osdGraphicsTelemetry_t noAcc = tel;
    noAcc.hasAttitude = false;
    noAcc.rollDeg = 0.0f;
    noAcc.pitchDeg = 0.0f;

    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_ARTIFICIAL_HORIZON, &noAcc));
    EXPECT_FALSE(osdGraphicsRenderElement(&canvas, &cfg, OSD_ARTIFICIAL_HORIZON, 14, 6, &noAcc));

    // Confirm shade, ladder, and main passes all emit zero pixels.
    memset(testFb, 0x55, sizeof(testFb));
    uint8_t cursor = 0u;
    uint8_t tag = 0u;
    for (int i = 0; i < 32; i++) {
        const uint8_t next = osdGraphicsPeekNextSliceTagLayer(cursor, &noAcc, 0u, false, false, OSD_GFX_LAYER_ALL);
        EXPECT_NE(next, 10u);
        EXPECT_NE(next, 19u);
        EXPECT_NE(next, 21u);
        EXPECT_NE(next, 32u);
        if (osdGraphicsRenderActiveSliceLayer(&canvas, &noAcc, &cursor, 0u, false, false, OSD_GFX_LAYER_ALL, &tag)) {
            break;
        }
        if (tag == 20u) {
            break;
        }
    }
    // Check a clean direct render of the horizon element emits 0 pixels.
    memset(testFb, 0x55, sizeof(testFb));
    EXPECT_FALSE(osdGraphicsRenderElement(&canvas, &cfg, OSD_ARTIFICIAL_HORIZON, 14, 6, &noAcc));
    EXPECT_EQ(countNonTransparentInRect(&rasterCtx, 0, 0, MAX7456_RASTER_FB_WIDTH, MAX7456_RASTER_NTSC_HEIGHT), 0);

    // Capture telemetry with SENSOR_ACC disabled and verify hasAttitude stays false.
    const uint32_t savedMask = testSensorsMask;
    testSensorsMask = 0u;
    osdGraphicsTelemetry_t captured;
    osdGraphicsCaptureTelemetry(&captured);
    EXPECT_FALSE(captured.hasAttitude);
    EXPECT_FALSE(osdGraphicsHandlesItem(&cfg, OSD_ARTIFICIAL_HORIZON, &captured));
    EXPECT_FALSE(osdGraphicsIsItemHandled(nullptr, OSD_ARTIFICIAL_HORIZON));
    testSensorsMask = savedMask;
}

TEST_F(OsdGraphicsTest, HeadingUpRadarCardinalHeadingsAlignNorthHomeAndTrail)
{
    // Craft sits 100 m due South of home (0, 0) => home is due North (0, 0).
    // Trail point 100 m East of craft => (100, -100) relative to home.
    const struct {
        float headingDeg;
        float relHomeDeg;
        int expectNorthSignX; // -1 = left, 0 = center, +1 = right
        int expectNorthSignY; // -1 = up,   0 = center, +1 = down
        int expectTrailSignX;
        int expectTrailSignY;
    } cases[4] = {
        {   0.0f,    0.0f,  0, -1,  1,  0 }, // Facing N: North/Home up,    East trail right
        {  90.0f,  -90.0f, -1,  0,  0, -1 }, // Facing E: North/Home left,  East trail up
        { 180.0f,  180.0f,  0,  1, -1,  0 }, // Facing S: North/Home down,  East trail left
        { 270.0f,   90.0f,  1,  0,  0,  1 }, // Facing W: North/Home right, East trail down
    };

    const uint8_t posX = 12u;
    const uint8_t posY = 4u;
    const int rx = MAX(10, (int)(canvas.width / 10u));
    const int ry = MAX(18, (int)((float)rx * ((float)canvas.height / (float)canvas.width) * (4.0f / 3.0f) + 0.5f));
    const int cx = constrain((int)posX * (int)canvas.gridElementWidth + rx, rx + 3, (int)canvas.width - rx - 3);
    const int cy = constrain((int)posY * (int)canvas.gridElementHeight + ry, ry + 3, (int)canvas.height - ry - 3);

    for (const auto &c : cases) {
        memset(testFb, 0x55, sizeof(testFb));
        osdGraphicsTelemetry_t rt = tel;
        rt.hasAttitude = true;
        rt.headingDeg = c.headingDeg;
        rt.hasGpsHome = true;
        rt.homeDirectionDeg = c.relHomeDeg;
        rt.homeDistanceM = 60u; // rangeM = 100u -> 60% radius
        rt.radarTrailCount = 1u;
        rt.radarTrail[0] = { 60, -60 }; // 60 m East of craft (craft is at (0,-60))

        // Render ONLY the GFX_RADAR_MARKERS slice (tag 23: north tick, home box, trail dot, craft triangle)
        osdGraphicsConfigMutable()->enabled = 1;
        osdGraphicsConfigMutable()->radar_style = OSD_GFX_RADAR_HEADING_UP;
        osdElementConfigMutable()->item_pos[OSD_HOME_DIST] = OSD_POS(posX, posY) | OSD_PROFILE_1_FLAG;
        uint8_t cursor = 0u;
        uint8_t tag = 0u;
        while (cursor < 32u) {
            const uint8_t next = osdGraphicsPeekNextSliceTagLayer(cursor, &rt, 0u, false, false, OSD_GFX_LAYER_ALL);
            if (next == 23u) {
                break;
            }
            cursor++;
        }
        ASSERT_EQ(osdGraphicsPeekNextSliceTagLayer(cursor, &rt, 0u, false, false, OSD_GFX_LAYER_ALL), 23u);
        osdGraphicsRenderActiveSliceLayer(&canvas, &rt, &cursor, 0u, false, false, OSD_GFX_LAYER_ALL, &tag);
        ASSERT_EQ(tag, 23u);

        // Sample the outer ring north-tick region for each cardinal direction
        const int leftCount = countNonTransparentInRect(&rasterCtx, cx - rx - 2, cy - 3, 5, 7);
        const int rightCount = countNonTransparentInRect(&rasterCtx, cx + rx - 3, cy - 3, 5, 7);
        const int upCount = countNonTransparentInRect(&rasterCtx, cx - 3, cy - ry - 2, 7, 5);
        const int downCount = countNonTransparentInRect(&rasterCtx, cx - 3, cy + ry - 3, 7, 5);

        if (c.expectNorthSignX < 0) {
            EXPECT_GT(leftCount, rightCount);
        } else if (c.expectNorthSignX > 0) {
            EXPECT_GT(rightCount, leftCount);
        }
        if (c.expectNorthSignY < 0) {
            EXPECT_GT(upCount, downCount);
        } else if (c.expectNorthSignY > 0) {
            EXPECT_GT(downCount, upCount);
        }

        // Verify trail dot landed on the expected side of center (at ~20% range = ~0.2*rx, outside craft triangle).
        const int halfSide = 4;
        const int tLeft = countNonTransparentInRect(&rasterCtx, cx - rx + 2, cy - 2, rx - halfSide - 2, 5);
        const int tRight = countNonTransparentInRect(&rasterCtx, cx + halfSide, cy - 2, rx - halfSide - 2, 5);
        const int tUp = countNonTransparentInRect(&rasterCtx, cx - 2, cy - ry + 2, 5, ry - halfSide - 2);
        const int tDown = countNonTransparentInRect(&rasterCtx, cx - 2, cy + halfSide, 5, ry - halfSide - 2);
        if (c.expectTrailSignX < 0) {
            EXPECT_GT(tLeft, 0);
        } else if (c.expectTrailSignX > 0) {
            EXPECT_GT(tRight, 0);
        } else if (c.expectTrailSignY < 0) {
            EXPECT_GT(tUp, 0);
        } else {
            EXPECT_GT(tDown, 0);
        }
    }
}

TEST_F(OsdGraphicsTest, LinkQualityBlinkAndThresholdAreIndependentOfBattery)
{
    testBatteryState = BATTERY_OK;
    testBlink = false; // Battery alarm blink is OFF
    testLqPct = 50;
    osdConfigMutable()->link_quality_alarm = 60;

    testNowMs = 0;
    osdGraphicsTelemetry_t t0;
    osdGraphicsCaptureTelemetry(&t0);
    EXPECT_TRUE(t0.linkQualityWarning);
    EXPECT_EQ(t0.linkQualityAlarmPct, 60u);
    EXPECT_FALSE(t0.blinkPhase);

    testNowMs = 250;
    osdGraphicsTelemetry_t t1;
    osdGraphicsCaptureTelemetry(&t1);
    EXPECT_TRUE(t1.linkQualityWarning);
    EXPECT_TRUE(t1.blinkPhase);
}

// ============================================================================
// Stubs for live Betaflight telemetry helpers referenced by osd_graphics.c
// ============================================================================
extern "C" {
    uint8_t stateFlags = 0;
    uint8_t armingFlags = 0;
    const batteryProfile_t *currentBatteryProfile = &testProfile;
    uint32_t GPS_distanceFlownInCm = 0;
    uint32_t GPS_distanceToHomeCm = 0;
    gpsSolutionData_t gpsSol;
    attitudeEulerAngles_t attitude;
    uint16_t GPS_distanceToHome = 0;
    int16_t GPS_directionToHome = 0;
    float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];

    PG_REGISTER(osdConfig_t, osdConfig, PG_OSD_CONFIG, 0);
    PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 4);
    PG_REGISTER(osdElementConfig_t, osdElementConfig, PG_OSD_ELEMENT_CONFIG, 0);

    uint8_t calculateBatteryPercentageRemaining(void) { return testBatteryPct; }
    uint16_t getBatteryAverageCellVoltage(void) { return testCellVoltageCv; }
    int32_t getMAhDrawn(void) { return testMahDrawn; }
    uint16_t osdGetCapacityAlarm(void) { return osdConfig()->cap_alarm; }
    int32_t getAmperage(void) { return testCurrent; }
    uint8_t getBatteryCellCount(void) { return 4; }
    timeMs_t millis(void) { return testNowMs; }
    timeUs_t micros(void) { return testNowMs * 1000u; }
    bool gpsIsHealthy(void) { return testGpsHealthy; }
    bool gpsHasNewData(uint16_t *stamp)
    {
        const bool fresh = *stamp != testGpsStamp;
        *stamp = testGpsStamp;
        return fresh;
    }
    bool IS_RC_MODE_ACTIVE(boxId_e mode) { return mode == BOXLAPTIMERRESET && testLapReset; }
    void GPS_distance_cm_bearing(const gpsLocation_t *, const gpsLocation_t *, bool, uint32_t *dist, int32_t *bearing)
    {
        *dist = testGateCm;
        *bearing = 0;
    }
    batteryState_e getBatteryState(void) { return testBatteryState; }
    uint16_t rxGetLinkQualityPercent(void) { return testLqPct; }
    int calculateThrottlePercent(void) { return testThrottlePct; }
    bool osdIsBlink(osd_items_e item) { UNUSED(item); return testBlink; }
    bool osdElementVisible(uint16_t value) { return (value & OSD_PROFILE_1_FLAG) != 0; }
    float osdGForce = 1.0f;
    float motor[MAX_SUPPORTED_MOTORS];
    uint8_t getMotorCount(void) { return 4; }
    float getMotorOutputLow(void) { return 1000.0f; }
    float getMotorOutputHigh(void) { return 2000.0f; }
    int16_t getEstimatedVario(void) { return 0; }
    bool sensors(uint32_t mask) { return (testSensorsMask & mask) != 0u; }
}
