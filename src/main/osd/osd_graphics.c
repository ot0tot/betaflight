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

#include "platform.h"

#if ENABLE_OSD_GRAPHICS

#include "common/maths.h"
#include "common/utils.h"

#include "drivers/display.h"
#include "drivers/display_canvas.h"
#include "drivers/time.h"

#include "fc/core.h"
#ifdef USE_GPS_LAP_TIMER
#include "fc/gps_lap_timer.h"
#endif
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/position.h"

#include "io/gps.h"

#include "osd/osd.h"
#include "osd/osd_graphics.h"

#include "pg/osd_graphics.h"

#include "rx/rx.h"

#include "sensors/battery.h"
#include "sensors/sensors.h"

// Aspect ratio scale (vertical pixels per horizontal logical pixel on 120x288/234 AT7456E)
static float gfxAspectY(const displayCanvas_t *canvas)
{
    if (canvas->width == 0 || canvas->height == 0) {
        return 1.0f;
    }
    // 4:3 physical display: square-pixel Y/X ratio = (height / width) * (4/3)
    return ((float)canvas->height / (float)canvas->width) * (4.0f / 3.0f);
}

bool osdGraphicsShouldUpdate(displayCanvasPriority_e priority, uint32_t frameIndex, bool budgetOverloaded)
{
    switch (priority) {
    case DISPLAY_CANVAS_PRIORITY_CRITICAL:
        return true;
    case DISPLAY_CANVAS_PRIORITY_HIGH:
        return budgetOverloaded ? ((frameIndex & 1u) == 0u) : true;
    case DISPLAY_CANVAS_PRIORITY_NORMAL: {
        const uint32_t div = budgetOverloaded ? 8u : 4u;
        return (frameIndex % div) == 0u;
    }
    case DISPLAY_CANVAS_PRIORITY_LOW:
    default: {
        const uint32_t div = budgetOverloaded ? 24u : 12u;
        return (frameIndex % div) == 0u;
    }
    }
}

displayCanvasPriority_e osdGraphicsElementPriority(osd_items_e item, const osdGraphicsTelemetry_t *telemetry)
{
    switch (item) {
    case OSD_MAIN_BATT_USAGE:
    case OSD_MAIN_BATT_VOLTAGE:
    case OSD_AVG_CELL_VOLTAGE:
        if (telemetry && (telemetry->batteryCritical || telemetry->batteryWarning)) {
            return DISPLAY_CANVAS_PRIORITY_CRITICAL;
        }
        return DISPLAY_CANVAS_PRIORITY_NORMAL;

    case OSD_LINK_QUALITY:
        if (telemetry && telemetry->linkQualityWarning) {
            return DISPLAY_CANVAS_PRIORITY_CRITICAL;
        }
        return DISPLAY_CANVAS_PRIORITY_NORMAL;

    case OSD_ARTIFICIAL_HORIZON:
    case OSD_THROTTLE_POS:
    case OSD_HOME_DIR:
    case OSD_STICK_OVERLAY_LEFT:
    case OSD_STICK_OVERLAY_RIGHT:
        return DISPLAY_CANVAS_PRIORITY_HIGH;

    case OSD_COMPASS_BAR:
    case OSD_GPS_LAP_TIME_PREVIOUS:
        return DISPLAY_CANVAS_PRIORITY_NORMAL;

    case OSD_HOME_DIST:
    case OSD_CAMERA_FRAME:
    case OSD_CROSSHAIRS:
    default:
        return DISPLAY_CANVAS_PRIORITY_LOW;
    }
}

float osdGraphicsComputeCameraPitchDeg(float rawPitchDeg, uint8_t cameraUptiltDeg, bool ahInvert, uint8_t maxPitchDeg)
{
    const float sign = ahInvert ? -1.0f : 1.0f;
    // Betaflight pitch is positive nose-down; camera uptilt tilts the camera upward
    // relative to the frame, shifting the true horizon downward on screen when flying level.
    const float compensated = rawPitchDeg * sign - (float)cameraUptiltDeg;
    const float limit = (maxPitchDeg > 0) ? (float)maxPitchDeg : 90.0f;
    return constrainf(compensated, -limit, limit);
}

int8_t osdGraphicsComputeReturnMarginPct(uint8_t batteryPercent,
                                         uint16_t homeDistanceM,
                                         uint16_t mahPerKm,
                                         uint16_t batteryCapMah,
                                         uint8_t reservePct)
{
    if (batteryCapMah == 0u || mahPerKm == 0u || homeDistanceM == 0u) {
        return OSD_GFX_RETURN_MARGIN_INVALID;
    }
    const uint32_t returnMah = ((uint32_t)homeDistanceM * (uint32_t)mahPerKm + 500u) / 1000u;
    const uint32_t returnPct = (returnMah * 100u + batteryCapMah / 2u) / batteryCapMah;
    const int margin = (int)batteryPercent - (int)returnPct - (int)reservePct;
    return (int8_t)constrain(margin, -100, 100);
}

uint16_t osdGraphicsSelectRadarRangeM(uint16_t homeDistanceM)
{
    if (homeDistanceM <= 80u) {
        return 100u;
    }
    if (homeDistanceM <= 420u) {
        return 500u;
    }
    if (homeDistanceM <= 1700u) {
        return 2000u;
    }
    return 5000u;
}

static inline int gfxRound(float v)
{
    return (int)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

// Draw a 2-scanline-tall solid white line so slanted and horizontal lines stay
// flicker-free across interlaced NTSC/PAL fields without slow per-pixel halos.
static void gfxDrawThickLine(displayCanvas_t *canvas, int x0, int y0, int x1, int y1)
{
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
    displayCanvasMoveToPoint(canvas, x0, y0);
    displayCanvasStrokeLineToPoint(canvas, x1, y1);
    displayCanvasMoveToPoint(canvas, x0, y0 + 1);
    displayCanvasStrokeLineToPoint(canvas, x1, y1 + 1);
}

static void gfxDrawCornerWarnings(displayCanvas_t *canvas)
{
    const int w = (int)canvas->width;
    const int h = (int)canvas->height;
    const int armX = 8;
    const int armY = 14;
    const int x0 = 4;
    const int x1 = w - 5;
    const int y0 = 20;
    const int y1 = h - 22;
    gfxDrawThickLine(canvas, x0, y0, x0 + armX, y0);
    gfxDrawThickLine(canvas, x1 - armX, y0, x1, y0);
    gfxDrawThickLine(canvas, x0, y1, x0 + armX, y1);
    gfxDrawThickLine(canvas, x1 - armX, y1, x1, y1);
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
    displayCanvasMoveToPoint(canvas, x0, y0);
    displayCanvasStrokeLineToPoint(canvas, x0, y0 + armY);
    displayCanvasMoveToPoint(canvas, x1, y0);
    displayCanvasStrokeLineToPoint(canvas, x1, y0 + armY);
    displayCanvasMoveToPoint(canvas, x0, y1 - armY);
    displayCanvasStrokeLineToPoint(canvas, x0, y1 + 1);
    displayCanvasMoveToPoint(canvas, x1, y1 - armY);
    displayCanvasStrokeLineToPoint(canvas, x1, y1 + 1);
}

static void gfxDrawCrosshair(displayCanvas_t *canvas, osdGfxCrosshairStyle_e style, const osdGraphicsTelemetry_t *tel)
{
    const int cx = (int)(canvas->width / 2u);
    const int cy = (int)(canvas->height / 2u);
    const int armX = MAX(4, (int)(canvas->width / 24u));
    const int armY = MAX(6, gfxRound((float)armX * gfxAspectY(canvas)));
    const int gapX = MAX(2, armX / 2);
    const int gapY = MAX(3, armY / 2);

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasSetLineOutlineColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM);

    switch (style) {
    case OSD_GFX_CROSSHAIR_DOT:
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasFillRect(canvas, cx - 1, cy - 2, 3, 5);
        displayCanvasSetPixel(canvas, cx, cy, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasSetPixel(canvas, cx, cy - 1, DISPLAY_CANVAS_COLOR_WHITE);
        break;

    case OSD_GFX_CROSSHAIR_OPEN_RETICLE:
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasFillRect(canvas, cx - gapX - armX, cy, armX + 1, 2);
        displayCanvasFillRect(canvas, cx + gapX, cy, armX + 1, 2);
        displayCanvasFillRect(canvas, cx, cy + gapY, 1, armY + 1);
        displayCanvasFillRect(canvas, cx, cy, 1, 2);
        break;

    case OSD_GFX_CROSSHAIR_BRACKETS: {
        const int bx = gapX + armX;
        const int by = gapY + armY;
        const int tick = MAX(2, gapX);
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasFillRect(canvas, cx - bx, cy - by, tick + 1, 2);
        displayCanvasFillRect(canvas, cx - bx, cy + by - 1, tick + 1, 2);
        displayCanvasFillRect(canvas, cx + bx - tick, cy - by, tick + 1, 2);
        displayCanvasFillRect(canvas, cx + bx - tick, cy + by - 1, tick + 1, 2);
        displayCanvasFillRect(canvas, cx - bx, cy - by, 1, by * 2 + 1);
        displayCanvasFillRect(canvas, cx + bx, cy - by, 1, by * 2 + 1);
        displayCanvasFillRect(canvas, cx, cy, 1, 2);
        break;
    }

    case OSD_GFX_CROSSHAIR_CIRCLE:
        displayCanvasStrokeArc(canvas, cx, cy, gapX + armX, gapY + armY, 0, 360);
        displayCanvasSetPixel(canvas, cx, cy, DISPLAY_CANVAS_COLOR_WHITE);
        break;

    case OSD_GFX_CROSSHAIR_DYNAMIC_G: {
        // Open reticle with flanking dynamic G-load bars and bottom slip-ball indicator
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasFillRect(canvas, cx - gapX - armX, cy, armX + 1, 2);
        displayCanvasFillRect(canvas, cx + gapX, cy, armX + 1, 2);
        displayCanvasFillRect(canvas, cx, cy + gapY, 1, armY + 1);
        displayCanvasFillRect(canvas, cx, cy, 1, 2);

        // Peripheral G-load vertical bars (grow symmetrically above 1G up to 5G)
        const float gExcess = constrainf((tel ? tel->gForce : 1.0f) - 1.0f, 0.0f, 4.0f);
        const int gBarMaxH = 26;
        const int gBarH = (int)((gExcess * (float)gBarMaxH) * 0.25f + 0.5f);
        const int gLeftX = ((cx - gapX - armX - 6) & ~3) + 2;
        const int gRightX = (cx + gapX + armX + 4 + 3) & ~3;
        const int gBaseY = cy + 12;
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasSetAlpha(canvas, 255);
        displayCanvasFillRect(canvas, gLeftX, gBaseY - gBarMaxH, 2, gBarMaxH + 2);
        displayCanvasFillRect(canvas, gRightX, gBaseY - gBarMaxH, 2, gBarMaxH + 2);
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        if (gBarH > 0) {
            displayCanvasFillRect(canvas, gLeftX, gBaseY - gBarH, 2, gBarH + 1);
            displayCanvasFillRect(canvas, gRightX, gBaseY - gBarH, 2, gBarH + 1);
        } else {
            displayCanvasFillRect(canvas, gLeftX, gBaseY - 1, 2, 2);
            displayCanvasFillRect(canvas, gRightX, gBaseY - 1, 2, 2);
        }

        // Compact horizontal turn-slip ball track below the reticle
        const int trackW = 24;
        const int trackX = (cx - trackW / 2) & ~3;
        const int trackY = cy + gapY + armY + 6;
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasSetAlpha(canvas, 85);
        displayCanvasFillRect(canvas, trackX, trackY, trackW, 7);
        displayCanvasSetAlpha(canvas, 255);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, trackX, trackY, trackW, 7);
        const int midX = trackX + trackW / 2;
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasFillRect(canvas, midX - 2, trackY + 1, 1, 5);
        displayCanvasFillRect(canvas, midX + 2, trackY + 1, 1, 5);
        const float slip = constrainf((tel ? tel->yawRateDegS : 0.0f) / 180.0f, -1.0f, 1.0f);
        const int ballX = midX + gfxRound(slip * (float)(trackW / 2 - 2));
        displayCanvasFillRect(canvas, ballX - 1, trackY + 2, 2, 3);
        break;
    }

    case OSD_GFX_CROSSHAIR_OFF:
    default:
        break;
    }

    // Peripheral corner warning vignette when critical battery or link alarm pulses
    if (tel && tel->blinkPhase && (tel->batteryCritical || tel->linkQualityWarning)) {
        gfxDrawCornerWarnings(canvas);
    }
}

static void gfxDrawHorizontalBatteryBar(displayCanvas_t *canvas, int px, int py, int barW, int barH, int pct)
{
    const int fillW = ((barW - 2) * pct) / 100;
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasFillRect(canvas, px, py, barW, barH);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasStrokeRect(canvas, px, py, barW, barH);
    if (fillW > 0) {
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasFillRect(canvas, px + 1, py + 1, fillW, MAX(1, barH - 2));
    }
    displayCanvasFillRect(canvas, px + barW, py + barH / 4, 2, MAX(2, barH / 2));
}

static void gfxDrawBatteryCenterArcRange(displayCanvas_t *canvas,
                                         const osdGraphicsTelemetry_t *tel,
                                         int segStart,
                                         int segEnd)
{
    // Reserve arc sweeping from -135 deg to +135 deg around center reticle
    // Precomputed 22.5-deg sin/cos LUT (Q7 = 128) -> zero trig/float/div overhead
    static const int16_t arcSin[13] = { -91, -118, -128, -118, -91, -49, 0, 49, 91, 118, 128, 118, 91 };
    static const int16_t arcCos[13] = { -91, -49, 0, 49, 91, 118, 128, 118, 91, 49, 0, -49, -91 };
    const int pct = constrain((int)tel->batteryPercent, 0, 100);
    const bool invertWarn = tel->batteryCritical && tel->blinkPhase;
    const int cx = (int)(canvas->width / 2u);
    const int cy = (int)(canvas->height / 2u);
    const int rx = MAX(14, (int)(canvas->width / 6u));
    const int ry = MAX(22, gfxRound((float)rx * gfxAspectY(canvas)));
    const int fillSegs = (12 * pct + 50) / 100;

    if (segStart < 0) {
        segStart = 0;
    }
    if (segEnd > 12) {
        segEnd = 12;
    }
    if (segEnd <= segStart) {
        return;
    }

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetColorInversion(canvas, invertWarn);
    displayCanvasSetStrokeWidth(canvas, 1);

    if (fillSegs > 0) {
        const int fillEnd = MIN(fillSegs, segEnd);
        if (segStart < fillEnd) {
            displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
            displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            for (int pass = 0; pass < 2; pass++) {
                displayCanvasMoveToPoint(canvas, cx + ((rx * arcSin[segStart]) >> 7), cy - ((ry * arcCos[segStart]) >> 7) + pass);
                for (int i = segStart + 1; i <= fillEnd; i++) {
                    displayCanvasStrokeLineToPoint(canvas, cx + ((rx * arcSin[i]) >> 7), cy - ((ry * arcCos[i]) >> 7) + pass);
                }
            }
        }
        const int emptyStart = MAX(fillSegs, segStart);
        if (emptyStart < segEnd) {
            displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
            displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
            for (int pass = 0; pass < 2; pass++) {
                displayCanvasMoveToPoint(canvas, cx + ((rx * arcSin[emptyStart]) >> 7), cy - ((ry * arcCos[emptyStart]) >> 7) + pass);
                for (int i = emptyStart + 1; i <= segEnd; i++) {
                    displayCanvasStrokeLineToPoint(canvas, cx + ((rx * arcSin[i]) >> 7), cy - ((ry * arcCos[i]) >> 7) + pass);
                }
            }
        }
    } else {
        displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasMoveToPoint(canvas, cx + ((rx * arcSin[segStart]) >> 7), cy - ((ry * arcCos[segStart]) >> 7));
        for (int i = segStart + 1; i <= segEnd; i++) {
            displayCanvasStrokeLineToPoint(canvas, cx + ((rx * arcSin[i]) >> 7), cy - ((ry * arcCos[i]) >> 7));
        }
        // Empty-gauge end caps so the reserve arc remains visible at 0%
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        if (segStart == 0) {
            displayCanvasMoveToPoint(canvas, cx + ((rx * arcSin[0]) >> 7), cy - ((ry * arcCos[0]) >> 7));
            displayCanvasStrokeLineToPoint(canvas, cx + ((rx * arcSin[1]) >> 7), cy - ((ry * arcCos[1]) >> 7));
        }
        if (segEnd == 12) {
            displayCanvasMoveToPoint(canvas, cx + ((rx * arcSin[11]) >> 7), cy - ((ry * arcCos[11]) >> 7));
            displayCanvasStrokeLineToPoint(canvas, cx + ((rx * arcSin[12]) >> 7), cy - ((ry * arcCos[12]) >> 7));
        }
    }
}

static void gfxDrawBattery(displayCanvas_t *canvas,
                           osdGfxBatteryStyle_e style,
                           uint8_t elemPosX,
                           uint8_t elemPosY,
                           const osdGraphicsTelemetry_t *tel)
{
    const int pct = constrain((int)tel->batteryPercent, 0, 100);
    const bool warn = tel->batteryWarning || tel->batteryCritical;
    const bool invertWarn = tel->batteryCritical && tel->blinkPhase;

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetColorInversion(canvas, invertWarn);

    switch (style) {
    case OSD_GFX_BATTERY_PERIPHERAL_BAR: {
        // Left-edge 4-px aligned peripheral bar (fast single-byte column fills on AT7456E)
        const int barW = 4;
        const int barX = 4;
        const int barH = (int)((canvas->height * 55u) / 100u);
        const int barY = (int)((canvas->height - (uint16_t)barH) / 2u);
        const int fillH = (barH * pct) / 100;
        const int emptyH = barH - fillH;

        if (emptyH > 0) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
            displayCanvasSetAlpha(canvas, warn ? 220 : 128);
            displayCanvasFillRect(canvas, barX, barY, barW, emptyH);
        }

        displayCanvasSetAlpha(canvas, 255);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, barX, barY, barW, barH);
        if (fillH > 2) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasFillRect(canvas, barX + 1, barY + barH - fillH, MAX(1, barW - 2), fillH - 1);
        }
        break;
    }

    case OSD_GFX_BATTERY_HORIZONTAL_BAR: {
        const int px = constrain((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u), 2, (int)canvas->width - 28);
        const int py = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - 14);
        const int barW = MAX(24, (int)(canvas->width / 5u));
        const int barH = MAX(10, (int)(canvas->gridElementHeight - 4u));
        gfxDrawHorizontalBatteryBar(canvas, px, py, barW, barH, pct);
        break;
    }

    case OSD_GFX_BATTERY_CENTER_ARC:
        gfxDrawBatteryCenterArcRange(canvas, tel, 0, 12);
        break;

    case OSD_GFX_BATTERY_RETURN_MARGIN: {
        const int px = constrain((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u), 2, (int)canvas->width - 36);
        const int py = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - 18);
        const int barW = MAX(30, (int)(canvas->width / 4u));
        const int barH = 7;

        // Top bar: remaining battery capacity %
        gfxDrawHorizontalBatteryBar(canvas, px, py, barW, barH, pct);

        // Bottom advisory bar: estimated return-home energy + reserve threshold marker
        const int8_t margin = tel->hasGpsHome
            ? osdGraphicsComputeReturnMarginPct(tel->batteryPercent, tel->homeDistanceM,
                                                tel->mahPerKm, tel->batteryCapMah, OSD_GFX_RETURN_RESERVE_PCT)
            : OSD_GFX_RETURN_MARGIN_INVALID;
        if (margin != OSD_GFX_RETURN_MARGIN_INVALID) {
            const int reqPct = constrain(pct - (int)margin, 0, 100);
            const int reqW = ((barW - 2) * reqPct) / 100;
            const int y2 = py + barH + 2;
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
            displayCanvasSetAlpha(canvas, 128);
            displayCanvasFillRect(canvas, px, y2, barW, 5);
            displayCanvasSetAlpha(canvas, 255);
            displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasStrokeRect(canvas, px, y2, barW, 5);
            if (reqW > 0) {
                if (margin < 0) {
                    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
                    displayCanvasSetAlpha(canvas, 255);
                } else {
                    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
                    displayCanvasSetAlpha(canvas, 140);
                }
                displayCanvasFillRect(canvas, px + 1, y2 + 1, reqW, 3);
                displayCanvasSetAlpha(canvas, 255);
            }
            // Reserve tick at 15%
            const int resX = px + 1 + (((barW - 2) * (int)OSD_GFX_RETURN_RESERVE_PCT) / 100);
            displayCanvasMoveToPoint(canvas, resX, y2);
            displayCanvasStrokeLineToPoint(canvas, resX, y2 + 4);
        }
        break;
    }

    case OSD_GFX_BATTERY_SAG_BAR: {
        // Horizontal battery bar with sag-nadir notch and recovery strip beneath
        const int barW = 32;
        const int barH = 9;
        const int px = constrain(((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u)) & ~3, 4, (int)canvas->width - barW - 4);
        const int py = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - 19);
        gfxDrawHorizontalBatteryBar(canvas, px, py, barW, barH, pct);

        const int sagPct = constrain((int)tel->batterySagPct, 0, pct);
        const int sagX = px + 1 + (((barW - 2) * sagPct) / 100);
        // High-contrast sag nadir marker cutting into the live fill
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasMoveToPoint(canvas, sagX, py + 1);
        displayCanvasStrokeLineToPoint(canvas, sagX, py + barH - 2);

        // Recovery bar beneath showing sag floor (solid) vs current recovered voltage (frosted)
        const int y2 = py + barH + 2;
        const int fillW = ((barW - 2) * pct) / 100;
        const int sagW = ((barW - 2) * sagPct) / 100;
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasSetAlpha(canvas, 85);
        displayCanvasFillRect(canvas, px, y2, barW, 5);
        displayCanvasSetAlpha(canvas, 255);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, px, y2, barW, 5);
        if (fillW > 0) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasSetAlpha(canvas, 140);
            displayCanvasFillRect(canvas, px + 1, y2 + 1, fillW, 3);
            displayCanvasSetAlpha(canvas, 255);
        }
        if (sagW > 0) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasFillRect(canvas, px + 1, y2 + 1, sagW, 3);
        }
        break;
    }

    case OSD_GFX_BATTERY_OFF:
    default:
        break;
    }
}

static void gfxDrawLinkQuality(displayCanvas_t *canvas,
                               osdGfxLqStyle_e style,
                               uint8_t elemPosX,
                               uint8_t elemPosY,
                               const osdGraphicsTelemetry_t *tel)
{
    const int pct = constrain((int)tel->linkQualityPct, 0, 100);
    const bool warn = tel->linkQualityWarning;

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetColorInversion(canvas, warn && tel->blinkPhase);

    if (style == OSD_GFX_LQ_PERIPHERAL_BAR) {
        // Right-edge 4-px aligned peripheral bar (fast single-byte column fills on AT7456E)
        const int barW = 4;
        const int barX = (int)canvas->width - 8;
        const int barH = (int)((canvas->height * 55u) / 100u);
        const int barY = (int)((canvas->height - (uint16_t)barH) / 2u);
        const int fillH = (barH * pct) / 100;
        const int emptyH = barH - fillH;

        if (emptyH > 0) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
            displayCanvasSetAlpha(canvas, warn ? 220 : 128);
            displayCanvasFillRect(canvas, barX, barY, barW, emptyH);
        }

        displayCanvasSetAlpha(canvas, 255);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, barX, barY, barW, barH);
        if (fillH > 2) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasFillRect(canvas, barX + 1, barY + barH - fillH, MAX(1, barW - 2), fillH - 1);
        }
    } else if (style == OSD_GFX_LQ_HORIZONTAL_BAR) {
        const int px = (int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u);
        const int py = (int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u);
        const int barW = MAX(20, (int)(canvas->width / 6u));
        const int barH = MAX(8, (int)(canvas->gridElementHeight / 2u));
        const int fillW = ((barW - 2) * pct) / 100;

        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasFillRect(canvas, px, py + 4, barW, barH);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, px, py + 4, barW, barH);
        if (fillW > 0) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasFillRect(canvas, px + 1, py + 5, fillW, MAX(1, barH - 2));
        }
    } else if (style == OSD_GFX_LQ_SPARKLINE) {
        // 32-sample rolling LQ waveform with alarm threshold tick (4-px aligned smoked glass)
        const int boxW = 32;
        const int boxH = 26;
        const int px = constrain(((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u)) & ~3, 4, (int)canvas->width - boxW - 4);
        const int py = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - boxH - 2);
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasSetAlpha(canvas, 85);
        displayCanvasFillRect(canvas, px, py, boxW, boxH);
        displayCanvasSetAlpha(canvas, 255);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, px, py, boxW, boxH);

        // Subtle alarm threshold marker on left/right edges (configured LQ alarm)
        const int alarmPct = constrain((int)tel->linkQualityAlarmPct, 0, 100);
        const int alarmY = py + boxH - 2 - (((boxH - 5) * alarmPct) / 100);
        displayCanvasSetPixel(canvas, px + 1, alarmY, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasSetPixel(canvas, px + boxW - 2, alarmY, DISPLAY_CANVAS_COLOR_WHITE);

        const uint8_t count = MIN(tel->lqHistoryCount, (uint8_t)OSD_GFX_HISTORY_LEN);
        const int plotH = boxH - 5;
        if (count > 0u) {
            for (uint8_t i = 0; i < count; i++) {
                const uint8_t v = MIN(tel->lqHistory[i], 100u);
                const int sx = px + boxW - (int)count + (int)i;
                if (sx <= px || sx >= px + boxW - 1) {
                    continue;
                }
                const int sy = py + boxH - 3 - (((int)v * plotH * 41) >> 12);
                displayCanvasSetPixel(canvas, sx, sy, DISPLAY_CANVAS_COLOR_WHITE);
                displayCanvasSetPixel(canvas, sx, sy + 1, DISPLAY_CANVAS_COLOR_WHITE);
            }
        }
    }
}

static void gfxDrawThrottle(displayCanvas_t *canvas,
                            osdGfxThrottleStyle_e style,
                            uint8_t elemPosX,
                            uint8_t elemPosY,
                            const osdGraphicsTelemetry_t *tel)
{
    if (style == OSD_GFX_THROTTLE_SPARKLINE) {
        // 32-sample rolling throttle oscilloscope (4-px aligned smoked-glass box)
        const int boxW = 32;
        const int boxH = 30;
        const int px = constrain(((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u)) & ~3, 4, (int)canvas->width - boxW - 4);
        const int py = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - boxH - 2);
        displayCanvasResetDrawingState(canvas);
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasSetAlpha(canvas, 85);
        displayCanvasFillRect(canvas, px, py, boxW, boxH);
        displayCanvasSetAlpha(canvas, 255);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, px, py, boxW, boxH);

        const int plotH = boxH - 5;
        const int peakY = py + boxH - 3 - (((int)constrain((int)tel->throttlePeakPct, 0, 100) * plotH) / 100);
        displayCanvasFillRect(canvas, px + boxW - 4, peakY, 3, 2);

        const uint8_t count = MIN(tel->throttleHistoryCount, (uint8_t)OSD_GFX_HISTORY_LEN);
        if (count > 0u) {
            for (uint8_t i = 0; i < count; i++) {
                const uint8_t v = MIN(tel->throttleHistory[i], 100u);
                const int sx = px + boxW - (int)count + (int)i;
                if (sx <= px || sx >= px + boxW - 1) {
                    continue;
                }
                const int sy = py + boxH - 3 - (((int)v * plotH * 41) >> 12);
                displayCanvasSetPixel(canvas, sx, sy, DISPLAY_CANVAS_COLOR_WHITE);
                displayCanvasSetPixel(canvas, sx, sy + 1, DISPLAY_CANVAS_COLOR_WHITE);
            }
        }
        return;
    }

    if (style == OSD_GFX_THROTTLE_MOTORS) {
        // 2x2 Quad-X 4-motor live output monitor:
        // top-left=M4(FL), top-right=M2(FR), bottom-left=M3(RL), bottom-right=M1(RR)
        const int boxW = 20;
        const int boxH = 42;
        const int px = constrain(((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u)) & ~3, 4, (int)canvas->width - boxW - 4);
        const int py = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - boxH - 2);
        const int midX = px + boxW / 2;
        const int midY = py + boxH / 2;
        displayCanvasResetDrawingState(canvas);
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasSetAlpha(canvas, 85);
        displayCanvasFillRect(canvas, px, py, boxW, boxH);
        displayCanvasSetAlpha(canvas, 255);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeRect(canvas, px, py, boxW, boxH);

        static const uint8_t quadIdx[4] = { 3, 1, 2, 0 }; // FL=M4, FR=M2, RL=M3, RR=M1
        const int barMaxH = 16;
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        for (int q = 0; q < 4; q++) {
            const int pct = constrain((int)tel->motorPct[quadIdx[q]], 0, 100);
            const int bx = (q & 1) ? (midX + 2) : (px + 3);
            const int baseY = (q < 2) ? (midY - 2) : (py + boxH - 3);
            const int h = MAX(2, (barMaxH * pct) / 100);
            displayCanvasFillRect(canvas, bx, baseY - h, 5, h);
        }
        return;
    }

    const int pct = constrain((int)tel->throttlePct, 0, 100);
    const int peak = constrain((int)tel->throttlePeakPct, pct, 100);
    const int px = constrain(((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u)) & ~3, 4, (int)canvas->width - 8);
    const int barW = 4;
    const int barH = MAX(32, (int)(canvas->height / 4u));
    const int py = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) - barH / 2, 4, (int)canvas->height - barH - 4);
    const int fillH = ((barH - 2) * pct) / 100;
    const int emptyH = barH - fillH;
    const int peakY = py + barH - 1 - (((barH - 2) * peak) / 100);

    displayCanvasResetDrawingState(canvas);
    if (emptyH > 0) {
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasSetAlpha(canvas, 140);
        displayCanvasFillRect(canvas, px, py, barW, emptyH);
    }

    displayCanvasSetAlpha(canvas, 255);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasStrokeRect(canvas, px, py, barW, barH);

    if (fillH > 0) {
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasFillRect(canvas, px + 1, py + barH - 1 - fillH, barW - 2, fillH);
    }
    if (peak > pct) {
        displayCanvasMoveToPoint(canvas, px + 1, peakY);
        displayCanvasStrokeLineToPoint(canvas, px + barW - 2, peakY);
    }
}

static void gfxDrawAhiShadedBand(displayCanvas_t *canvas,
                                 const osdGraphicsConfig_t *cfg,
                                 const osdGraphicsTelemetry_t *tel,
                                 uint8_t bandIdx,
                                 uint8_t bandCount)
{
    if (cfg->ahi_style != OSD_GFX_AHI_SHADED_GROUND || bandCount == 0u || bandIdx >= bandCount) {
        return;
    }

    const int cx = (int)(canvas->width / 2u);
    const int cy = (int)(canvas->height / 2u);
    // Align box walls to 4-px byte boundaries so native 0xEE smoked rows avoid Bayer edge reads.
    const int boxW = (int)((canvas->width * 56u) / 100u) & ~3;
    const int boxH = (int)((canvas->height * 56u) / 100u);
    const int clipX = (cx - boxW / 2) & ~3;
    const int clipY = cy - boxH / 2;

    const float fovDeg = (float)constrain((int)cfg->ahi_fov_deg, OSD_GFX_FOV_MIN_DEG, OSD_GFX_FOV_MAX_DEG);
    const float pxPerDegY = (float)canvas->height / fovDeg;
    const float effPitchDeg = osdGraphicsComputeCameraPitchDeg(tel->pitchDeg, cfg->ahi_camera_uptilt, tel->ahInvert, tel->ahMaxPitchDeg);
    const float rollLimit = (tel->ahMaxRollDeg > 0) ? (float)tel->ahMaxRollDeg : 180.0f;
    const float rollSign = tel->ahInvert ? -1.0f : 1.0f;
    const float rollDeg = constrainf(tel->rollDeg * rollSign, -rollLimit, rollLimit);
    const float rollRad = DEGREES_TO_RADIANS(rollDeg);
    const float cosR = cos_approx(rollRad);
    const float sinR = sin_approx(rollRad);
    const float aspect = gfxAspectY(canvas);

    const float pitchShiftY = -effPitchDeg * pxPerDegY;
    const float hcx = (float)cx + sinR * (pitchShiftY / aspect);
    const float hcy = (float)cy + cosR * pitchShiftY;

    const int bandStart = clipY + (boxH * (int)bandIdx) / (int)bandCount;
    const int bandEnd = clipY + (boxH * (int)(bandIdx + 1u)) / (int)bandCount;
    const int xEnd = clipX + boxW;

    displayCanvasResetDrawingState(canvas);
    displayCanvasClipToRect(canvas, clipX, bandStart, boxW, bandEnd - bandStart);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetAlpha(canvas, 85); // 33% micro-alpha smoked glass on AT7456E

    const float nx = sinR * aspect;
    const float ny = cosR;
    if (fabsf(nx) < 0.001f) {
        if (ny >= 0.0f) {
            const int y0 = MAX(bandStart, gfxRound(hcy));
            if (y0 < bandEnd) {
                displayCanvasFillRect(canvas, clipX, y0, boxW, bandEnd - y0);
            }
        } else {
            const int y1 = MIN(bandEnd, gfxRound(hcy));
            if (y1 > bandStart) {
                displayCanvasFillRect(canvas, clipX, bandStart, boxW, y1 - bandStart);
            }
        }
        return;
    }

    const float slopeXPerY = -ny / nx;
    float xCross = hcx + ((float)bandStart - hcy) * slopeXPerY;
    // Snap slanted horizon edge to 4-px byte boundaries inside [clipX, xEnd] so
    // native 0xEE smoked glass avoids per-pixel Bayer dithering and batches ~4x more rows.
    int runStart = bandStart;
    int edge = constrain((gfxRound(xCross) + 2) & ~3, clipX, xEnd);
    for (int y = bandStart; y < bandEnd; y++) {
        xCross += slopeXPerY;
        const int nextEdge = constrain((gfxRound(xCross) + 2) & ~3, clipX, xEnd);
        if (nextEdge == edge && y + 1 < bandEnd) {
            continue;
        }
        const int x0 = nx > 0.0f ? edge : clipX;
        const int x1 = nx > 0.0f ? xEnd : edge;
        if (x1 > x0) {
            displayCanvasFillRect(canvas, x0, runStart, x1 - x0, y + 1 - runStart);
        }
        runStart = y + 1;
        edge = nextEdge;
    }
}

static void gfxDrawAhiFighterBankArc(displayCanvas_t *canvas, const osdGraphicsTelemetry_t *tel)
{
    // Upper bank-angle sky arc spanning -45..+45 deg in 15-deg Q7 LUT steps
    static const int16_t bankSin[7] = { -91, -64, -33, 0, 33, 64, 91 };
    static const int16_t bankCos[7] = {  91, 111, 124, 128, 124, 111, 91 };
    const int cx = (int)(canvas->width / 2u);
    const int cy = (int)(canvas->height / 2u);
    const int rx = 26;
    const int ry = 50;

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);

    for (int i = 0; i < 6; i++) {
        const int x0 = cx + ((rx * bankSin[i]) >> 7);
        const int y0 = cy - ((ry * bankCos[i]) >> 7);
        const int x1 = cx + ((rx * bankSin[i + 1]) >> 7);
        const int y1 = cy - ((ry * bankCos[i + 1]) >> 7);
        displayCanvasMoveToPoint(canvas, x0, y0);
        displayCanvasStrokeLineToPoint(canvas, x1, y1);
    }
    // Crisp radial ticks at -45, -30, -15, 0, +15, +30, +45 deg
    for (int i = 0; i < 7; i++) {
        const int inner = (i == 3) ? 6 : ((i == 1 || i == 5) ? 4 : 3);
        const int x0 = cx + (((rx - inner / 2) * bankSin[i]) >> 7);
        const int y0 = cy - (((ry - inner) * bankCos[i]) >> 7);
        const int x1 = cx + ((rx * bankSin[i]) >> 7);
        const int y1 = cy - ((ry * bankCos[i]) >> 7);
        displayCanvasMoveToPoint(canvas, x0, y0);
        displayCanvasStrokeLineToPoint(canvas, x1, y1);
    }
    // Moving bank-angle pointer triangle along the inside of the sky arc
    const float rollDeg = constrainf(tel->rollDeg * (tel->ahInvert ? -1.0f : 1.0f), -45.0f, 45.0f);
    const float rad = DEGREES_TO_RADIANS(rollDeg);
    const int px = cx + gfxRound(sin_approx(rad) * (float)(rx - 3));
    const int py = cy - gfxRound(cos_approx(rad) * (float)(ry - 7));
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasFillTriangle(canvas, px, py - 3, px - 2, py + 2, px + 2, py + 2);
}

static void gfxDrawAhiFighterVarioFpm(displayCanvas_t *canvas, const osdGraphicsTelemetry_t *tel)
{
    const int cx = (int)(canvas->width / 2u);
    const int cy = (int)(canvas->height / 2u);

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasSetLineOutlineColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);

    // Compact Flight Path Marker / Velocity Vector (-o-) drifting with climb/sink and yaw slip
    const int fpmX = constrain(cx + gfxRound(constrainf(tel->yawRateDegS / 12.0f, -14.0f, 14.0f)), cx - 18, cx + 18);
    const int fpmY = constrain(cy - gfxRound(constrainf((float)tel->varioCms / 25.0f, -22.0f, 22.0f)), cy - 28, cy + 28);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasFillRect(canvas, fpmX - 2, fpmY - 3, 5, 7);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasStrokeRect(canvas, fpmX - 2, fpmY - 3, 5, 7);
    gfxDrawThickLine(canvas, fpmX - 6, fpmY, fpmX - 2, fpmY);
    gfxDrawThickLine(canvas, fpmX + 3, fpmY, fpmX + 7, fpmY);
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
    displayCanvasMoveToPoint(canvas, fpmX, fpmY - 6);
    displayCanvasStrokeLineToPoint(canvas, fpmX, fpmY - 3);

    // Right-flank vertical climb/sink variometer tape (center zero tick, +/-400 cm/s)
    const int vx = (cx + 38) & ~3;
    const int vHalf = 34;
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetAlpha(canvas, 85);
    displayCanvasFillRect(canvas, vx, cy - vHalf, 4, vHalf * 2 + 1);
    displayCanvasSetAlpha(canvas, 255);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasMoveToPoint(canvas, vx, cy - vHalf);
    displayCanvasStrokeLineToPoint(canvas, vx + 3, cy - vHalf);
    displayCanvasMoveToPoint(canvas, vx, cy);
    displayCanvasStrokeLineToPoint(canvas, vx + 3, cy);
    displayCanvasMoveToPoint(canvas, vx, cy + vHalf);
    displayCanvasStrokeLineToPoint(canvas, vx + 3, cy + vHalf);

    const int vNorm = constrain((int)tel->varioCms, -400, 400);
    const int vBar = (ABS(vNorm) * (vHalf - 1)) / 400;
    if (vBar > 0) {
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        if (vNorm > 0) {
            displayCanvasFillRect(canvas, vx + 1, cy - vBar, 2, vBar);
        } else {
            displayCanvasFillRect(canvas, vx + 1, cy + 1, 2, vBar);
        }
    }
}

static void gfxDrawArtificialHorizonLines(displayCanvas_t *canvas,
                                          const osdGraphicsConfig_t *cfg,
                                          const osdGraphicsTelemetry_t *tel,
                                          bool drawHorizon,
                                          int ladderDegMin,
                                          int ladderDegMax)
{
    const osdGfxAhiStyle_e style = (osdGfxAhiStyle_e)cfg->ahi_style;
    if (style == OSD_GFX_AHI_OFF) {
        return;
    }

    if (style == OSD_GFX_AHI_FIGHTER_HUD) {
        if (!drawHorizon && ladderDegMin < 0) {
            gfxDrawAhiFighterBankArc(canvas, tel);
            return;
        }
        if (!drawHorizon && ladderDegMin > 0) {
            gfxDrawAhiFighterVarioFpm(canvas, tel);
            return;
        }
    }

    const int cx = (int)(canvas->width / 2u);
    const int cy = (int)(canvas->height / 2u);
    // Align box walls to 4-px byte boundaries so native 0xEE smoked rows avoid Bayer edge reads.
    const int boxW = (int)((canvas->width * 56u) / 100u) & ~3;
    const int boxH = (int)((canvas->height * 56u) / 100u);
    const int clipX = (cx - boxW / 2) & ~3;
    const int clipY = cy - boxH / 2;

    const float fovDeg = (float)constrain((int)cfg->ahi_fov_deg, OSD_GFX_FOV_MIN_DEG, OSD_GFX_FOV_MAX_DEG);
    const float pxPerDegY = (float)canvas->height / fovDeg;
    const float effPitchDeg = osdGraphicsComputeCameraPitchDeg(tel->pitchDeg, cfg->ahi_camera_uptilt, tel->ahInvert, tel->ahMaxPitchDeg);
    const float rollLimit = (tel->ahMaxRollDeg > 0) ? (float)tel->ahMaxRollDeg : 180.0f;
    const float rollSign = tel->ahInvert ? -1.0f : 1.0f;
    const float rollDeg = constrainf(tel->rollDeg * rollSign, -rollLimit, rollLimit);
    const float rollRad = DEGREES_TO_RADIANS(rollDeg);
    const float cosR = cos_approx(rollRad);
    const float sinR = sin_approx(rollRad);
    const float aspect = gfxAspectY(canvas);

    // Horizon center shifted along screen vertical by camera-compensated pitch
    const float pitchShiftY = -effPitchDeg * pxPerDegY;
    const float hcx = (float)cx + sinR * (pitchShiftY / aspect);
    const float hcy = (float)cy + cosR * pitchShiftY;

    displayCanvasResetDrawingState(canvas);
    displayCanvasClipToRect(canvas, clipX, clipY, boxW, boxH);

    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasSetLineOutlineColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM);

    const float halfLen = (float)(boxW / 2 - 4);
    const float gap = (style == OSD_GFX_AHI_MINIMAL_WINGS || style == OSD_GFX_AHI_FIGHTER_HUD) ? (halfLen * 0.40f) : 0.0f;

    if (drawHorizon) {
        if (style == OSD_GFX_AHI_MINIMAL_WINGS || style == OSD_GFX_AHI_FIGHTER_HUD) {
            const int lx0 = gfxRound(hcx - cosR * halfLen);
            const int ly0 = gfxRound(hcy + sinR * halfLen * aspect);
            const int lx1 = gfxRound(hcx - cosR * gap);
            const int ly1 = gfxRound(hcy + sinR * gap * aspect);
            gfxDrawThickLine(canvas, lx0, ly0, lx1, ly1);

            const int rx0 = gfxRound(hcx + cosR * gap);
            const int ry0 = gfxRound(hcy - sinR * gap * aspect);
            const int rx1 = gfxRound(hcx + cosR * halfLen);
            const int ry1 = gfxRound(hcy - sinR * halfLen * aspect);
            gfxDrawThickLine(canvas, rx0, ry0, rx1, ry1);

            if (style == OSD_GFX_AHI_FIGHTER_HUD) {
                // Ground-side downward wingtips give instant upright vs inverted spatial awareness
                const int gxL = gfxRound(sinR * 5.0f);
                const int gyL = gfxRound(cosR * 10.0f);
                displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
                displayCanvasMoveToPoint(canvas, lx0, ly0);
                displayCanvasStrokeLineToPoint(canvas, lx0 + gxL, ly0 + gyL);
                displayCanvasMoveToPoint(canvas, rx1, ry1);
                displayCanvasStrokeLineToPoint(canvas, rx1 + gxL, ry1 + gyL);
            }
        } else {
            const int x0 = gfxRound(hcx - cosR * halfLen);
            const int y0 = gfxRound(hcy + sinR * halfLen * aspect);
            const int x1 = gfxRound(hcx + cosR * halfLen);
            const int y1 = gfxRound(hcy - sinR * halfLen * aspect);
            gfxDrawThickLine(canvas, x0, y0, x1, y1);
        }
    }

    // Pitch ladder rungs at +/-10 deg and +/-20 deg
    if (ladderDegMin <= ladderDegMax && (style == OSD_GFX_AHI_PITCH_LADDER || style == OSD_GFX_AHI_SHADED_GROUND)) {
        const float rungHalf = halfLen * 0.45f;
        const float rungGap = halfLen * 0.18f;
        for (int deg = ladderDegMin; deg <= ladderDegMax; deg += 10) {
            if (deg == 0) {
                continue;
            }
            const float offset = -(float)deg * pxPerDegY;
            const float rcx = hcx + sinR * (offset / aspect);
            const float rcy = hcy + cosR * offset;

            const int lx0 = gfxRound(rcx - cosR * rungHalf);
            const int ly0 = gfxRound(rcy + sinR * rungHalf * aspect);
            const int lx1 = gfxRound(rcx - cosR * rungGap);
            const int ly1 = gfxRound(rcy + sinR * rungGap * aspect);
            gfxDrawThickLine(canvas, lx0, ly0, lx1, ly1);

            const int rx0 = gfxRound(rcx + cosR * rungGap);
            const int ry0 = gfxRound(rcy - sinR * rungGap * aspect);
            const int rx1 = gfxRound(rcx + cosR * rungHalf);
            const int ry1 = gfxRound(rcy - sinR * rungHalf * aspect);
            gfxDrawThickLine(canvas, rx0, ry0, rx1, ry1);
        }
    }
}

static void gfxDrawArtificialHorizon(displayCanvas_t *canvas,
                                     const osdGraphicsConfig_t *cfg,
                                     const osdGraphicsTelemetry_t *tel)
{
    if (cfg->ahi_style == OSD_GFX_AHI_SHADED_GROUND) {
        gfxDrawAhiShadedBand(canvas, cfg, tel, 0u, 1u);
    } else if (cfg->ahi_style == OSD_GFX_AHI_FIGHTER_HUD) {
        gfxDrawAhiFighterBankArc(canvas, tel);
        gfxDrawAhiFighterVarioFpm(canvas, tel);
    }
    gfxDrawArtificialHorizonLines(canvas, cfg, tel, true, -20, 20);
}

static void gfxDrawHomeArrow(displayCanvas_t *canvas,
                             uint8_t elemPosX,
                             uint8_t elemPosY,
                             const osdGraphicsTelemetry_t *tel)
{
    if (!tel->hasGpsHome) {
        return;
    }
    const int cx = constrain((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u) + 6, 10, (int)canvas->width - 10);
    const int cy = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 9, 14, (int)canvas->height - 14);
    const float rad = DEGREES_TO_RADIANS(tel->homeDirectionDeg);
    const float aspect = gfxAspectY(canvas);
    const float s = sin_approx(rad);
    const float c = cos_approx(rad);

    // Direct vertex rotation (skips CTM matrix multiplies and black outline pass; ~4x faster)
    const int tipX   = cx + gfxRound(s * 6.0f);
    const int tipY   = cy - gfxRound(c * 6.0f * aspect);
    const int notchX = cx - gfxRound(s * 2.0f);
    const int notchY = cy + gfxRound(c * 2.0f * aspect);
    const int rx     = cx + gfxRound((4.0f * c - 5.0f * s));
    const int ry     = cy + gfxRound((4.0f * s + 5.0f * c) * aspect);
    const int lx     = cx + gfxRound((-4.0f * c - 5.0f * s));
    const int ly     = cy + gfxRound((-4.0f * s + 5.0f * c) * aspect);

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasFillTriangle(canvas, tipX, tipY, rx, ry, notchX, notchY);
    displayCanvasFillTriangle(canvas, tipX, tipY, notchX, notchY, lx, ly);
}

static void gfxDrawCompassTape(displayCanvas_t *canvas,
                               uint8_t elemPosX,
                               uint8_t elemPosY,
                               const osdGraphicsTelemetry_t *tel)
{
    const int tapeW = MAX(40, (int)(canvas->width / 2u));
    const int cx = constrain((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u) + tapeW / 2,
                             tapeW / 2 + 2, (int)canvas->width - tapeW / 2 - 2);
    const int yTop = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - 24);
    const int x0 = cx - tapeW / 2;

    displayCanvasResetDrawingState(canvas);
    displayCanvasClipToRect(canvas, x0, yTop, tapeW, 26);

    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasFillRect(canvas, x0, yTop + 18, tapeW, 2);

    // 1 pixel = 2 degrees -> visible span = tapeW * 2 deg (step directly by 15 deg!)
    const int hdgDeg = (gfxRound(tel->headingDeg) % 360 + 360) % 360;
    const int halfSpanDeg = tapeW;
    const int firstDeg = ((hdgDeg - halfSpanDeg + 360 + 14) / 15) * 15;
    const int endDeg = hdgDeg + halfSpanDeg + 360;
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
    for (int rawDeg = firstDeg; rawDeg <= endDeg; rawDeg += 15) {
        const int offsetDeg = rawDeg - (hdgDeg + 360);
        const int tx = cx + offsetDeg / 2;
        if (tx < x0 || tx >= x0 + tapeW) {
            continue;
        }
        const int deg = rawDeg % 360;
        const bool cardinal = ((deg % 90) == 0);
        const int tickH = cardinal ? 4 : 3;
        displayCanvasMoveToPoint(canvas, tx, yTop + 18 - tickH);
        displayCanvasStrokeLineToPoint(canvas, tx, yTop + 18);
        if (cardinal && tx >= x0 + 3 && tx <= x0 + tapeW - 4) {
            static const char cardinals[4] = { 'N', 'E', 'S', 'W' };
            displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM);
            displayCanvasDrawCharacter(canvas, tx - 2, yTop + 1, (uint16_t)cardinals[deg / 90], (displayCanvasBitmapOption_t)0);
            displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
        }
    }

    // Home-bearing marker caret along the compass baseline when GPS home is valid
    if (tel->hasGpsHome) {
        const int hx = constrain(cx + gfxRound(tel->homeDirectionDeg * 0.5f), x0 + 2, x0 + tapeW - 3);
        displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasFillTriangle(canvas, hx, yTop + 13, hx - 2, yTop + 17, hx + 2, yTop + 17);
    }

    // Center lubber caret pointing up cleanly below the baseline
    displayCanvasMoveToPoint(canvas, cx - 2, yTop + 24);
    displayCanvasStrokeLineToPoint(canvas, cx, yTop + 21);
    displayCanvasStrokeLineToPoint(canvas, cx + 2, yTop + 24);
}

static void gfxDrawRadarLabel(displayCanvas_t *canvas, int cx, int cy, int ry, const osdGraphicsTelemetry_t *tel)
{
    // Compact outlined auto-range label below radar ring when room permits
    if (cy + ry + 16 < (int)canvas->height) {
        const uint16_t rangeInt = osdGraphicsSelectRadarRangeM(tel->homeDistanceM);
        const char *label = (rangeInt <= 100u) ? "100M" : ((rangeInt <= 500u) ? "500M" : ((rangeInt <= 2000u) ? "2KM" : "5KM"));
        displayCanvasCtmReset(canvas);
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM);
        displayCanvasSetLineOutlineColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
        displayCanvasDrawString(canvas, cx - 10, cy + ry + 2, label, (displayCanvasBitmapOption_t)0);
    }
}

enum {
    GFX_RADAR_ALL = 0,
    GFX_RADAR_MARKERS = 23,
    GFX_RADAR_FILL = 33,
    GFX_RADAR_RINGS,
    GFX_RADAR_LABEL,
};

static void gfxDrawHomeRadar(displayCanvas_t *canvas,
                             osdGfxRadarStyle_e style,
                             uint8_t elemPosX,
                             uint8_t elemPosY,
                             const osdGraphicsTelemetry_t *tel,
                             uint8_t part,
                             bool reduced)
{
    if (!tel->hasGpsHome) {
        return;
    }

    const int rx = MAX(10, (int)(canvas->width / 10u));
    const int ry = MAX(18, gfxRound((float)rx * gfxAspectY(canvas)));
    const int cx = constrain((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u) + rx, rx + 3, (int)canvas->width - rx - 3);
    const int cy = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + ry, ry + 3, (int)canvas->height - ry - 3);

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    if (part == GFX_RADAR_ALL || part == GFX_RADAR_FILL) {
        displayCanvasSetAlpha(canvas, 85); // 33% smoked glass radar backdrop
        displayCanvasFillEllipseInRect(canvas, cx - rx, cy - ry, rx * 2, ry * 2);
        displayCanvasSetAlpha(canvas, 255);
        if (part == GFX_RADAR_FILL) {
            return;
        }
    }
    if (part == GFX_RADAR_ALL || part == GFX_RADAR_RINGS) {
        displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
        displayCanvasStrokeEllipseInRect(canvas, cx - rx, cy - ry, rx * 2, ry * 2);
        if (!reduced) {
            // Fast 12-point solid-white half-range radial ring pips (replaces slow Bayer-dithered gray ellipse)
            static const int8_t pipSin[12] = { 0, 64, 111, 127, 111, 64, 0, -64, -111, -127, -111, -64 };
            static const int8_t pipCos[12] = { 127, 111, 64, 0, -64, -111, -127, -111, -64, 0, 64, 111 };
            const int hrx = rx / 2;
            const int hry = ry / 2;
            for (int i = 0; i < 12; i++) {
                const int px = cx + ((hrx * (int)pipSin[i]) >> 7);
                const int py = cy - ((hry * (int)pipCos[i]) >> 7);
                displayCanvasSetPixel(canvas, px, py, DISPLAY_CANVAS_COLOR_WHITE);
                displayCanvasSetPixel(canvas, px, py + 1, DISPLAY_CANVAS_COLOR_WHITE);
            }
        }
        if (part == GFX_RADAR_RINGS) {
            return;
        }
    }
    if (part == GFX_RADAR_LABEL) {
        gfxDrawRadarLabel(canvas, cx, cy, ry, tel);
        return;
    }
    const float rangeM = (float)osdGraphicsSelectRadarRangeM(tel->homeDistanceM);
    const bool headingUp = (style == OSD_GFX_RADAR_HEADING_UP);
    const float hdgRad = DEGREES_TO_RADIANS(tel->headingDeg);
    const float rotH = headingUp ? hdgRad : 0.0f;
    const float cosRot = cos_approx(rotH);
    const float sinRot = sin_approx(rotH);

    // North tick on outer ring (heading-up rotates world CCW by heading)
    const int nx = cx + gfxRound(-sinRot * (float)(rx - 1));
    const int ny = cy - gfxRound(cosRot * (float)(ry - 1));
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasFillRect(canvas, nx - 1, ny - 1, 2, 3);

    // Relative home marker (in craft-centered coordinates)
    // homeDirectionDeg is relative to craft nose; in north-up, add headingDeg.
    const float homeAngleRad = headingUp
        ? DEGREES_TO_RADIANS(tel->homeDirectionDeg)
        : DEGREES_TO_RADIANS(tel->headingDeg + tel->homeDirectionDeg);
    const float normDist = constrainf((float)tel->homeDistanceM / rangeM, 0.0f, 0.92f);
    const int hx = cx + gfxRound(sin_approx(homeAngleRad) * normDist * (float)rx);
    const int hy = cy - gfxRound(cos_approx(homeAngleRad) * normDist * (float)ry);

    if (!reduced) {
        // Breadcrumb trail (recent points in meters relative to home -> convert to craft-relative)
        const float craftEastM = -sin_approx(DEGREES_TO_RADIANS(tel->headingDeg + tel->homeDirectionDeg)) * (float)tel->homeDistanceM;
        const float craftNorthM = -cos_approx(DEGREES_TO_RADIANS(tel->headingDeg + tel->homeDirectionDeg)) * (float)tel->homeDistanceM;
        for (uint8_t i = 0; i < tel->radarTrailCount && i < OSD_GFX_RADAR_TRAIL_MAX; i++) {
            const float relE = (float)tel->radarTrail[i].eastM - craftEastM;
            const float relN = (float)tel->radarTrail[i].northM - craftNorthM;
            const float rotE = relE * cosRot - relN * sinRot;
            const float rotN = relE * sinRot + relN * cosRot;
            const int px = cx + gfxRound((rotE / rangeM) * (float)rx);
            const int py = cy - gfxRound((rotN / rangeM) * (float)ry);
            displayCanvasSetPixel(canvas, px, py, DISPLAY_CANVAS_COLOR_WHITE);
        }
    }

    // Home marker box at (hx, hy)
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasFillStrokeRect(canvas, hx - 1, hy - 2, 3, 5);

    // Craft marker at radar center (direct rotation avoids CTM matrix overhead)
    const float cs = headingUp ? 0.0f : sin_approx(hdgRad);
    const float cc = headingUp ? 1.0f : cos_approx(hdgRad);
    const float aspect = gfxAspectY(canvas);
    const int tipX = cx + gfxRound(cs * 3.0f);
    const int tipY = cy - gfxRound(cc * 3.0f * aspect);
    const int rX = cx + gfxRound(2.0f * cc - 3.0f * cs);
    const int rY = cy + gfxRound((2.0f * cs + 3.0f * cc) * aspect);
    const int lX = cx + gfxRound(-2.0f * cc - 3.0f * cs);
    const int lY = cy + gfxRound((-2.0f * cs + 3.0f * cc) * aspect);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasFillTriangle(canvas, tipX, tipY, rX, rY, lX, lY);

    if (part == GFX_RADAR_ALL) {
        gfxDrawRadarLabel(canvas, cx, cy, ry, tel);
    }
}

static void gfxDrawStickOverlay(displayCanvas_t *canvas,
                                osdGfxSticksStyle_e style,
                                bool isLeft,
                                uint8_t elemPosX,
                                uint8_t elemPosY,
                                const osdGraphicsTelemetry_t *tel)
{
    const int boxW = MAX(16, (int)((canvas->width / 7u) & ~3u));
    const int boxH = MAX(24, gfxRound((float)boxW * gfxAspectY(canvas)));
    const int x0 = constrain(((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u)) & ~3, 4, (int)canvas->width - boxW - 4);
    const int y0 = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 2, 2, (int)canvas->height - boxH - 2);
    const int cx = x0 + boxW / 2;
    const int cy = y0 + boxH / 2;

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetAlpha(canvas, 85);
    displayCanvasFillRect(canvas, x0, y0, boxW, boxH);

    displayCanvasSetAlpha(canvas, 255);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasStrokeRect(canvas, x0, y0, boxW, boxH);

    // Center crosshair axes (solid black hits horizontal/vertical fast paths inside smoked box)
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasMoveToPoint(canvas, x0 + 2, cy);
    displayCanvasStrokeLineToPoint(canvas, x0 + boxW - 3, cy);
    displayCanvasMoveToPoint(canvas, cx, y0 + 2);
    displayCanvasStrokeLineToPoint(canvas, cx, y0 + boxH - 3);

    const int halfW = boxW / 2 - 2;
    const int halfH = boxH / 2 - 2;

    // Optional motion trail (2 scanlines tall so dots stay solid on interlaced video)
    if (style == OSD_GFX_STICKS_BOX_TRAIL && tel->stickTrailCount > 0u) {
        const osdGraphicsStickPoint_t *trail = isLeft ? tel->leftStickTrail : tel->rightStickTrail;
        for (uint8_t i = 0; i < tel->stickTrailCount && i < OSD_GFX_STICK_TRAIL_MAX; i++) {
            const int tx = cx + ((int)trail[i].xPct * halfW) / 100;
            const int ty = cy - ((int)trail[i].yPct * halfH) / 100;
            displayCanvasSetPixel(canvas, tx, ty, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasSetPixel(canvas, tx, ty + 1, DISPLAY_CANVAS_COLOR_WHITE);
        }
    }

    // Current stick dot
    const osdGraphicsStickPoint_t pt = isLeft ? tel->leftStick : tel->rightStick;
    const int sx = cx + ((int)constrain(pt.xPct, -100, 100) * halfW) / 100;
    const int sy = cy - ((int)constrain(pt.yPct, -100, 100) * halfH) / 100;
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasFillStrokeRect(canvas, sx - 1, sy - 2, 3, 5);
}

static void gfxDrawFramingGuides(displayCanvas_t *canvas, osdGfxFramingStyle_e style)
{
    const int w = (int)canvas->width;
    const int h = (int)canvas->height;

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);

    if (style == OSD_GFX_FRAMING_THIRDS) {
        const int x1 = w / 3;
        const int x2 = (w * 2) / 3;
        const int y1 = h / 3;
        const int y2 = (h * 2) / 3;
        // Subtle intersection crosses (minimal visual obstruction)
        const int armX = 4;
        const int armY = 7;
        const int xs[2] = { x1, x2 };
        const int ys[2] = { y1, y2 };
        for (int ix = 0; ix < 2; ix++) {
            for (int iy = 0; iy < 2; iy++) {
                displayCanvasMoveToPoint(canvas, xs[ix] - armX, ys[iy]);
                displayCanvasStrokeLineToPoint(canvas, xs[ix] + armX, ys[iy]);
                displayCanvasMoveToPoint(canvas, xs[ix], ys[iy] - armY);
                displayCanvasStrokeLineToPoint(canvas, xs[ix], ys[iy] + armY);
            }
        }
        return;
    }

    // Aspect-ratio letterbox framing guides inside 4:3 (1.333) sensor frame
    // 16:9 (1.778) uses 75% of 4:3 height; 2.39:1 uses 56% of 4:3 height.
    const int activeH = (style == OSD_GFX_FRAMING_16_9) ? ((h * 75) / 100) : ((h * 56) / 100);
    const int marginY = (h - activeH) / 2;
    const int tick = 8;

    displayCanvasSetLineOutlineColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM);

    // Top & bottom framing corner brackets
    displayCanvasMoveToPoint(canvas, 4, marginY);
    displayCanvasStrokeLineToPoint(canvas, 4 + tick, marginY);
    displayCanvasMoveToPoint(canvas, w - 5 - tick, marginY);
    displayCanvasStrokeLineToPoint(canvas, w - 5, marginY);

    displayCanvasMoveToPoint(canvas, 4, h - 1 - marginY);
    displayCanvasStrokeLineToPoint(canvas, 4 + tick, h - 1 - marginY);
    displayCanvasMoveToPoint(canvas, w - 5 - tick, h - 1 - marginY);
    displayCanvasStrokeLineToPoint(canvas, w - 5, h - 1 - marginY);
}

static void gfxDrawLapDeltaBar(displayCanvas_t *canvas,
                               uint8_t elemPosX,
                               uint8_t elemPosY,
                               const osdGraphicsTelemetry_t *tel)
{
    if (!tel->hasLapDelta) {
        return;
    }
    const int barW = MAX(32, (int)(canvas->width / 3u));
    const int barH = 9;
    const int x0 = constrain((int)elemPosX * (int)MAX(canvas->gridElementWidth, 1u), 4, (int)canvas->width - barW - 4);
    const int y0 = constrain((int)elemPosY * (int)MAX(canvas->gridElementHeight, 1u) + 4, 4, (int)canvas->height - barH - 4);
    const int midX = x0 + barW / 2;
    const int halfW = barW / 2 - 2;

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_BLACK);
    displayCanvasSetAlpha(canvas, 128);
    displayCanvasFillRect(canvas, x0, y0, barW, barH);

    displayCanvasSetAlpha(canvas, 255);
    displayCanvasSetStrokeColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
    displayCanvasStrokeRect(canvas, x0, y0, barW, barH);

    // Signed delta clamped to +/-5000 ms (negative = faster -> left solid white; positive = slower -> right gray)
    const int32_t clampedMs = constrain(tel->lapDeltaMs, -5000, 5000);
    const int spanPx = (int)((ABS(clampedMs) * halfW) / 5000);
    if (spanPx > 0) {
        if (clampedMs < 0) {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_WHITE);
            displayCanvasFillRect(canvas, midX - spanPx, y0 + 2, spanPx, barH - 4);
        } else {
            displayCanvasSetFillColor(canvas, DISPLAY_CANVAS_COLOR_GRAY);
            displayCanvasSetGrayLevel(canvas, 170);
            displayCanvasFillRect(canvas, midX + 1, y0 + 2, spanPx, barH - 4);
        }
    }
    // Center zero tick
    displayCanvasMoveToPoint(canvas, midX, y0);
    displayCanvasStrokeLineToPoint(canvas, midX, y0 + barH - 1);
}

bool osdGraphicsRenderElement(displayCanvas_t *canvas,
                              const osdGraphicsConfig_t *cfg,
                              osd_items_e item,
                              uint8_t elemPosX,
                              uint8_t elemPosY,
                              const osdGraphicsTelemetry_t *telemetry)
{
    if (!canvas || !cfg || !cfg->enabled || !telemetry) {
        return false;
    }

    displayCanvasCapabilities_t caps;
    if (!displayCanvasGetCapabilities(canvas, &caps) || !(caps.flags & DISPLAY_CANVAS_CAP_PIXELS)) {
        return false;
    }

    switch (item) {
    case OSD_CROSSHAIRS:
        if (cfg->crosshair_style == OSD_GFX_CROSSHAIR_OFF) {
            return false;
        }
        gfxDrawCrosshair(canvas, (osdGfxCrosshairStyle_e)cfg->crosshair_style, telemetry);
        return true;

    case OSD_MAIN_BATT_USAGE:
        if (cfg->battery_style == OSD_GFX_BATTERY_OFF) {
            return false;
        }
        gfxDrawBattery(canvas, (osdGfxBatteryStyle_e)cfg->battery_style, elemPosX, elemPosY, telemetry);
        return true;

    case OSD_LINK_QUALITY:
        if (cfg->lq_style == OSD_GFX_LQ_OFF) {
            return false;
        }
        gfxDrawLinkQuality(canvas, (osdGfxLqStyle_e)cfg->lq_style, elemPosX, elemPosY, telemetry);
        return true;

    case OSD_THROTTLE_POS:
        if (cfg->throttle_style == OSD_GFX_THROTTLE_OFF) {
            return false;
        }
        gfxDrawThrottle(canvas, (osdGfxThrottleStyle_e)cfg->throttle_style, elemPosX, elemPosY, telemetry);
        return true;

    case OSD_ARTIFICIAL_HORIZON:
        if (cfg->ahi_style == OSD_GFX_AHI_OFF || !telemetry->hasAttitude) {
            return false;
        }
        gfxDrawArtificialHorizon(canvas, cfg, telemetry);
        return true;

    case OSD_HOME_DIR:
        if (cfg->home_arrow_style == OSD_GFX_HOME_ARROW_OFF || !telemetry->hasGpsHome || !telemetry->homeDistanceM) {
            return false;
        }
        gfxDrawHomeArrow(canvas, elemPosX, elemPosY, telemetry);
        return true;

    case OSD_COMPASS_BAR:
        if (cfg->compass_style == OSD_GFX_COMPASS_OFF) {
            return false;
        }
        gfxDrawCompassTape(canvas, elemPosX, elemPosY, telemetry);
        return true;

    case OSD_HOME_DIST:
        if (cfg->radar_style == OSD_GFX_RADAR_OFF || !telemetry->hasGpsHome) {
            return false;
        }
        gfxDrawHomeRadar(canvas, (osdGfxRadarStyle_e)cfg->radar_style, elemPosX, elemPosY, telemetry, GFX_RADAR_ALL, false);
        return true;

    case OSD_STICK_OVERLAY_LEFT:
    case OSD_STICK_OVERLAY_RIGHT:
        if (cfg->sticks_style == OSD_GFX_STICKS_OFF) {
            return false;
        }
        gfxDrawStickOverlay(canvas, (osdGfxSticksStyle_e)cfg->sticks_style,
                            item == OSD_STICK_OVERLAY_LEFT, elemPosX, elemPosY, telemetry);
        return true;

    case OSD_CAMERA_FRAME:
        if (cfg->framing_style == OSD_GFX_FRAMING_OFF) {
            return false;
        }
        gfxDrawFramingGuides(canvas, (osdGfxFramingStyle_e)cfg->framing_style);
        return true;

    case OSD_GPS_LAP_TIME_PREVIOUS:
        if (cfg->lap_delta_style == OSD_GFX_LAP_DELTA_OFF || !telemetry->hasLapDelta) {
            return false;
        }
        gfxDrawLapDeltaBar(canvas, elemPosX, elemPosY, telemetry);
        return true;

    default:
        return false;
    }
}

static uint8_t gfxThrottlePeak = 0;
static uint8_t gfxBatterySag = 100;
static float gfxPrevHeadingDeg = 0.0f;
static bool gfxHaveHeading = false;
static uint8_t gfxThrottleHist[OSD_GFX_HISTORY_LEN];
static uint8_t gfxThrottleHistHead = 0;
static uint8_t gfxThrottleHistCount = 0;
static uint8_t gfxLqHist[OSD_GFX_HISTORY_LEN];
static uint8_t gfxLqHistHead = 0;
static uint8_t gfxLqHistCount = 0;
static osdGraphicsStickPoint_t gfxLeftTrail[OSD_GFX_STICK_TRAIL_MAX];
static osdGraphicsStickPoint_t gfxRightTrail[OSD_GFX_STICK_TRAIL_MAX];
static uint8_t gfxStickTrailHead = 0;
static uint8_t gfxStickTrailCount = 0;
#ifdef USE_GPS
static osdGraphicsTrailPoint_t gfxRadarTrail[OSD_GFX_RADAR_TRAIL_MAX];
static uint8_t gfxRadarTrailHead = 0;
static uint8_t gfxRadarTrailCount = 0;
#endif // USE_GPS

static int8_t gfxNormStickPct(rc_alias_e ch)
{
    const float v = constrainf(rcGetChannel(ch), NORMALISED_RANGE_MIN, NORMALISED_RANGE_MAX);
    return (int8_t)constrain(gfxRound(v * 100.0f), -100, 100);
}

#ifdef USE_GPS
static bool gfxHasHome(void)
{
    // Do not present a wrapped 16-bit home distance as a short return.
    return STATE(GPS_FIX) && STATE(GPS_FIX_HOME) && gpsIsHealthy()
        && GPS_distanceToHomeCm < (UINT16_MAX + 1u) * 100u;
}
#endif // USE_GPS

static bool gfxLapDelta(int32_t *deltaMs)
{
#ifdef USE_GPS_LAP_TIMER
    const uint32_t previousBest = gpsLapTimerData.bestBeforeLastLap;
    const uint32_t lastLap = gpsLapTimerData.previousLaps[0];
    if (previousBest > 0u && previousBest <= INT32_MAX && lastLap > 0u && lastLap <= INT32_MAX) {
        if (deltaMs) {
            *deltaMs = (int32_t)lastLap - (int32_t)previousBest;
        }
        return true;
    }
#else
    UNUSED(deltaMs);
#endif // USE_GPS_LAP_TIMER
    return false;
}

#ifdef USE_GPS
// Measure charge over a recent section of the flight path. A bend or
// inbound leg can change the distance home without changing efficiency.
static uint16_t gfxRecentMahPerKm(uint16_t capacityMah, bool hasHome)
{
    enum { minDistanceCm = 10000, minChargeMah = 5, maxIntervalMs = 30000, maxGpsGapMs = 2500 };
    static struct {
        uint16_t gpsStamp;
        timeMs_t lastGpsMs;
        timeMs_t startMs;
        uint32_t startCm;
        int32_t startMah;
        uint32_t lastCm;
        int32_t lastMah;
        uint16_t capacity;
        uint16_t mahPerKm;
        currentMeterSource_e source;
    } sample;

    const currentMeterSource_e source = batteryConfig()->currentMeterSource;
    if (!hasHome || !ARMING_FLAG(ARMED) || !capacityMah || !getBatteryCellCount()
        || source == CURRENT_METER_NONE || source == CURRENT_METER_VIRTUAL
        || getAmperage() <= 0) {
        sample.capacity = 0;
        return 0;
    }

    const timeMs_t now = millis();
    const int32_t drawn = getMAhDrawn();
    const uint32_t flown = GPS_distanceFlownInCm;
    if (drawn < 0 || drawn < sample.lastMah || flown < sample.lastCm
        || sample.capacity != capacityMah || sample.source != source
        || cmpTimeMs(now, sample.lastGpsMs) > maxGpsGapMs
        || cmpTimeMs(now, sample.startMs) > maxIntervalMs) {
        sample.capacity = 0;
    }
    if (drawn < 0 || !gpsHasNewData(&sample.gpsStamp)) {
        return sample.capacity ? sample.mahPerKm : 0;
    }
    sample.lastGpsMs = now;
    sample.lastCm = flown;
    sample.lastMah = drawn;

    if (!sample.capacity) {
        sample.capacity = capacityMah;
        sample.source = source;
        sample.mahPerKm = 0;
    } else {
        const uint32_t distanceCm = flown - sample.startCm;
        const int32_t chargeMah = drawn - sample.startMah;
        if (distanceCm < minDistanceCm || chargeMah < minChargeMah) {
            return sample.mahPerKm;
        }
        const float rate = (float)chargeMah * 100000.0f / (float)distanceCm;
        sample.mahPerKm = (rate >= 1.0f && rate <= 10000.0f) ? (uint16_t)gfxRound(rate) : 0;
    }
    sample.startMs = now;
    sample.startCm = flown;
    sample.startMah = drawn;
    return sample.mahPerKm;
}
#endif // USE_GPS

void osdGraphicsCaptureTelemetry(osdGraphicsTelemetry_t *telemetry)
{
    memset(telemetry, 0, sizeof(*telemetry));

#ifdef USE_ACC
    if (sensors(SENSOR_ACC)) {
        telemetry->hasAttitude = true;
        telemetry->rollDeg = (float)attitude.values.roll * 0.1f;
        telemetry->pitchDeg = (float)attitude.values.pitch * 0.1f;
        telemetry->headingDeg = (float)attitude.values.yaw * 0.1f;
    }
#endif

    telemetry->batteryPercent = calculateBatteryPercentageRemaining();
    telemetry->cellVoltageCv = getBatteryAverageCellVoltage();
    telemetry->batteryCapMah = currentBatteryProfile ? currentBatteryProfile->batteryCapacity : 0;
    const batteryState_e battState = getBatteryState();
    telemetry->batteryWarning = (battState == BATTERY_WARNING);
    telemetry->batteryCritical = (battState == BATTERY_CRITICAL);

#ifdef USE_RX_LINK_QUALITY_INFO
    telemetry->linkQualityPct = (uint8_t)constrain(rxGetLinkQualityPercent(), 0, 100);
    telemetry->linkQualityAlarmPct = (uint8_t)constrain(osdConfig()->link_quality_alarm, 0, 100);
    telemetry->linkQualityWarning = (telemetry->linkQualityPct < telemetry->linkQualityAlarmPct);
#else
    telemetry->linkQualityPct = 100;
    telemetry->linkQualityAlarmPct = 80;
#endif

    telemetry->throttlePct = (uint8_t)constrain(calculateThrottlePercent(), 0, 100);
    if (telemetry->throttlePct >= gfxThrottlePeak) {
        gfxThrottlePeak = telemetry->throttlePct;
    } else if (gfxThrottlePeak > 0) {
        gfxThrottlePeak--;
    }
    telemetry->throttlePeakPct = gfxThrottlePeak;

    // Radio stick positions respecting overlay_radio_mode (Modes 1..4)
    const uint8_t radioMode = (uint8_t)constrain((int)osdConfig()->overlay_radio_mode, 1, 4);
    const rc_alias_e leftH  = (radioMode <= 2) ? YAW : ROLL;
    const rc_alias_e leftV  = (radioMode == 1 || radioMode == 3) ? PITCH : THROTTLE;
    const rc_alias_e rightH = (radioMode <= 2) ? ROLL : YAW;
    const rc_alias_e rightV = (radioMode == 1 || radioMode == 3) ? THROTTLE : PITCH;

    telemetry->leftStick.xPct = gfxNormStickPct(leftH);
    telemetry->leftStick.yPct = gfxNormStickPct(leftV);
    telemetry->rightStick.xPct = gfxNormStickPct(rightH);
    telemetry->rightStick.yPct = gfxNormStickPct(rightV);

    gfxLeftTrail[gfxStickTrailHead] = telemetry->leftStick;
    gfxRightTrail[gfxStickTrailHead] = telemetry->rightStick;
    gfxStickTrailHead = (uint8_t)((gfxStickTrailHead + 1u) % OSD_GFX_STICK_TRAIL_MAX);
    if (gfxStickTrailCount < OSD_GFX_STICK_TRAIL_MAX) {
        gfxStickTrailCount++;
    }
    telemetry->stickTrailCount = gfxStickTrailCount;
    for (uint8_t i = 0; i < gfxStickTrailCount; i++) {
        telemetry->leftStickTrail[i] = gfxLeftTrail[i];
        telemetry->rightStickTrail[i] = gfxRightTrail[i];
    }

#ifdef USE_GPS
    if (gfxHasHome()) {
        telemetry->hasGpsHome = true;
        // Always point to true home (do not substitute GPS lap timer start/finish)
        int relDecideg = GPS_directionToHome - attitude.values.yaw;
        while (relDecideg > 1800) {
            relDecideg -= 3600;
        }
        while (relDecideg < -1800) {
            relDecideg += 3600;
        }
        telemetry->homeDirectionDeg = (float)relDecideg * 0.1f;
        telemetry->homeDistanceM = GPS_distanceToHome;

        // Record breadcrumb point when craft moves >= 25 m from previous sample
        const float absHomeRad = DEGREES_TO_RADIANS((float)GPS_directionToHome * 0.1f);
        const int16_t eastM = (int16_t)constrain(gfxRound(-sin_approx(absHomeRad) * (float)GPS_distanceToHome), -30000, 30000);
        const int16_t northM = (int16_t)constrain(gfxRound(-cos_approx(absHomeRad) * (float)GPS_distanceToHome), -30000, 30000);
        const uint8_t prevIdx = (uint8_t)((gfxRadarTrailHead + OSD_GFX_RADAR_TRAIL_MAX - 1u) % OSD_GFX_RADAR_TRAIL_MAX);
        if (gfxRadarTrailCount == 0u
            || ABS((int)eastM - (int)gfxRadarTrail[prevIdx].eastM) >= 25
            || ABS((int)northM - (int)gfxRadarTrail[prevIdx].northM) >= 25) {
            gfxRadarTrail[gfxRadarTrailHead].eastM = eastM;
            gfxRadarTrail[gfxRadarTrailHead].northM = northM;
            gfxRadarTrailHead = (uint8_t)((gfxRadarTrailHead + 1u) % OSD_GFX_RADAR_TRAIL_MAX);
            if (gfxRadarTrailCount < OSD_GFX_RADAR_TRAIL_MAX) {
                gfxRadarTrailCount++;
            }
        }
        telemetry->radarTrailCount = gfxRadarTrailCount;
        for (uint8_t i = 0; i < gfxRadarTrailCount; i++) {
            telemetry->radarTrail[i] = gfxRadarTrail[i];
        }
    } else {
        gfxRadarTrailHead = 0;
        gfxRadarTrailCount = 0;
    }
    telemetry->mahPerKm = gfxRecentMahPerKm(telemetry->batteryCapMah, telemetry->hasGpsHome);
#endif // USE_GPS

    telemetry->hasLapDelta = gfxLapDelta(&telemetry->lapDeltaMs);

    telemetry->ahInvert = (osdConfig()->ahInvert != 0);
    telemetry->ahMaxPitchDeg = osdConfig()->ahMaxPitch;
    telemetry->ahMaxRollDeg = osdConfig()->ahMaxRoll;
    telemetry->blinkPhase = ((micros() / 250000u) & 1u) != 0u;

    telemetry->gForce = osdGForce;
    if (gfxHaveHeading) {
        float dh = telemetry->headingDeg - gfxPrevHeadingDeg;
        while (dh > 180.0f) {
            dh -= 360.0f;
        }
        while (dh < -180.0f) {
            dh += 360.0f;
        }
        telemetry->yawRateDegS = constrainf(dh * 30.0f, -500.0f, 500.0f);
    }
    gfxPrevHeadingDeg = telemetry->headingDeg;
    gfxHaveHeading = true;

#ifdef USE_POSITION_HOLD
    telemetry->varioCms = getEstimatedVario();
#endif

    if (telemetry->batteryPercent < gfxBatterySag) {
        gfxBatterySag = telemetry->batteryPercent;
    } else if (gfxBatterySag < telemetry->batteryPercent) {
        gfxBatterySag++;
    }
    telemetry->batterySagPct = gfxBatterySag;

    gfxThrottleHist[gfxThrottleHistHead] = telemetry->throttlePct;
    gfxThrottleHistHead = (uint8_t)((gfxThrottleHistHead + 1u) % OSD_GFX_HISTORY_LEN);
    if (gfxThrottleHistCount < OSD_GFX_HISTORY_LEN) {
        gfxThrottleHistCount++;
    }
    telemetry->throttleHistoryCount = gfxThrottleHistCount;
    for (uint8_t i = 0; i < gfxThrottleHistCount; i++) {
        const uint8_t idx = (uint8_t)((gfxThrottleHistHead + OSD_GFX_HISTORY_LEN - gfxThrottleHistCount + i) % OSD_GFX_HISTORY_LEN);
        telemetry->throttleHistory[i] = gfxThrottleHist[idx];
    }

    gfxLqHist[gfxLqHistHead] = telemetry->linkQualityPct;
    gfxLqHistHead = (uint8_t)((gfxLqHistHead + 1u) % OSD_GFX_HISTORY_LEN);
    if (gfxLqHistCount < OSD_GFX_HISTORY_LEN) {
        gfxLqHistCount++;
    }
    telemetry->lqHistoryCount = gfxLqHistCount;
    for (uint8_t i = 0; i < gfxLqHistCount; i++) {
        const uint8_t idx = (uint8_t)((gfxLqHistHead + OSD_GFX_HISTORY_LEN - gfxLqHistCount + i) % OSD_GFX_HISTORY_LEN);
        telemetry->lqHistory[i] = gfxLqHist[idx];
    }

    const uint8_t mCount = getMotorCount();
    telemetry->motorCount = MIN(mCount, 4u);
    const float mLow = getMotorOutputLow();
    const float mSpan = getMotorOutputHigh() - mLow;
    if (mSpan > 1.0f) {
        for (uint8_t i = 0; i < telemetry->motorCount; i++) {
            telemetry->motorPct[i] = (uint8_t)constrain(gfxRound(((motor[i] - mLow) * 100.0f) / mSpan), 0, 100);
        }
    }
}

static bool gfxDeferredRender = false;

void osdGraphicsSetDeferredRender(bool deferred)
{
    gfxDeferredRender = deferred;
}

static bool gfxHasAttitude(const osdGraphicsTelemetry_t *telemetry)
{
    if (telemetry) {
        return telemetry->hasAttitude;
    }
#ifdef USE_ACC
    return sensors(SENSOR_ACC);
#else
    return false;
#endif
}

bool osdGraphicsHandlesItem(const osdGraphicsConfig_t *cfg,
                            osd_items_e item,
                            const osdGraphicsTelemetry_t *telemetry)
{
    if (!cfg || !cfg->enabled) {
        return false;
    }

    switch (item) {
    case OSD_CROSSHAIRS:
        return cfg->crosshair_style != OSD_GFX_CROSSHAIR_OFF;
    case OSD_MAIN_BATT_USAGE:
        return cfg->battery_style != OSD_GFX_BATTERY_OFF;
    case OSD_LINK_QUALITY:
        return cfg->lq_style != OSD_GFX_LQ_OFF;
    case OSD_THROTTLE_POS:
        return cfg->throttle_style != OSD_GFX_THROTTLE_OFF;
    case OSD_ARTIFICIAL_HORIZON:
        return cfg->ahi_style != OSD_GFX_AHI_OFF && gfxHasAttitude(telemetry);
    case OSD_HOME_DIR:
        return cfg->home_arrow_style != OSD_GFX_HOME_ARROW_OFF
            && (!telemetry || (telemetry->hasGpsHome && telemetry->homeDistanceM));
    case OSD_COMPASS_BAR:
        return cfg->compass_style != OSD_GFX_COMPASS_OFF;
    case OSD_HOME_DIST:
        return cfg->radar_style != OSD_GFX_RADAR_OFF && (!telemetry || telemetry->hasGpsHome);
    case OSD_STICK_OVERLAY_LEFT:
    case OSD_STICK_OVERLAY_RIGHT:
        return cfg->sticks_style != OSD_GFX_STICKS_OFF;
    case OSD_CAMERA_FRAME:
        return cfg->framing_style != OSD_GFX_FRAMING_OFF;
    case OSD_GPS_LAP_TIME_PREVIOUS:
        return cfg->lap_delta_style != OSD_GFX_LAP_DELTA_OFF && (!telemetry || telemetry->hasLapDelta);
    default:
        return false;
    }
}

bool osdGraphicsIsItemHandled(const displayPort_t *displayPort, osd_items_e item)
{
    if (!displayPort || !osdGraphicsConfig()->enabled) {
        return false;
    }

    if (!gfxDeferredRender) {
        displayCanvas_t canvas;
        if (!displayGetCanvas(&canvas, displayPort)) {
            return false;
        }
    }

    // Checking text fallback must not advance the trails or the energy sample.
    if (item == OSD_HOME_DIST || item == OSD_HOME_DIR) {
#ifdef USE_GPS
        if (!gfxHasHome() || (item == OSD_HOME_DIR && !GPS_distanceToHome)) {
            return false;
        }
#else
        return false;
#endif // USE_GPS
    } else if (item == OSD_GPS_LAP_TIME_PREVIOUS && !gfxLapDelta(NULL)) {
        return false;
    }
    return osdGraphicsHandlesItem(osdGraphicsConfig(), item, NULL);
}

bool osdGraphicsTryDrawElement(displayPort_t *displayPort,
                               osd_items_e item,
                               uint8_t elemPosX,
                               uint8_t elemPosY)
{
    if (!displayPort || !osdGraphicsConfig()->enabled) {
        return false;
    }

    if (gfxDeferredRender) {
        return osdGraphicsIsItemHandled(displayPort, item);
    }

    displayCanvas_t canvas;
    if (!displayGetCanvas(&canvas, displayPort)) {
        return false;
    }

    osdGraphicsTelemetry_t tel;
    osdGraphicsCaptureTelemetry(&tel);
    return osdGraphicsRenderElement(&canvas, osdGraphicsConfig(), item, elemPosX, elemPosY, &tel);
}

// Keep the execution tags stable for driver timing and the CLI report.
static const struct {
    osd_items_e item;
    uint8_t tag;
} osdGraphicsActiveItems[] = {
    { OSD_CAMERA_FRAME, 20 },
    { OSD_ARTIFICIAL_HORIZON, 21 },
    { OSD_COMPASS_BAR, 22 },
    { OSD_HOME_DIST, GFX_RADAR_FILL },
    { OSD_HOME_DIST, GFX_RADAR_RINGS },
    { OSD_HOME_DIST, GFX_RADAR_MARKERS },
    { OSD_HOME_DIST, GFX_RADAR_LABEL },
    { OSD_HOME_DIR, 24 },
    { OSD_MAIN_BATT_USAGE, 25 },
    { OSD_LINK_QUALITY, 26 },
    { OSD_THROTTLE_POS, 27 },
    { OSD_STICK_OVERLAY_LEFT, 28 },
    { OSD_STICK_OVERLAY_RIGHT, 29 },
    { OSD_GPS_LAP_TIME_PREVIOUS, 30 },
    { OSD_CROSSHAIRS, 31 },
};

#define OSD_GFX_AHI_SHADE_BANDS   4u
#define OSD_GFX_AHI_LADDER1_SLICE OSD_GFX_AHI_SHADE_BANDS
#define OSD_GFX_AHI_LADDER2_SLICE (OSD_GFX_AHI_SHADE_BANDS + 1u)
#define OSD_GFX_BATT_ARC2_SLICE   (OSD_GFX_AHI_SHADE_BANDS + 2u)
#define OSD_GFX_ITEMS_BASE        (OSD_GFX_AHI_SHADE_BANDS + 3u)
#define OSD_GFX_TOTAL_SLICES      (OSD_GFX_ITEMS_BASE + ARRAYLEN(osdGraphicsActiveItems))

static bool gfxSliceIsFast(uint8_t idx, const osdGraphicsConfig_t *cfg, const osdGraphicsTelemetry_t *tel)
{
    if (idx < OSD_GFX_AHI_SHADE_BANDS || idx == OSD_GFX_AHI_LADDER1_SLICE || idx == OSD_GFX_AHI_LADDER2_SLICE) {
        return true;
    }
    if (idx == OSD_GFX_BATT_ARC2_SLICE) {
        return osdGraphicsElementPriority(OSD_MAIN_BATT_USAGE, tel) == DISPLAY_CANVAS_PRIORITY_CRITICAL;
    }
    const osd_items_e item = osdGraphicsActiveItems[idx - OSD_GFX_ITEMS_BASE].item;
    switch (item) {
    case OSD_ARTIFICIAL_HORIZON:
    case OSD_THROTTLE_POS:
    case OSD_HOME_DIR:
    case OSD_STICK_OVERLAY_LEFT:
    case OSD_STICK_OVERLAY_RIGHT:
        return true;
    case OSD_CROSSHAIRS:
        return (cfg->crosshair_style == OSD_GFX_CROSSHAIR_DYNAMIC_G)
            || (tel && (tel->batteryCritical || tel->linkQualityWarning));
    case OSD_MAIN_BATT_USAGE:
    case OSD_LINK_QUALITY:
        return osdGraphicsElementPriority(item, tel) == DISPLAY_CANVAS_PRIORITY_CRITICAL;
    default:
        return false;
    }
}

uint32_t osdGraphicsConfigHash(void)
{
    uint32_t h = 2166136261u;
    const uint8_t *cfgBytes = (const uint8_t *)osdGraphicsConfig();
    for (size_t i = 0; i < sizeof(osdGraphicsConfig_t); i++) {
        h ^= cfgBytes[i];
        h *= 16777619u;
    }
    for (size_t i = 0; i < ARRAYLEN(osdGraphicsActiveItems); i++) {
        const uint16_t pos = osdElementConfig()->item_pos[osdGraphicsActiveItems[i].item];
        h ^= (uint32_t)(pos & 0xFFu);
        h *= 16777619u;
        h ^= (uint32_t)(pos >> 8);
        h *= 16777619u;
    }
    return h;
}

// Peek and dispatch must select the same work under overload and layer filter.
static uint8_t gfxNextSlice(uint8_t *cursor, const osdGraphicsTelemetry_t *telemetry,
                            uint32_t frameIndex, bool budgetOverloaded, bool retainedBuffer,
                            osdGfxLayer_e layer)
{
    const osdGraphicsConfig_t *cfg = osdGraphicsConfig();
    if (!telemetry || !cfg->enabled) {
        return 0u;
    }

    while (*cursor < OSD_GFX_TOTAL_SLICES) {
        const uint8_t idx = (*cursor)++;
        if (idx < OSD_GFX_AHI_SHADE_BANDS) {
            const uint16_t ahiPos = osdElementConfig()->item_pos[OSD_ARTIFICIAL_HORIZON];
            if (!VISIBLE(ahiPos) || !gfxHasAttitude(telemetry) || cfg->ahi_style != OSD_GFX_AHI_SHADED_GROUND) {
                *cursor = OSD_GFX_AHI_LADDER1_SLICE;
                continue;
            }
            if (layer == OSD_GFX_LAYER_SLOW) {
                *cursor = OSD_GFX_AHI_LADDER1_SLICE;
                continue;
            }
            return (uint8_t)(10u + idx);
        }

        if (idx == OSD_GFX_AHI_LADDER1_SLICE || idx == OSD_GFX_AHI_LADDER2_SLICE) {
            const bool upper = (idx == OSD_GFX_AHI_LADDER1_SLICE);
            const uint16_t ahiPos = osdElementConfig()->item_pos[OSD_ARTIFICIAL_HORIZON];
            if (!VISIBLE(ahiPos) || !gfxHasAttitude(telemetry) || (cfg->ahi_style != OSD_GFX_AHI_PITCH_LADDER && cfg->ahi_style != OSD_GFX_AHI_SHADED_GROUND && cfg->ahi_style != OSD_GFX_AHI_FIGHTER_HUD)) {
                continue;
            }
            if (layer == OSD_GFX_LAYER_SLOW) {
                continue;
            }
            return upper ? 19u : 32u;
        }

        if (idx == OSD_GFX_BATT_ARC2_SLICE) {
            const uint16_t battPos = osdElementConfig()->item_pos[OSD_MAIN_BATT_USAGE];
            if (!VISIBLE(battPos) || cfg->battery_style != OSD_GFX_BATTERY_CENTER_ARC) {
                continue;
            }
            const bool fast = gfxSliceIsFast(idx, cfg, telemetry);
            if ((layer == OSD_GFX_LAYER_FAST && !fast) || (layer == OSD_GFX_LAYER_SLOW && fast)) {
                continue;
            }
            return 18u;
        }

        const uint8_t slot = idx - OSD_GFX_ITEMS_BASE;
        const osd_items_e item = osdGraphicsActiveItems[slot].item;
        const uint8_t tag = osdGraphicsActiveItems[slot].tag;
        if (!VISIBLE(osdElementConfig()->item_pos[item]) || !osdGraphicsHandlesItem(cfg, item, telemetry)) {
            continue;
        }
        if (layer != OSD_GFX_LAYER_ALL) {
            const bool fast = gfxSliceIsFast(idx, cfg, telemetry);
            if ((layer == OSD_GFX_LAYER_FAST && !fast) || (layer == OSD_GFX_LAYER_SLOW && fast)) {
                continue;
            }
        }
        const displayCanvasPriority_e prio = osdGraphicsElementPriority(item, telemetry);
        if (retainedBuffer) {
            if (frameIndex != 0 && !osdGraphicsShouldUpdate(prio, frameIndex, budgetOverloaded)) {
                continue;
            }
        } else if (budgetOverloaded && prio == DISPLAY_CANVAS_PRIORITY_LOW) {
            // The hardware text layer already gave up its home-distance slot.
            if (item != OSD_HOME_DIST || tag == GFX_RADAR_FILL) {
                continue;
            }
        }
        return tag;
    }
    return 0u;
}

bool osdGraphicsRenderActiveSliceLayer(displayCanvas_t *canvas,
                                       const osdGraphicsTelemetry_t *telemetry,
                                       uint8_t *sliceCursor,
                                       uint32_t frameIndex,
                                       bool budgetOverloaded,
                                       bool retainedBuffer,
                                       osdGfxLayer_e layer,
                                       uint8_t *executedTag)
{
    if (!canvas || !sliceCursor) {
        return true;
    }
    const uint8_t tag = gfxNextSlice(sliceCursor, telemetry, frameIndex, budgetOverloaded, retainedBuffer, layer);
    if (!tag) {
        return true;
    }
    if (executedTag) {
        *executedTag = tag;
    }
    const uint8_t idx = *sliceCursor - 1u;
    const osdGraphicsConfig_t *cfg = osdGraphicsConfig();
    if (idx < OSD_GFX_AHI_SHADE_BANDS) {
        gfxDrawAhiShadedBand(canvas, cfg, telemetry, idx, OSD_GFX_AHI_SHADE_BANDS);
    } else if (idx == OSD_GFX_AHI_LADDER1_SLICE || idx == OSD_GFX_AHI_LADDER2_SLICE) {
        const bool upper = (idx == OSD_GFX_AHI_LADDER1_SLICE);
        gfxDrawArtificialHorizonLines(canvas, cfg, telemetry, false, upper ? -20 : 10, upper ? -10 : 20);
    } else if (idx == OSD_GFX_BATT_ARC2_SLICE) {
        gfxDrawBatteryCenterArcRange(canvas, telemetry, 6, 12);
    } else {
        const osd_items_e item = osdGraphicsActiveItems[idx - OSD_GFX_ITEMS_BASE].item;
        const uint16_t posCfg = osdElementConfig()->item_pos[item];
        if (item == OSD_HOME_DIST) {
            gfxDrawHomeRadar(canvas, (osdGfxRadarStyle_e)cfg->radar_style, OSD_X(posCfg), OSD_Y(posCfg),
                telemetry, tag, budgetOverloaded && !retainedBuffer);
        } else if (item == OSD_ARTIFICIAL_HORIZON) {
            gfxDrawArtificialHorizonLines(canvas, cfg, telemetry, true, 1, 0);
        } else if (item == OSD_MAIN_BATT_USAGE && cfg->battery_style == OSD_GFX_BATTERY_CENTER_ARC) {
            gfxDrawBatteryCenterArcRange(canvas, telemetry, 0, 6);
        } else {
            osdGraphicsRenderElement(canvas, cfg, item, OSD_X(posCfg), OSD_Y(posCfg), telemetry);
        }
    }
    return *sliceCursor >= OSD_GFX_TOTAL_SLICES;
}

bool osdGraphicsRenderActiveSlice(displayCanvas_t *canvas,
                                  const osdGraphicsTelemetry_t *telemetry,
                                  uint8_t *sliceCursor,
                                  uint32_t frameIndex,
                                  bool budgetOverloaded,
                                  bool retainedBuffer,
                                  uint8_t *executedTag)
{
    return osdGraphicsRenderActiveSliceLayer(canvas, telemetry, sliceCursor, frameIndex,
        budgetOverloaded, retainedBuffer, OSD_GFX_LAYER_ALL, executedTag);
}

uint8_t osdGraphicsPeekNextSliceTagLayer(uint8_t sliceCursor,
                                         const osdGraphicsTelemetry_t *telemetry,
                                         uint32_t frameIndex,
                                         bool budgetOverloaded,
                                         bool retainedBuffer,
                                         osdGfxLayer_e layer)
{
    return gfxNextSlice(&sliceCursor, telemetry, frameIndex, budgetOverloaded, retainedBuffer, layer);
}

uint8_t osdGraphicsPeekNextSliceTag(uint8_t sliceCursor,
                                    const osdGraphicsTelemetry_t *telemetry,
                                    uint32_t frameIndex,
                                    bool budgetOverloaded,
                                    bool retainedBuffer)
{
    return gfxNextSlice(&sliceCursor, telemetry, frameIndex, budgetOverloaded, retainedBuffer, OSD_GFX_LAYER_ALL);
}

void osdGraphicsRenderActiveFrame(displayCanvas_t *canvas,
                                  uint32_t frameIndex,
                                  bool budgetOverloaded,
                                  bool retainedBuffer)
{
    if (!canvas || !osdGraphicsConfig()->enabled) {
        return;
    }

    osdGraphicsTelemetry_t tel;
    osdGraphicsCaptureTelemetry(&tel);

    uint8_t cursor = 0;
    displayCanvasBeginFrame(canvas);
    while (!osdGraphicsRenderActiveSlice(canvas, &tel, &cursor, frameIndex, budgetOverloaded, retainedBuffer, NULL)) {
    }
    displayCanvasCommitFrame(canvas);
}

// Official Betaflight vector SVG logo (bf_logo_white.svg, 26x4 tiles = 312x72 native 1-OSD-px resolution),
// 6x supersampled and cell-aligned onto the 125-pattern AT7456E raster LUT (0x00..0xBF = 4 macro-px,
// 0xC0..0xEB = 1-OSD-px sub-cell edge, 0 new font NVM writes).
#define OSD_GFX_BOOT_LOGO_FIRST_ROW 7u
#define OSD_GFX_BOOT_LOGO_LAST_ROW  58u

static const uint8_t osdGfxStockBootLogoRle[770] = {
    0x45, 0xFF, 0x45, 0xFF, 0x41, 0xFF, 0x41, 0xFF, 0x48, 0xFF, 0x49, 0xC9, 0xFF, 0x4A, 0x15, 0xFF,
    0x4A, 0xCB, 0xFF, 0x4A, 0x85, 0xFF, 0x4A, 0x91, 0xFF, 0x4A, 0xA1, 0xFF, 0x4A, 0xEA, 0xFF, 0xD4,
    0xA8, 0xC9, 0x51, 0xFF, 0xD4, 0xC7, 0x15, 0x51, 0xFF, 0xD5, 0xAA, 0xCB, 0xDD, 0xFF, 0xD5, 0x9A,
    0x85, 0xDE, 0xC8, 0xFF, 0x52, 0xA6, 0xC2, 0xDD, 0x15, 0xFF, 0x52, 0xEA, 0xA1, 0xDC, 0xCA, 0xFF,
    0xD6, 0xEB, 0xEA, 0x50, 0xCB, 0xFE, 0x41, 0xFF, 0xD6, 0xAA, 0x28, 0x10, 0x05, 0xF0, 0xD4, 0xAA,
    0xD6, 0xAA, 0xA6, 0xAA, 0xC5, 0xD2, 0xDF, 0x00, 0x04, 0x05, 0x50, 0xC9, 0xCF, 0xDF, 0xCC, 0x41,
    0xD9, 0x00, 0xFF, 0xD7, 0xAA, 0x49, 0x10, 0xCC, 0xF0, 0xD4, 0xAA, 0x96, 0xAA, 0xA6, 0xAA, 0xC4,
    0x6A, 0xDF, 0x00, 0x04, 0xCB, 0xDB, 0xDE, 0x00, 0xDF, 0xCC, 0x41, 0xD8, 0x00, 0xFF, 0x54, 0xAA,
    0x86, 0x00, 0x61, 0xF0, 0x5A, 0xAA, 0x96, 0xAA, 0xA6, 0xAA, 0xC4, 0xD1, 0xDE, 0x00, 0x04, 0xCB,
    0xDB, 0x54, 0x00, 0xDE, 0x05, 0x01, 0xD8, 0xCF, 0xFF, 0xDE, 0xE0, 0xE9, 0x40, 0x65, 0xF0, 0x5A,
    0xAA, 0x96, 0xAA, 0xA6, 0xAA, 0xC4, 0xD0, 0xDE, 0x00, 0x04, 0xCA, 0xDA, 0xDC, 0x00, 0xDE, 0x05,
    0x01, 0xD8, 0xCF, 0xFF, 0xDF, 0x2A, 0xA1, 0xE6, 0x25, 0xF0, 0xD3, 0xAA, 0x96, 0xAA, 0xA6, 0xAA,
    0xA5, 0xD0, 0x54, 0x00, 0x04, 0xCA, 0xDA, 0x50, 0x00, 0x14, 0x05, 0x01, 0x00, 0xCF, 0xFF, 0xF0,
    0x0A, 0xA2, 0x00, 0x18, 0xF0, 0xD3, 0xAA, 0x96, 0xAA, 0xA6, 0xAA, 0xA5, 0xAA, 0x54, 0x00, 0x04,
    0xCA, 0xDA, 0xDB, 0x00, 0x14, 0xCB, 0xCD, 0x00, 0xCE, 0xFF, 0xF0, 0x40, 0x02, 0x00, 0x18, 0xF0,
    0xD3, 0xD4, 0x96, 0xAA, 0xAA, 0xAA, 0xC3, 0xAA, 0x54, 0x00, 0x00, 0x15, 0x40, 0xDA, 0x50, 0x14,
    0xCB, 0xCD, 0x00, 0xCE, 0xFF, 0xF0, 0xDB, 0xE4, 0x00, 0xCD, 0xF0, 0xD2, 0xD4, 0xD4, 0x95, 0xF0,
    0xC6, 0xD7, 0xAA, 0xDD, 0xCA, 0xDC, 0x15, 0x40, 0x40, 0xDC, 0x14, 0xCB, 0xCD, 0x50, 0xC9, 0xFF,
    0xF1, 0xD5, 0x00, 0x00, 0xF0, 0xD2, 0xD4, 0xD4, 0x95, 0xF0, 0xC6, 0xD6, 0xAA, 0xDD, 0xCA, 0xDC,
    0x15, 0x40, 0x40, 0xDC, 0x14, 0xCA, 0xCC, 0x50, 0xC9, 0xFF, 0xF1, 0xD5, 0xCE, 0xD9, 0xF0, 0xD2,
    0x5A, 0xD4, 0x95, 0xF0, 0xA9, 0x56, 0xAA, 0xDD, 0xCA, 0x50, 0xC9, 0x41, 0x41, 0xF0, 0xDD, 0x00,
    0xCC, 0x50, 0xC9, 0xFF, 0xF1, 0xD5, 0x41, 0xDD, 0xC8, 0x6A, 0xAA, 0x5A, 0xAA, 0xC1, 0xA9, 0x56,
    0x9A, 0xDC, 0x00, 0x10, 0xC9, 0x41, 0x41, 0xF0, 0xDD, 0x00, 0xCC, 0xDB, 0xC8, 0xFF, 0xF1, 0x56,
    0x01, 0xF0, 0xC8, 0x6A, 0xC7, 0x5A, 0xAA, 0xC1, 0xA9, 0xD5, 0x9A, 0xDC, 0x00, 0x50, 0xC9, 0x41,
    0x01, 0xF0, 0xDC, 0x00, 0x05, 0xDB, 0xC8, 0xFF, 0xF1, 0x56, 0xCC, 0xF1, 0x6A, 0xC7, 0x5A, 0xAA,
    0xC1, 0xC5, 0xD4, 0x9A, 0xDC, 0x00, 0xDB, 0xC8, 0x01, 0x01, 0x40, 0xDC, 0x00, 0x05, 0xDB, 0xC8,
    0xFF, 0xF1, 0xDD, 0x05, 0xF1, 0xD1, 0xAA, 0xD3, 0xAA, 0xC0, 0xC5, 0x5A, 0xD3, 0x50, 0x00, 0xDB,
    0xC8, 0x01, 0xCD, 0x40, 0x50, 0x00, 0x05, 0xDA, 0xFF, 0xF1, 0x54, 0xCB, 0xF1, 0xD1, 0xAA, 0xD3,
    0xAA, 0xC0, 0xC5, 0x5A, 0xD3, 0x50, 0x00, 0xDB, 0xC8, 0x01, 0xCD, 0xD9, 0x50, 0x00, 0xCB, 0xDA,
    0xFF, 0xF1, 0xDD, 0x05, 0xF1, 0x69, 0xD3, 0xD3, 0xAA, 0xC0, 0xC4, 0xD3, 0xD3, 0x50, 0x00, 0xDA,
    0xF0, 0xCD, 0xCD, 0xD9, 0x50, 0x00, 0xCB, 0xDA, 0xFF, 0xF1, 0xDC, 0xCD, 0xF1, 0xA9, 0xD3, 0xD2,
    0xF0, 0xD7, 0xC4, 0xD2, 0xD2, 0xDB, 0xC8, 0xDA, 0xF0, 0xCD, 0xCD, 0xD9, 0xDB, 0x54, 0xCB, 0x40,
    0xFF, 0xF1, 0x50, 0x01, 0xF1, 0xA9, 0xD3, 0xD2, 0xF0, 0xD7, 0xC4, 0xD2, 0xAA, 0xDB, 0xC8, 0xDA,
    0xF0, 0xCD, 0xCD, 0xDA, 0xDB, 0xDD, 0xCA, 0x40, 0xFF, 0xF1, 0x50, 0xCF, 0xF1, 0xC5, 0xD2, 0x6A,
    0xF0, 0xD6, 0xA5, 0x6A, 0xAA, 0xDB, 0xC8, 0x40, 0xDF, 0xCC, 0xCD, 0xDA, 0xDB, 0xDD, 0xCA, 0x40,
    0xFF, 0xF1, 0xDB, 0x00, 0xF1, 0xC5, 0x6A, 0x6A, 0xAA, 0xD6, 0xA5, 0xD1, 0xAA, 0xDA, 0xF0, 0x40,
    0x00, 0xCC, 0x01, 0xD9, 0xDA, 0xDD, 0xCA, 0x41, 0xFF, 0xF1, 0xDB, 0x00, 0xC9, 0xF0, 0xAA, 0xC7,
    0x6A, 0xAA, 0xD6, 0xA5, 0xD0, 0xAA, 0xDA, 0xF0, 0x40, 0x00, 0xCC, 0x00, 0xCF, 0xDA, 0xDC, 0x15,
    0x41, 0xFF, 0xF1, 0x50, 0x00, 0xCA, 0xCA, 0xAA, 0xC6, 0xD1, 0xAA, 0x56, 0xC3, 0xD0, 0xAA, 0xDA,
    0xF0, 0xD9, 0x00, 0x05, 0x00, 0xCE, 0xDA, 0xDC, 0x15, 0x41, 0xFF, 0xF1, 0xD3, 0xE6, 0x00, 0x15,
    0xAA, 0xA9, 0xD1, 0xAA, 0x56, 0xC3, 0xC5, 0xD2, 0x40, 0xF0, 0xD9, 0x00, 0x05, 0x00, 0xCE, 0x40,
    0xDC, 0x15, 0x01, 0xFF, 0xF1, 0xD3, 0x00, 0xE5, 0xC9, 0xAA, 0xC5, 0xD1, 0xC7, 0x56, 0xC3, 0xC4,
    0xD2, 0x40, 0xF0, 0xD9, 0x00, 0x05, 0xD8, 0xCE, 0x40, 0x50, 0xC9, 0x01, 0xFF, 0xF1, 0x58, 0x00,
    0xCD, 0xD7, 0xAA, 0xA5, 0xD0, 0xC7, 0xD5, 0xC2, 0xC4, 0xD2, 0x40, 0xF0, 0xD8, 0x00, 0xCB, 0xD9,
    0x01, 0x40, 0x50, 0xC9, 0x01, 0xFF, 0xF1, 0xDA, 0x10, 0xCD, 0xD6, 0xAA, 0xC2, 0xD0, 0xC7, 0xD5,
    0xC2, 0xA5, 0xD2, 0x41, 0xF0, 0xD8, 0x00, 0xCB, 0x40, 0x41, 0x41, 0xDB, 0xC8, 0xCD, 0xFF, 0xF1,
    0xDB, 0x10, 0xCF, 0xFD, 0x51, 0xFF, 0xF1, 0xDB, 0xDB, 0x01, 0xFF, 0xF1, 0x50, 0xE8, 0xCD, 0xFF,
    0xF1, 0xD6, 0xE8, 0x05, 0xFF, 0xF1, 0xD6, 0x81, 0xCA, 0xFF, 0xF1, 0xDE, 0x81, 0xC8, 0xFF, 0xF2,
    0x01, 0xFF,
};

const uint8_t *osdGraphicsGetStockBootLogoRow(uint8_t row)
{
    static const uint8_t emptyRow[OSD_GFX_BOOT_LOGO_COLS] = {
        0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
        0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
    };
    static uint8_t rowBuf[2][OSD_GFX_BOOT_LOGO_COLS];
    static uint8_t slot = 0u;

    if (row >= OSD_GFX_BOOT_LOGO_ROWS) {
        return NULL;
    }
    if (row < OSD_GFX_BOOT_LOGO_FIRST_ROW || row > OSD_GFX_BOOT_LOGO_LAST_ROW) {
        return emptyRow;
    }

    uint16_t pos = 0u;
    uint8_t skip = (uint8_t)(row - OSD_GFX_BOOT_LOGO_FIRST_ROW);
    while (skip > 0u) {
        if (osdGfxStockBootLogoRle[pos++] == 0xFFu) {
            skip--;
        }
    }

    uint8_t *out = rowBuf[slot];
    slot ^= 1u;
    memset(out, 0x55, OSD_GFX_BOOT_LOGO_COLS);
    uint8_t col = 0u;
    while (col < OSD_GFX_BOOT_LOGO_COLS) {
        const uint8_t b = osdGfxStockBootLogoRle[pos++];
        if (b == 0xFFu) {
            break;
        }
        if (b >= 0xF0u) {
            col = (uint8_t)(col + (b - 0xF0u + 1u));
        } else {
            out[col++] = b;
        }
    }
    return out;
}

static uint8_t gfxDecodeBootLogoCell(uint8_t code, uint8_t k)
{
    if (code < 0xC0u) {
        return (uint8_t)((code >> (6u - 2u * k)) & 3u);
    }
    if (code >= 0xECu) {
        return 1u;
    }
    static const uint8_t subW[8] = { 1, 2, 4, 5, 7, 8, 10, 11 };
    static const uint8_t subBW[6] = { 1, 2, 4, 5, 8, 10 };
    uint8_t leftPx = 1u;
    uint8_t rightPx = 1u;
    uint8_t splitK = 6u;
    if (code < 0xC8u) {
        leftPx = 2u; rightPx = 1u; splitK = subW[code - 0xC0u];
    } else if (code < 0xD0u) {
        leftPx = 0u; rightPx = 1u; splitK = subW[code - 0xC8u];
    } else if (code < 0xD8u) {
        leftPx = 1u; rightPx = 2u; splitK = subW[code - 0xD0u];
    } else if (code < 0xE0u) {
        leftPx = 1u; rightPx = 0u; splitK = subW[code - 0xD8u];
    } else if (code < 0xE6u) {
        leftPx = 0u; rightPx = 2u; splitK = subBW[code - 0xE0u];
    } else {
        leftPx = 2u; rightPx = 0u; splitK = subBW[code - 0xE6u];
    }
    return ((uint8_t)(k * 3u + 1u) < splitK) ? leftPx : rightPx;
}

void osdGraphicsRenderBootLogoSlice(displayCanvas_t *canvas, uint8_t slice)
{
    if (!canvas || slice >= OSD_GFX_BOOT_LOGO_SLICES) {
        return;
    }

    const int rows = (int)(canvas->height / 18u);
    const int midRow = rows / 2;
    const int yBase = MAX(0, (midRow - 5) * 18);
    const int xBase = ((int)canvas->width - (int)(OSD_GFX_BOOT_LOGO_COLS * 4u)) / 2;
    const int rowStart = (int)slice * 18;
    const int rowEnd = rowStart + 18;

    displayCanvasResetDrawingState(canvas);
    displayCanvasSetLineOutlineType(canvas, DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
    displayCanvasColor_e curColor = DISPLAY_CANVAS_COLOR_TRANSPARENT;

    for (int r = rowStart; r < rowEnd && r < (int)OSD_GFX_BOOT_LOGO_ROWS; r++) {
        const uint8_t *rowData = osdGraphicsGetStockBootLogoRow((uint8_t)r);
        int x = 0;
        while (x < (int)(OSD_GFX_BOOT_LOGO_COLS * 4u)) {
            const uint8_t px = gfxDecodeBootLogoCell(rowData[x >> 2], (uint8_t)(x & 3));
            if (px == 1u) {
                x++;
                continue;
            }
            const int x0 = x++;
            while (x < (int)(OSD_GFX_BOOT_LOGO_COLS * 4u) && gfxDecodeBootLogoCell(rowData[x >> 2], (uint8_t)(x & 3)) == px) {
                x++;
            }
            const displayCanvasColor_e col = (px == 2u) ? DISPLAY_CANVAS_COLOR_WHITE : DISPLAY_CANVAS_COLOR_BLACK;
            if (col != curColor) {
                displayCanvasSetFillColor(canvas, col);
                curColor = col;
            }
            displayCanvasFillRect(canvas, xBase + x0, yBase + r, x - x0, 1);
        }
    }
}

void osdGraphicsRenderBootLogo(displayCanvas_t *canvas)
{
    if (!canvas) {
        return;
    }
    for (uint8_t slice = 0u; slice < OSD_GFX_BOOT_LOGO_SLICES; slice++) {
        osdGraphicsRenderBootLogoSlice(canvas, slice);
    }
}

#endif // ENABLE_OSD_GRAPHICS
