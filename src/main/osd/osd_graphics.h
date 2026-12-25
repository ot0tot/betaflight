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

#include <stdbool.h>
#include <stdint.h>

#include "drivers/display.h"
#include "drivers/display_canvas.h"
#include "osd/osd.h"
#include "pg/osd_graphics.h"

#define OSD_GFX_RADAR_TRAIL_MAX      16u
#define OSD_GFX_STICK_TRAIL_MAX       8u
#define OSD_GFX_HISTORY_LEN          32u
#define OSD_GFX_RETURN_MARGIN_INVALID (-128)
#define OSD_GFX_RETURN_RESERVE_PCT    15u

typedef struct osdGraphicsTrailPoint_s {
    int16_t eastM;   // meters east of home
    int16_t northM;  // meters north of home
} osdGraphicsTrailPoint_t;

typedef struct osdGraphicsStickPoint_s {
    int8_t xPct;     // -100..+100
    int8_t yPct;     // -100..+100
} osdGraphicsStickPoint_t;

typedef struct osdGraphicsTelemetry_s {
    bool hasAttitude;          // true when SENSOR_ACC is present and enabled
    float rollDeg;             // +right wing down
    float pitchDeg;            // +nose down (Betaflight attitude.values.pitch / 10.0f)
    float headingDeg;          // 0..360 deg (0 = North)
    uint8_t batteryPercent;    // 0..100 remaining
    uint16_t cellVoltageCv;    // centivolts (e.g. 372 = 3.72 V)
    uint16_t batteryCapMah;    // configured battery capacity (mAh)
    uint16_t mahPerKm;         // recent efficiency (mAh/km, 0 = unavailable)
    bool batteryWarning;
    bool batteryCritical;
    uint8_t linkQualityPct;    // 0..100
    uint8_t linkQualityAlarmPct; // configured alarm threshold (0..100)
    bool linkQualityWarning;
    uint8_t throttlePct;       // 0..100
    uint8_t throttlePeakPct;   // 0..100 decaying peak
    bool hasGpsHome;
    float homeDirectionDeg;    // relative bearing to true home (-180..+180 deg, 0 = ahead)
    uint16_t homeDistanceM;
    uint8_t radarTrailCount;
    osdGraphicsTrailPoint_t radarTrail[OSD_GFX_RADAR_TRAIL_MAX];
    osdGraphicsStickPoint_t leftStick;
    osdGraphicsStickPoint_t rightStick;
    uint8_t stickTrailCount;
    osdGraphicsStickPoint_t leftStickTrail[OSD_GFX_STICK_TRAIL_MAX];
    osdGraphicsStickPoint_t rightStickTrail[OSD_GFX_STICK_TRAIL_MAX];
    bool hasLapDelta;
    int32_t lapDeltaMs;        // completed lap minus the best before that lap
    bool ahInvert;
    uint8_t ahMaxPitchDeg;
    uint8_t ahMaxRollDeg;
    bool blinkPhase;
    float gForce;
    float yawRateDegS;
    int16_t varioCms;
    uint8_t batterySagPct;
    uint8_t motorCount;
    uint8_t motorPct[4];
    uint8_t throttleHistory[OSD_GFX_HISTORY_LEN];
    uint8_t throttleHistoryCount;
    uint8_t lqHistory[OSD_GFX_HISTORY_LEN];
    uint8_t lqHistoryCount;
} osdGraphicsTelemetry_t;

bool osdGraphicsShouldUpdate(displayCanvasPriority_e priority, uint32_t frameIndex, bool budgetOverloaded);
displayCanvasPriority_e osdGraphicsElementPriority(osd_items_e item, const osdGraphicsTelemetry_t *telemetry);
float osdGraphicsComputeCameraPitchDeg(float rawPitchDeg, uint8_t cameraUptiltDeg, bool ahInvert, uint8_t maxPitchDeg);
int8_t osdGraphicsComputeReturnMarginPct(uint8_t batteryPercent,
                                         uint16_t homeDistanceM,
                                         uint16_t mahPerKm,
                                         uint16_t batteryCapMah,
                                         uint8_t reservePct);
uint16_t osdGraphicsSelectRadarRangeM(uint16_t homeDistanceM);

void osdGraphicsCaptureTelemetry(osdGraphicsTelemetry_t *telemetry);
bool osdGraphicsHandlesItem(const osdGraphicsConfig_t *cfg,
                            osd_items_e item,
                            const osdGraphicsTelemetry_t *telemetry);
bool osdGraphicsIsItemHandled(const displayPort_t *displayPort, osd_items_e item);
void osdGraphicsSetDeferredRender(bool deferred);
bool osdGraphicsRenderElement(displayCanvas_t *canvas,
                              const osdGraphicsConfig_t *cfg,
                              osd_items_e item,
                              uint8_t elemPosX,
                              uint8_t elemPosY,
                              const osdGraphicsTelemetry_t *telemetry);
bool osdGraphicsTryDrawElement(displayPort_t *displayPort,
                               osd_items_e item,
                               uint8_t elemPosX,
                               uint8_t elemPosY);
void osdGraphicsRenderActiveFrame(displayCanvas_t *canvas,
                                  uint32_t frameIndex,
                                  bool budgetOverloaded,
                                  bool retainedBuffer);
typedef enum {
    OSD_GFX_LAYER_ALL = 0,
    OSD_GFX_LAYER_SLOW,
    OSD_GFX_LAYER_FAST,
} osdGfxLayer_e;

bool osdGraphicsRenderActiveSlice(displayCanvas_t *canvas,
                                  const osdGraphicsTelemetry_t *telemetry,
                                  uint8_t *sliceCursor,
                                  uint32_t frameIndex,
                                  bool budgetOverloaded,
                                  bool retainedBuffer,
                                  uint8_t *executedTag);
bool osdGraphicsRenderActiveSliceLayer(displayCanvas_t *canvas,
                                       const osdGraphicsTelemetry_t *telemetry,
                                       uint8_t *sliceCursor,
                                       uint32_t frameIndex,
                                       bool budgetOverloaded,
                                       bool retainedBuffer,
                                       osdGfxLayer_e layer,
                                       uint8_t *executedTag);
uint8_t osdGraphicsPeekNextSliceTag(uint8_t sliceCursor,
                                    const osdGraphicsTelemetry_t *telemetry,
                                    uint32_t frameIndex,
                                    bool budgetOverloaded,
                                    bool retainedBuffer);
uint8_t osdGraphicsPeekNextSliceTagLayer(uint8_t sliceCursor,
                                         const osdGraphicsTelemetry_t *telemetry,
                                         uint32_t frameIndex,
                                         bool budgetOverloaded,
                                         bool retainedBuffer,
                                         osdGfxLayer_e layer);
uint32_t osdGraphicsConfigHash(void);

#define OSD_GFX_BOOT_LOGO_ROWS   72u
#define OSD_GFX_BOOT_LOGO_COLS   26u
#define OSD_GFX_BOOT_LOGO_SLICES 4u
const uint8_t *osdGraphicsGetStockBootLogoRow(uint8_t row);
void osdGraphicsRenderBootLogoSlice(displayCanvas_t *canvas, uint8_t slice);
void osdGraphicsRenderBootLogo(displayCanvas_t *canvas);
