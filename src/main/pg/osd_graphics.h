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

#include <stdint.h>

#include "pg/pg.h"

typedef enum {
    OSD_GFX_CROSSHAIR_OFF = 0,
    OSD_GFX_CROSSHAIR_DOT,
    OSD_GFX_CROSSHAIR_OPEN_RETICLE,
    OSD_GFX_CROSSHAIR_BRACKETS,
    OSD_GFX_CROSSHAIR_CIRCLE,
    OSD_GFX_CROSSHAIR_DYNAMIC_G,
    OSD_GFX_CROSSHAIR_COUNT
} osdGfxCrosshairStyle_e;

typedef enum {
    OSD_GFX_AHI_OFF = 0,
    OSD_GFX_AHI_MINIMAL_WINGS,
    OSD_GFX_AHI_FULL_LINE,
    OSD_GFX_AHI_PITCH_LADDER,
    OSD_GFX_AHI_SHADED_GROUND,
    OSD_GFX_AHI_FIGHTER_HUD,
    OSD_GFX_AHI_COUNT
} osdGfxAhiStyle_e;

typedef enum {
    OSD_GFX_BATTERY_OFF = 0,
    OSD_GFX_BATTERY_PERIPHERAL_BAR,
    OSD_GFX_BATTERY_HORIZONTAL_BAR,
    OSD_GFX_BATTERY_CENTER_ARC,
    OSD_GFX_BATTERY_RETURN_MARGIN,
    OSD_GFX_BATTERY_SAG_BAR,
    OSD_GFX_BATTERY_COUNT
} osdGfxBatteryStyle_e;

typedef enum {
    OSD_GFX_LQ_OFF = 0,
    OSD_GFX_LQ_PERIPHERAL_BAR,
    OSD_GFX_LQ_HORIZONTAL_BAR,
    OSD_GFX_LQ_SPARKLINE,
    OSD_GFX_LQ_COUNT
} osdGfxLqStyle_e;

typedef enum {
    OSD_GFX_THROTTLE_OFF = 0,
    OSD_GFX_THROTTLE_VERTICAL_BAR,
    OSD_GFX_THROTTLE_SPARKLINE,
    OSD_GFX_THROTTLE_MOTORS,
    OSD_GFX_THROTTLE_COUNT
} osdGfxThrottleStyle_e;

typedef enum {
    OSD_GFX_HOME_ARROW_OFF = 0,
    OSD_GFX_HOME_ARROW_VECTOR,
    OSD_GFX_HOME_ARROW_COUNT
} osdGfxHomeArrowStyle_e;

typedef enum {
    OSD_GFX_COMPASS_OFF = 0,
    OSD_GFX_COMPASS_TAPE,
    OSD_GFX_COMPASS_COUNT
} osdGfxCompassStyle_e;

typedef enum {
    OSD_GFX_RADAR_OFF = 0,
    OSD_GFX_RADAR_HEADING_UP,
    OSD_GFX_RADAR_NORTH_UP,
    OSD_GFX_RADAR_COUNT
} osdGfxRadarStyle_e;

typedef enum {
    OSD_GFX_STICKS_OFF = 0,
    OSD_GFX_STICKS_BOX_DOT,
    OSD_GFX_STICKS_BOX_TRAIL,
    OSD_GFX_STICKS_COUNT
} osdGfxSticksStyle_e;

typedef enum {
    OSD_GFX_FRAMING_OFF = 0,
    OSD_GFX_FRAMING_THIRDS,
    OSD_GFX_FRAMING_16_9,
    OSD_GFX_FRAMING_239_1,
    OSD_GFX_FRAMING_COUNT
} osdGfxFramingStyle_e;

typedef enum {
    OSD_GFX_LAP_DELTA_OFF = 0,
    OSD_GFX_LAP_DELTA_SIGNED_BAR,
    OSD_GFX_LAP_DELTA_COUNT
} osdGfxLapDeltaStyle_e;

#define OSD_GFX_CAMERA_UPTILT_MAX_DEG  60
#define OSD_GFX_FOV_MIN_DEG            40
#define OSD_GFX_FOV_MAX_DEG            150

typedef struct osdGraphicsConfig_s {
    uint8_t enabled;             // 0 = char fallback only, 1 = render graphical widgets when canvas active
    uint8_t crosshair_style;     // osdGfxCrosshairStyle_e
    uint8_t ahi_style;           // osdGfxAhiStyle_e
    uint8_t ahi_camera_uptilt;   // Camera mounting uptilt in degrees (0..60)
    uint8_t ahi_fov_deg;         // Vertical camera FOV in degrees (40..150)
    uint8_t battery_style;       // osdGfxBatteryStyle_e
    uint8_t lq_style;            // osdGfxLqStyle_e
    uint8_t throttle_style;      // osdGfxThrottleStyle_e
    uint8_t home_arrow_style;    // osdGfxHomeArrowStyle_e
    uint8_t compass_style;       // osdGfxCompassStyle_e
    uint8_t radar_style;         // osdGfxRadarStyle_e
    uint8_t sticks_style;        // osdGfxSticksStyle_e
    uint8_t framing_style;       // osdGfxFramingStyle_e
    uint8_t lap_delta_style;     // osdGfxLapDeltaStyle_e
} osdGraphicsConfig_t;

PG_DECLARE(osdGraphicsConfig_t, osdGraphicsConfig);
