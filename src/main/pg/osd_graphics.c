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

#include "platform.h"

#if ENABLE_OSD_GRAPHICS

#include "pg/pg.h"
#include "pg/pg_ids.h"

#include "pg/osd_graphics.h"

PG_REGISTER_WITH_RESET_TEMPLATE(osdGraphicsConfig_t, osdGraphicsConfig, PG_OSD_GRAPHICS_CONFIG, 0);

PG_RESET_TEMPLATE(osdGraphicsConfig_t, osdGraphicsConfig,
    .enabled = 1,
    .crosshair_style = OSD_GFX_CROSSHAIR_OPEN_RETICLE,
    .ahi_style = OSD_GFX_AHI_MINIMAL_WINGS,
    .ahi_camera_uptilt = 0,
    .ahi_fov_deg = 90,
    .battery_style = OSD_GFX_BATTERY_PERIPHERAL_BAR,
    .lq_style = OSD_GFX_LQ_PERIPHERAL_BAR,
    .throttle_style = OSD_GFX_THROTTLE_VERTICAL_BAR,
    .home_arrow_style = OSD_GFX_HOME_ARROW_VECTOR,
    .compass_style = OSD_GFX_COMPASS_TAPE,
    .radar_style = OSD_GFX_RADAR_HEADING_UP,
    .sticks_style = OSD_GFX_STICKS_BOX_TRAIL,
    .framing_style = OSD_GFX_FRAMING_THIRDS,
    .lap_delta_style = OSD_GFX_LAP_DELTA_SIGNED_BAR,
);

#endif // ENABLE_OSD_GRAPHICS
