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

#if ENABLE_MAX7456_RASTER
#include "drivers/time.h"

struct displayCanvas_s;

bool max7456ReadyForRaster(void);
bool max7456RasterClaimsSpiBus(uint8_t spiDevice, bool forStorage);
bool max7456RasterFontPresent(void);
void max7456RepaintAfterRaster(void);
const uint8_t *max7456GetForegroundBuffer(void);

void max7456RasterInvalidateFont(void);
bool max7456RasterStopSync(void);
bool max7456RasterIsActive(void);
bool max7456RasterIsRunning(void);
bool max7456RasterNeedsTick(void);
bool max7456RasterBoostPriority(void);
void max7456RasterMainTick(void);
void max7456RasterPublishTextFrame(bool suppressWidgets, bool bootSplash);
bool max7456RasterGetCanvas(struct displayCanvas_s *canvas);
void max7456RasterStartBootSplash(timeUs_t splashDurationUs);
void max7456RasterPollBootSplash(void);
bool max7456RasterIsBootSplashActive(void);
#endif
