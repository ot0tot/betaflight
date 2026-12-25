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

#include "drivers/display_canvas.h"

#define MAX7456_RASTER_FB_COLS       30u
#define MAX7456_RASTER_FB_WIDTH      120u
#define MAX7456_RASTER_SUBPIXEL_W    360u
#define MAX7456_RASTER_PAL_HEIGHT    288u
#define MAX7456_RASTER_NTSC_HEIGHT   234u
#define MAX7456_RASTER_CTX_STACK_MAX 4u

// Native 1-OSD-pixel micro-alpha LUT codes (disjoint from 0..2 packed 4-px bytes)
#define MAX7456_RASTER_CODE_ALPHA_50_LOUVER   0xECu
#define MAX7456_RASTER_CODE_ALPHA_50_CHECKER  0xEDu
#define MAX7456_RASTER_CODE_ALPHA_33_SMOKED   0xEEu
#define MAX7456_RASTER_CODE_ALPHA_50_FROSTED  0xEFu

typedef struct max7456RasterDrawState_s {
    displayCanvasColor_e strokeColor;
    displayCanvasColor_e fillColor;
    displayCanvasColor_e outlineColor;
    displayCanvasOutlineType_e outlineType;
    uint8_t strokeWidth;
    uint8_t grayLevel;      // 0..255 (used when color == DISPLAY_CANVAS_COLOR_GRAY)
    uint8_t alpha;          // 0..255 (0=transparent, 1..100=33%, 101..191=50%, 192..255=opaque)
    bool inverted;
    bool ctmIsIdentity;
    int16_t clipX0;
    int16_t clipY0;
    int16_t clipX1;
    int16_t clipY1;
    int16_t penX;
    int16_t penY;
    float ctm[6];           // m11, m12, m21, m22, m31, m32
} max7456RasterDrawState_t;

typedef struct max7456RasterCanvas_s {
    uint8_t (*fb)[MAX7456_RASTER_FB_COLS];
    uint16_t height;
    bool isPal;
    bool budgetOverloaded;
    void (*onBeginFrame)(void *ctx);
    void (*onCommitFrame)(void *ctx);
    void *callbackCtx;
    max7456RasterDrawState_t state;
    max7456RasterDrawState_t stack[MAX7456_RASTER_CTX_STACK_MAX];
    uint8_t stackDepth;
} max7456RasterCanvas_t;

void max7456RasterCanvasInit(max7456RasterCanvas_t *ctx,
                             uint8_t (*fb)[MAX7456_RASTER_FB_COLS],
                             uint16_t height,
                             bool isPal);
void max7456RasterCanvasSetBuffer(max7456RasterCanvas_t *ctx,
                                  uint8_t (*fb)[MAX7456_RASTER_FB_COLS]);
void max7456RasterCanvasBind(displayCanvas_t *canvas,
                             max7456RasterCanvas_t *ctx);
void max7456RasterCanvasClear(max7456RasterCanvas_t *ctx);
uint8_t max7456RasterCanvasGetPixel(const max7456RasterCanvas_t *ctx, int x, int y);
