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
#include <stdlib.h>
#include <string.h>

#include "platform.h"

#if ENABLE_OSD_GRAPHICS

#include "common/maths.h"
#include "common/utils.h"

#include "drivers/display_canvas.h"
#include "drivers/max7456_raster_canvas.h"

#define RASTER_PX_BLACK   0u
#define RASTER_PX_TRANS   1u
#define RASTER_PX_WHITE   2u
#define RASTER_BYTE_TRANS 0x55u

static const uint8_t rasterBayer4x4[16] = {
     0,  8,  2, 10,
    12,  4, 14,  6,
     3, 11,  1,  9,
    15,  7, 13,  5,
};

typedef struct {
    char ch;
    uint8_t col[5];
} rasterFont5x7_t;

static const rasterFont5x7_t rasterFont5x7[] = {
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00}},
    {'%', {0x23, 0x13, 0x08, 0x64, 0x62}},
    {'+', {0x08, 0x08, 0x3E, 0x08, 0x08}},
    {'-', {0x08, 0x08, 0x08, 0x08, 0x08}},
    {'.', {0x00, 0x60, 0x60, 0x00, 0x00}},
    {'/', {0x20, 0x10, 0x08, 0x04, 0x02}},
    {':', {0x00, 0x36, 0x36, 0x00, 0x00}},
    {'0', {0x3E, 0x51, 0x49, 0x45, 0x3E}},
    {'1', {0x00, 0x42, 0x7F, 0x40, 0x00}},
    {'2', {0x42, 0x61, 0x51, 0x49, 0x46}},
    {'3', {0x21, 0x41, 0x45, 0x4B, 0x31}},
    {'4', {0x18, 0x14, 0x12, 0x7F, 0x10}},
    {'5', {0x27, 0x45, 0x45, 0x45, 0x39}},
    {'6', {0x3C, 0x4A, 0x49, 0x49, 0x30}},
    {'7', {0x01, 0x71, 0x09, 0x05, 0x03}},
    {'8', {0x36, 0x49, 0x49, 0x49, 0x36}},
    {'9', {0x06, 0x49, 0x49, 0x29, 0x1E}},
    {'A', {0x7E, 0x11, 0x11, 0x11, 0x7E}},
    {'B', {0x7F, 0x49, 0x49, 0x49, 0x36}},
    {'C', {0x3E, 0x41, 0x41, 0x41, 0x22}},
    {'D', {0x7F, 0x41, 0x41, 0x22, 0x1C}},
    {'E', {0x7F, 0x49, 0x49, 0x49, 0x41}},
    {'F', {0x7F, 0x09, 0x09, 0x09, 0x01}},
    {'G', {0x3E, 0x41, 0x49, 0x49, 0x7A}},
    {'H', {0x7F, 0x08, 0x08, 0x08, 0x7F}},
    {'I', {0x00, 0x41, 0x7F, 0x41, 0x00}},
    {'K', {0x7F, 0x08, 0x14, 0x22, 0x41}},
    {'L', {0x7F, 0x40, 0x40, 0x40, 0x40}},
    {'M', {0x7F, 0x02, 0x0C, 0x02, 0x7F}},
    {'N', {0x7F, 0x04, 0x08, 0x10, 0x7F}},
    {'O', {0x3E, 0x41, 0x41, 0x41, 0x3E}},
    {'P', {0x7F, 0x09, 0x09, 0x09, 0x06}},
    {'Q', {0x3E, 0x41, 0x51, 0x21, 0x5E}},
    {'R', {0x7F, 0x09, 0x19, 0x29, 0x46}},
    {'S', {0x46, 0x49, 0x49, 0x49, 0x31}},
    {'T', {0x01, 0x01, 0x7F, 0x01, 0x01}},
    {'U', {0x3F, 0x40, 0x40, 0x40, 0x3F}},
    {'V', {0x1F, 0x20, 0x40, 0x20, 0x1F}},
    {'W', {0x3F, 0x40, 0x38, 0x40, 0x3F}},
    {'X', {0x63, 0x14, 0x08, 0x14, 0x63}},
    {'Y', {0x07, 0x08, 0x70, 0x08, 0x07}},
    {'Z', {0x61, 0x51, 0x49, 0x45, 0x43}},
};

static void rasterResetState(max7456RasterCanvas_t *ctx)
{
    max7456RasterDrawState_t *s = &ctx->state;
    s->strokeColor = DISPLAY_CANVAS_COLOR_WHITE;
    s->fillColor = DISPLAY_CANVAS_COLOR_BLACK;
    s->outlineColor = DISPLAY_CANVAS_COLOR_BLACK;
    s->outlineType = DISPLAY_CANVAS_OUTLINE_TYPE_NONE;
    s->strokeWidth = 1;
    s->grayLevel = 128;
    s->alpha = 255;
    s->inverted = false;
    s->ctmIsIdentity = true;
    s->clipX0 = 0;
    s->clipY0 = 0;
    s->clipX1 = (int16_t)MAX7456_RASTER_FB_WIDTH;
    s->clipY1 = (int16_t)ctx->height;
    s->penX = 0;
    s->penY = 0;
    s->ctm[0] = 1.0f;
    s->ctm[1] = 0.0f;
    s->ctm[2] = 0.0f;
    s->ctm[3] = 1.0f;
    s->ctm[4] = 0.0f;
    s->ctm[5] = 0.0f;
}

static inline int rasterRound(float v)
{
    return (int)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

static inline void rasterTransformPoint(const max7456RasterDrawState_t *s, int x, int y, int *ox, int *oy)
{
    if (s->ctmIsIdentity) {
        *ox = x;
        *oy = y;
        return;
    }
    const float fx = (float)x;
    const float fy = (float)y;
    *ox = rasterRound(fx * s->ctm[0] + fy * s->ctm[2] + s->ctm[4]);
    *oy = rasterRound(fx * s->ctm[1] + fy * s->ctm[3] + s->ctm[5]);
}

static inline uint8_t rasterResolvePixel(const max7456RasterDrawState_t *s, int x, int y, displayCanvasColor_e color)
{
    if (s->alpha == 0) {
        return RASTER_PX_TRANS;
    }
    if (color == DISPLAY_CANVAS_COLOR_TRANSPARENT) {
        return RASTER_PX_TRANS;
    }

    uint8_t px;
    if (color == DISPLAY_CANVAS_COLOR_GRAY) {
        const int level = ((int)s->grayLevel * 16 + 127) >> 8;
        if (level <= 0) {
            px = RASTER_PX_BLACK;
        } else if (level >= 16) {
            px = RASTER_PX_WHITE;
        } else {
            const uint8_t b = rasterBayer4x4[((y & 3) << 2) | (x & 3)];
            if (level <= 8) {
                px = (level * 2 > (int)b) ? RASTER_PX_TRANS : RASTER_PX_BLACK;
            } else {
                px = ((level - 8) * 2 > (int)b) ? RASTER_PX_WHITE : RASTER_PX_TRANS;
            }
        }
    } else {
        px = (color == DISPLAY_CANVAS_COLOR_WHITE) ? RASTER_PX_WHITE : RASTER_PX_BLACK;
    }

    if (s->inverted) {
        if (px == RASTER_PX_WHITE) {
            px = RASTER_PX_BLACK;
        } else if (px == RASTER_PX_BLACK) {
            px = RASTER_PX_WHITE;
        }
    }

    if (s->alpha < 192 && px != RASTER_PX_TRANS) {
        const uint8_t b = rasterBayer4x4[((y & 3) << 2) | (x & 3)];
        const int threshold = ((int)s->alpha * 16) >> 8;
        if ((int)b >= threshold) {
            return RASTER_PX_TRANS;
        }
    }
    return px;
}

static inline void rasterPutRawPixel(max7456RasterCanvas_t *ctx, int x, int y, uint8_t px)
{
    const max7456RasterDrawState_t *s = &ctx->state;
    if (!ctx->fb || x < s->clipX0 || x >= s->clipX1 || y < s->clipY0 || y >= s->clipY1) {
        return;
    }
    if ((unsigned)x >= MAX7456_RASTER_FB_WIDTH || (unsigned)y >= ctx->height) {
        return;
    }
    const uint8_t col = (uint8_t)(x >> 2);
    if (ctx->fb[y][col] >= 0xC0u) {
        ctx->fb[y][col] = RASTER_BYTE_TRANS;
    }
    const uint8_t shift = (uint8_t)(6u - 2u * (x & 3));
    ctx->fb[y][col] = (uint8_t)((ctx->fb[y][col] & ~(3u << shift)) | ((px & 3u) << shift));
}

static void rasterPutColorPixel(max7456RasterCanvas_t *ctx, int x, int y, displayCanvasColor_e color)
{
    const uint8_t px = rasterResolvePixel(&ctx->state, x, y, color);
    rasterPutRawPixel(ctx, x, y, px);
}

static void rasterFillSpan(max7456RasterCanvas_t *ctx, int y, int x0, int x1, displayCanvasColor_e color)
{
    const max7456RasterDrawState_t *s = &ctx->state;
    if (!ctx->fb || y < s->clipY0 || y >= s->clipY1 || (unsigned)y >= ctx->height) {
        return;
    }
    if (x0 < s->clipX0) {
        x0 = s->clipX0;
    }
    if (x1 > s->clipX1) {
        x1 = s->clipX1;
    }
    if (x0 < 0) {
        x0 = 0;
    }
    if (x1 > (int)MAX7456_RASTER_FB_WIDTH) {
        x1 = (int)MAX7456_RASTER_FB_WIDTH;
    }
    if (x1 <= x0) {
        return;
    }

    // Fast byte-aligned path for solid colors and native micro-alpha tint codes
    bool useByteFast = false;
    uint8_t fillByte = RASTER_BYTE_TRANS;
    if (s->alpha == 0 || color == DISPLAY_CANVAS_COLOR_TRANSPARENT) {
        useByteFast = true;
        fillByte = RASTER_BYTE_TRANS;
    } else if (color == DISPLAY_CANVAS_COLOR_BLACK || color == DISPLAY_CANVAS_COLOR_WHITE) {
        const bool isWhite = (color == DISPLAY_CANVAS_COLOR_WHITE) ^ s->inverted;
        if (s->alpha >= 192) {
            useByteFast = true;
            fillByte = isWhite ? 0xAAu : 0x00u;
        } else if (s->alpha <= 100 && !isWhite) {
            useByteFast = true;
            fillByte = MAX7456_RASTER_CODE_ALPHA_33_SMOKED;
        } else if (s->alpha > 100 && s->alpha < 192) {
            useByteFast = true;
            fillByte = isWhite ? MAX7456_RASTER_CODE_ALPHA_50_FROSTED : MAX7456_RASTER_CODE_ALPHA_50_CHECKER;
        }
    }

    if (useByteFast) {
        int x = x0;
        while (x < x1 && (x & 3) != 0) {
            rasterPutColorPixel(ctx, x++, y, color);
        }
        while (x + 4 <= x1) {
            ctx->fb[y][x >> 2] = fillByte;
            x += 4;
        }
        while (x < x1) {
            rasterPutColorPixel(ctx, x++, y, color);
        }
        return;
    }

    for (int x = x0; x < x1; x++) {
        rasterPutColorPixel(ctx, x, y, color);
    }
}

static void rasterDrawStrokeDot(max7456RasterCanvas_t *ctx, int x, int y, displayCanvasColor_e color)
{
    const max7456RasterDrawState_t *s = &ctx->state;
    const int w = (s->strokeWidth > 1) ? (int)s->strokeWidth : 1;
    const int half = w / 2;
    for (int dy = -half; dy < w - half; dy++) {
        for (int dx = -half; dx < w - half; dx++) {
            rasterPutColorPixel(ctx, x + dx, y + dy, color);
        }
    }
}

static inline bool rasterTrySolidPx(const max7456RasterDrawState_t *s, displayCanvasColor_e color, uint8_t *pxOut)
{
    if (s->alpha == 0 || color == DISPLAY_CANVAS_COLOR_TRANSPARENT) {
        *pxOut = RASTER_PX_TRANS;
        return true;
    }
    if (color == DISPLAY_CANVAS_COLOR_GRAY || s->alpha < 192) {
        return false;
    }
    uint8_t px = (color == DISPLAY_CANVAS_COLOR_WHITE) ? RASTER_PX_WHITE : RASTER_PX_BLACK;
    if (s->inverted) {
        px = (px == RASTER_PX_WHITE) ? RASTER_PX_BLACK : RASTER_PX_WHITE;
    }
    *pxOut = px;
    return true;
}

static inline void rasterPutFastPixelUnchecked(max7456RasterCanvas_t *ctx, int x, int y, uint8_t px)
{
    const uint8_t col = (uint8_t)(x >> 2);
    uint8_t b = ctx->fb[y][col];
    if (b >= 0xC0u) {
        b = RASTER_BYTE_TRANS;
    }
    const uint8_t shift = (uint8_t)(6u - 2u * (x & 3));
    ctx->fb[y][col] = (uint8_t)((b & ~(3u << shift)) | (px << shift));
}

static void rasterDrawLineRaw(max7456RasterCanvas_t *ctx, int x0, int y0, int x1, int y1, displayCanvasColor_e color)
{
    const max7456RasterDrawState_t *s = &ctx->state;
    const bool thin = (s->strokeWidth <= 1u);
    uint8_t solidPx = RASTER_PX_WHITE;
    const bool canSolid = rasterTrySolidPx(s, color, &solidPx);
    const bool isSolid = thin && canSolid;

    if (thin && y0 == y1) {
        const int xa = MIN(x0, x1);
        const int xb = MAX(x0, x1) + 1;
        rasterFillSpan(ctx, y0, xa, xb, color);
        return;
    }
    if (isSolid && x0 == x1) {
        if (!ctx->fb || x0 < s->clipX0 || x0 >= s->clipX1 || (unsigned)x0 >= MAX7456_RASTER_FB_WIDTH) {
            return;
        }
        int ya = MAX(MIN(y0, y1), MAX(0, (int)s->clipY0));
        int yb = MIN(MAX(y0, y1), MIN((int)ctx->height - 1, (int)s->clipY1 - 1));
        if (ya > yb) {
            return;
        }
        const uint8_t col = (uint8_t)(x0 >> 2);
        const uint8_t shift = (uint8_t)(6u - 2u * (x0 & 3));
        const uint8_t clearMask = (uint8_t)~(3u << shift);
        const uint8_t setBits = (uint8_t)(solidPx << shift);
        uint8_t *p = &ctx->fb[ya][col];
        for (int yy = ya; yy <= yb; yy++, p += MAX7456_RASTER_FB_COLS) {
            uint8_t b = *p;
            if (b >= 0xC0u) {
                b = RASTER_BYTE_TRANS;
            }
            *p = (uint8_t)((b & clearMask) | setBits);
        }
        return;
    }

    int dx = abs(x1 - x0);
    const int sx = (x0 < x1) ? 1 : -1;
    int dy = -abs(y1 - y0);
    const int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    if (canSolid) {
        const int cx0 = MAX(0, (int)s->clipX0);
        const int cx1 = MIN((int)MAX7456_RASTER_FB_WIDTH, (int)s->clipX1);
        const int cy0 = MAX(0, (int)s->clipY0);
        const int cy1 = MIN((int)ctx->height, (int)s->clipY1);
        if (thin) {
            if (ctx->fb && x0 >= cx0 && x0 < cx1 && x1 >= cx0 && x1 < cx1
                && y0 >= cy0 && y0 < cy1 && y1 >= cy0 && y1 < cy1) {
                uint8_t *rowPtr = ctx->fb[y0];
                const int rowStep = sy * (int)MAX7456_RASTER_FB_COLS;
                for (;;) {
                    const uint8_t col = (uint8_t)(x0 >> 2);
                    uint8_t b = rowPtr[col];
                    if (b >= 0xC0u) {
                        b = RASTER_BYTE_TRANS;
                    }
                    const uint8_t shift = (uint8_t)(6u - 2u * (x0 & 3));
                    rowPtr[col] = (uint8_t)((b & ~(3u << shift)) | (solidPx << shift));
                    if (x0 == x1 && y0 == y1) {
                        break;
                    }
                    const int e2 = 2 * err;
                    if (e2 >= dy) {
                        err += dy;
                        x0 += sx;
                    }
                    if (e2 <= dx) {
                        err += dx;
                        y0 += sy;
                        rowPtr += rowStep;
                    }
                }
                return;
            }
            for (;;) {
                if (x0 >= cx0 && x0 < cx1 && y0 >= cy0 && y0 < cy1) {
                    rasterPutFastPixelUnchecked(ctx, x0, y0, solidPx);
                }
                if (x0 == x1 && y0 == y1) {
                    break;
                }
                const int e2 = 2 * err;
                if (e2 >= dy) {
                    err += dy;
                    x0 += sx;
                }
                if (e2 <= dx) {
                    err += dx;
                    y0 += sy;
                }
            }
        } else {
            const int w = (int)s->strokeWidth;
            const int half = w / 2;
            for (;;) {
                for (int oy = -half; oy < w - half; oy++) {
                    const int py = y0 + oy;
                    if (py < cy0 || py >= cy1) {
                        continue;
                    }
                    for (int ox = -half; ox < w - half; ox++) {
                        const int px = x0 + ox;
                        if (px >= cx0 && px < cx1) {
                            rasterPutFastPixelUnchecked(ctx, px, py, solidPx);
                        }
                    }
                }
                if (x0 == x1 && y0 == y1) {
                    break;
                }
                const int e2 = 2 * err;
                if (e2 >= dy) {
                    err += dy;
                    x0 += sx;
                }
                if (e2 <= dx) {
                    err += dx;
                    y0 += sy;
                }
            }
        }
        return;
    }

    for (;;) {
        rasterDrawStrokeDot(ctx, x0, y0, color);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void rasterStrokeLine(max7456RasterCanvas_t *ctx, int x0, int y0, int x1, int y1)
{
    const max7456RasterDrawState_t *s = &ctx->state;
    // Single-pass Bresenham for thin solid lines with bottom drop-outline (AHI, ladder, center arc)
    if (s->outlineType == DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM && s->strokeWidth <= 1u && y0 != y1 && ctx->fb) {
        uint8_t fgPx = RASTER_PX_WHITE;
        uint8_t outPx = RASTER_PX_BLACK;
        if (rasterTrySolidPx(s, s->strokeColor, &fgPx) && rasterTrySolidPx(s, s->outlineColor, &outPx)) {
            if (y0 > y1) {
                int t = x0; x0 = x1; x1 = t;
                t = y0; y0 = y1; y1 = t;
            }
            const int cx0 = MAX(0, (int)s->clipX0);
            const int cx1 = MIN((int)MAX7456_RASTER_FB_WIDTH, (int)s->clipX1);
            const int cy0 = MAX(0, (int)s->clipY0);
            const int cy1 = MIN((int)ctx->height, (int)s->clipY1);
            const int dx = abs(x1 - x0);
            const int sx = (x0 < x1) ? 1 : -1;
            const int dy = -(y1 - y0);
            int err = dx + dy;
            const bool inside = (x0 >= cx0 && x0 < cx1 && x1 >= cx0 && x1 < cx1
                                 && y0 >= cy0 && (y1 + 1) < cy1);
            if (inside) {
                uint8_t *rowPtr = ctx->fb[y0];
                for (;;) {
                    const uint8_t col = (uint8_t)(x0 >> 2);
                    const uint8_t shift = (uint8_t)(6u - 2u * (x0 & 3));
                    const uint8_t mask = (uint8_t)~(3u << shift);
                    uint8_t b1 = rowPtr[MAX7456_RASTER_FB_COLS + col];
                    if (b1 >= 0xC0u) {
                        b1 = RASTER_BYTE_TRANS;
                    }
                    rowPtr[MAX7456_RASTER_FB_COLS + col] = (uint8_t)((b1 & mask) | (outPx << shift));
                    uint8_t b0 = rowPtr[col];
                    if (b0 >= 0xC0u) {
                        b0 = RASTER_BYTE_TRANS;
                    }
                    rowPtr[col] = (uint8_t)((b0 & mask) | (fgPx << shift));
                    if (x0 == x1 && y0 == y1) {
                        break;
                    }
                    const int e2 = 2 * err;
                    if (e2 >= dy) {
                        err += dy;
                        x0 += sx;
                    }
                    if (e2 <= dx) {
                        err += dx;
                        y0++;
                        rowPtr += MAX7456_RASTER_FB_COLS;
                    }
                }
                return;
            }
            for (;;) {
                if (x0 >= cx0 && x0 < cx1) {
                    if ((y0 + 1) >= cy0 && (y0 + 1) < cy1) {
                        rasterPutFastPixelUnchecked(ctx, x0, y0 + 1, outPx);
                    }
                    if (y0 >= cy0 && y0 < cy1) {
                        rasterPutFastPixelUnchecked(ctx, x0, y0, fgPx);
                    }
                }
                if (x0 == x1 && y0 == y1) {
                    break;
                }
                const int e2 = 2 * err;
                if (e2 >= dy) {
                    err += dy;
                    x0 += sx;
                }
                if (e2 <= dx) {
                    err += dx;
                    y0++;
                }
            }
            return;
        }
    }
    if (s->outlineType != DISPLAY_CANVAS_OUTLINE_TYPE_NONE) {
        if (s->outlineType & DISPLAY_CANVAS_OUTLINE_TYPE_TOP) {
            rasterDrawLineRaw(ctx, x0, y0 - 1, x1, y1 - 1, s->outlineColor);
        }
        if (s->outlineType & DISPLAY_CANVAS_OUTLINE_TYPE_BOTTOM) {
            rasterDrawLineRaw(ctx, x0, y0 + 1, x1, y1 + 1, s->outlineColor);
        }
        if (s->outlineType & DISPLAY_CANVAS_OUTLINE_TYPE_LEFT) {
            rasterDrawLineRaw(ctx, x0 - 1, y0, x1 - 1, y1, s->outlineColor);
        }
        if (s->outlineType & DISPLAY_CANVAS_OUTLINE_TYPE_RIGHT) {
            rasterDrawLineRaw(ctx, x0 + 1, y0, x1 + 1, y1, s->outlineColor);
        }
    }
    rasterDrawLineRaw(ctx, x0, y0, x1, y1, s->strokeColor);
}

// ============================================================================
// displayCanvasVTable_t implementation
// ============================================================================

static void setStrokeColor(displayCanvas_t *displayCanvas, displayCanvasColor_e color)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.strokeColor = color;
}

static void setFillColor(displayCanvas_t *displayCanvas, displayCanvasColor_e color)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.fillColor = color;
}

static void setStrokeAndFillColor(displayCanvas_t *displayCanvas, displayCanvasColor_e color)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.strokeColor = color;
    ctx->state.fillColor = color;
}

static void setColorInversion(displayCanvas_t *displayCanvas, bool inverted)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.inverted = inverted;
}

// Keep one copy of the transformed pixel path for both canvas callbacks.
static __attribute__((noinline)) void setPixel(displayCanvas_t *displayCanvas, int x, int y, displayCanvasColor_e color)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    const max7456RasterDrawState_t *s = &ctx->state;
    uint8_t solidPx = RASTER_PX_WHITE;
    if (s->ctmIsIdentity && ctx->fb && rasterTrySolidPx(s, color, &solidPx)) {
        if (x >= s->clipX0 && x < s->clipX1 && y >= s->clipY0 && y < s->clipY1
            && (unsigned)x < MAX7456_RASTER_FB_WIDTH && (unsigned)y < ctx->height) {
            const uint8_t col = (uint8_t)(x >> 2);
            uint8_t b = ctx->fb[y][col];
            if (b >= 0xC0u) {
                b = RASTER_BYTE_TRANS;
            }
            const uint8_t sh = (uint8_t)(6u - 2u * (x & 3));
            ctx->fb[y][col] = (uint8_t)((b & ~(3u << sh)) | (solidPx << sh));
        }
        return;
    }
    int tx, ty;
    rasterTransformPoint(s, x, y, &tx, &ty);
    rasterPutColorPixel(ctx, tx, ty, color);
}

static void setPixelToStrokeColor(displayCanvas_t *displayCanvas, int x, int y)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    setPixel(displayCanvas, x, y, ctx->state.strokeColor);
}

static void setPixelToFillColor(displayCanvas_t *displayCanvas, int x, int y)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    setPixel(displayCanvas, x, y, ctx->state.fillColor);
}

static void setStrokeWidth(displayCanvas_t *displayCanvas, unsigned w)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.strokeWidth = (w > 8u) ? 8u : (uint8_t)(w ? w : 1u);
}

static void setLineOutlineType(displayCanvas_t *displayCanvas, displayCanvasOutlineType_e outlineType)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.outlineType = outlineType;
}

static void setLineOutlineColor(displayCanvas_t *displayCanvas, displayCanvasColor_e outlineColor)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.outlineColor = outlineColor;
}

static void clipToRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int x0 = MAX(x, 0);
    int y0 = MAX(y, 0);
    int x1 = MIN(x + MAX(w, 0), (int)MAX7456_RASTER_FB_WIDTH);
    int y1 = MIN(y + MAX(h, 0), (int)ctx->height);
    if (x1 < x0) {
        x1 = x0;
    }
    if (y1 < y0) {
        y1 = y0;
    }
    ctx->state.clipX0 = (int16_t)x0;
    ctx->state.clipY0 = (int16_t)y0;
    ctx->state.clipX1 = (int16_t)x1;
    ctx->state.clipY1 = (int16_t)y1;
}

static void clearRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    if (w <= 0 || h <= 0) {
        return;
    }
    for (int yy = y; yy < y + h; yy++) {
        rasterFillSpan(ctx, yy, x, x + w, DISPLAY_CANVAS_COLOR_TRANSPARENT);
    }
}

static void resetDrawingState(displayCanvas_t *displayCanvas)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    rasterResetState(ctx);
}

static const uint8_t *rasterFindGlyph5x7(char c)
{
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }
    for (unsigned i = 0; i < ARRAYLEN(rasterFont5x7); i++) {
        if (rasterFont5x7[i].ch == c) {
            return rasterFont5x7[i].col;
        }
    }
    return rasterFont5x7[0].col;
}

static void rasterDrawGlyph(max7456RasterCanvas_t *ctx, int x, int y, char c,
                            displayCanvasColor_e fg, displayCanvasBitmapOption_t opts)
{
    const uint8_t *cols = rasterFindGlyph5x7(c);
    const bool solidBg = (opts & DISPLAY_CANVAS_BITMAP_OPT_SOLID_BACKGROUND) != 0;
    const bool inv = (opts & DISPLAY_CANVAS_BITMAP_OPT_INVERT_COLORS) != 0;
    displayCanvasColor_e effFg = fg;
    displayCanvasColor_e effBg = ctx->state.fillColor;
    if (inv) {
        effFg = (fg == DISPLAY_CANVAS_COLOR_WHITE) ? DISPLAY_CANVAS_COLOR_BLACK : DISPLAY_CANVAS_COLOR_WHITE;
        effBg = (effBg == DISPLAY_CANVAS_COLOR_BLACK) ? DISPLAY_CANVAS_COLOR_WHITE : DISPLAY_CANVAS_COLOR_BLACK;
    }

    const bool outline = !solidBg && (ctx->state.outlineType != DISPLAY_CANVAS_OUTLINE_TYPE_NONE);
    uint8_t fgPx = RASTER_PX_WHITE;
    uint8_t outPx = RASTER_PX_BLACK;
    const bool fastFg = rasterTrySolidPx(&ctx->state, effFg, &fgPx);
    const bool fastOut = outline && rasterTrySolidPx(&ctx->state, ctx->state.outlineColor, &outPx);

    // Fast path: hoist clip bounds & per-column byte shift/mask when glyph lies wholly inside clip rect
    const max7456RasterDrawState_t *s = &ctx->state;
    if (ctx->fb && !solidBg && fastFg && (!outline || fastOut)
        && x >= MAX(0, (int)s->clipX0) && (x + 6) <= MIN((int)MAX7456_RASTER_FB_WIDTH, (int)s->clipX1)
        && y >= MAX(0, (int)s->clipY0) && (y + 16) <= MIN((int)ctx->height, (int)s->clipY1)) {
        if (outline) {
            for (int cx = 0; cx < 5; cx++) {
                const uint8_t bits = cols[cx];
                if (!bits) {
                    continue;
                }
                const int gx0 = x + cx;
                const int gx1 = gx0 + 1;
                const uint8_t col0 = (uint8_t)(gx0 >> 2);
                const uint8_t sh0 = (uint8_t)(6u - 2u * (gx0 & 3));
                const uint8_t m0 = (uint8_t)~(3u << sh0);
                const uint8_t v0 = (uint8_t)(outPx << sh0);
                const uint8_t col1 = (uint8_t)(gx1 >> 2);
                const uint8_t sh1 = (uint8_t)(6u - 2u * (gx1 & 3));
                const uint8_t m1 = (uint8_t)~(3u << sh1);
                const uint8_t v1 = (uint8_t)(outPx << sh1);
                uint8_t *rowPtr = ctx->fb[y];
                for (int ry = 0; ry < 7; ry++, rowPtr += 2u * MAX7456_RASTER_FB_COLS) {
                    if (((bits >> ry) & 1u) != 0) {
                        uint8_t b = rowPtr[col1];
                        if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                        rowPtr[col1] = (uint8_t)((b & m1) | v1);

                        b = rowPtr[MAX7456_RASTER_FB_COLS + col1];
                        if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                        rowPtr[MAX7456_RASTER_FB_COLS + col1] = (uint8_t)((b & m1) | v1);

                        b = rowPtr[2u * MAX7456_RASTER_FB_COLS + col0];
                        if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                        rowPtr[2u * MAX7456_RASTER_FB_COLS + col0] = (uint8_t)((b & m0) | v0);
                    }
                }
            }
        }
        for (int cx = 0; cx < 5; cx++) {
            const uint8_t bits = cols[cx];
            if (!bits) {
                continue;
            }
            const int gx = x + cx;
            const uint8_t col = (uint8_t)(gx >> 2);
            const uint8_t sh = (uint8_t)(6u - 2u * (gx & 3));
            const uint8_t m = (uint8_t)~(3u << sh);
            const uint8_t v = (uint8_t)(fgPx << sh);
            uint8_t *rowPtr = ctx->fb[y];
            for (int ry = 0; ry < 7; ry++, rowPtr += 2u * MAX7456_RASTER_FB_COLS) {
                if (((bits >> ry) & 1u) != 0) {
                    uint8_t b = rowPtr[col];
                    if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                    rowPtr[col] = (uint8_t)((b & m) | v);

                    b = rowPtr[MAX7456_RASTER_FB_COLS + col];
                    if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                    rowPtr[MAX7456_RASTER_FB_COLS + col] = (uint8_t)((b & m) | v);
                }
            }
        }
        return;
    }

    if (outline) {
        for (int cx = 0; cx < 5; cx++) {
            const uint8_t bits = cols[cx];
            if (!bits) {
                continue;
            }
            for (int ry = 0; ry < 7; ry++) {
                if (((bits >> ry) & 1u) != 0) {
                    const int py = y + ry * 2;
                    if (fastOut) {
                        rasterPutRawPixel(ctx, x + cx + 1, py, outPx);
                        rasterPutRawPixel(ctx, x + cx + 1, py + 1, outPx);
                        rasterPutRawPixel(ctx, x + cx, py + 2, outPx);
                    } else {
                        const displayCanvasColor_e outCol = ctx->state.outlineColor;
                        rasterPutColorPixel(ctx, x + cx + 1, py, outCol);
                        rasterPutColorPixel(ctx, x + cx + 1, py + 1, outCol);
                        rasterPutColorPixel(ctx, x + cx, py + 2, outCol);
                    }
                }
            }
        }
    }

    for (int cx = 0; cx < 5; cx++) {
        const uint8_t bits = cols[cx];
        for (int ry = 0; ry < 7; ry++) {
            const bool on = ((bits >> ry) & 1u) != 0;
            const int py = y + ry * 2;
            if (on) {
                if (fastFg) {
                    rasterPutRawPixel(ctx, x + cx, py, fgPx);
                    rasterPutRawPixel(ctx, x + cx, py + 1, fgPx);
                } else {
                    rasterPutColorPixel(ctx, x + cx, py, effFg);
                    rasterPutColorPixel(ctx, x + cx, py + 1, effFg);
                }
            } else if (solidBg) {
                rasterPutColorPixel(ctx, x + cx, py, effBg);
                rasterPutColorPixel(ctx, x + cx, py + 1, effBg);
            }
        }
    }
}

static void drawCharacter(displayCanvas_t *displayCanvas, int x, int y, uint16_t chr, displayCanvasBitmapOption_t opts)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx, ty;
    rasterTransformPoint(&ctx->state, x, y, &tx, &ty);
    rasterDrawGlyph(ctx, tx, ty, (char)(chr & 0x7Fu), ctx->state.strokeColor, opts);
}

static void drawCharacterMask(displayCanvas_t *displayCanvas, int x, int y, uint16_t chr,
                              displayCanvasColor_e color, displayCanvasBitmapOption_t opts)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx, ty;
    rasterTransformPoint(&ctx->state, x, y, &tx, &ty);
    rasterDrawGlyph(ctx, tx, ty, (char)(chr & 0x7Fu), color, opts);
}

static void drawString(displayCanvas_t *displayCanvas, int x, int y, const char *s, displayCanvasBitmapOption_t opts)
{
    if (!s) {
        return;
    }
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx, ty;
    rasterTransformPoint(&ctx->state, x, y, &tx, &ty);
    while (*s) {
        rasterDrawGlyph(ctx, tx, ty, *s++, ctx->state.strokeColor, opts);
        tx += 6;
    }
}

static void drawStringMask(displayCanvas_t *displayCanvas, int x, int y, const char *s,
                           displayCanvasColor_e color, displayCanvasBitmapOption_t opts)
{
    if (!s) {
        return;
    }
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx, ty;
    rasterTransformPoint(&ctx->state, x, y, &tx, &ty);
    while (*s) {
        rasterDrawGlyph(ctx, tx, ty, *s++, color, opts);
        tx += 6;
    }
}

static void moveToPoint(displayCanvas_t *displayCanvas, int x, int y)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx, ty;
    rasterTransformPoint(&ctx->state, x, y, &tx, &ty);
    ctx->state.penX = (int16_t)tx;
    ctx->state.penY = (int16_t)ty;
}

static void strokeLineToPoint(displayCanvas_t *displayCanvas, int x, int y)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx, ty;
    rasterTransformPoint(&ctx->state, x, y, &tx, &ty);
    rasterStrokeLine(ctx, ctx->state.penX, ctx->state.penY, tx, ty);
    ctx->state.penX = (int16_t)tx;
    ctx->state.penY = (int16_t)ty;
}

static void strokeTriangle(displayCanvas_t *displayCanvas, int x1, int y1, int x2, int y2, int x3, int y3)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx1, ty1, tx2, ty2, tx3, ty3;
    rasterTransformPoint(&ctx->state, x1, y1, &tx1, &ty1);
    rasterTransformPoint(&ctx->state, x2, y2, &tx2, &ty2);
    rasterTransformPoint(&ctx->state, x3, y3, &tx3, &ty3);
    rasterStrokeLine(ctx, tx1, ty1, tx2, ty2);
    rasterStrokeLine(ctx, tx2, ty2, tx3, ty3);
    rasterStrokeLine(ctx, tx3, ty3, tx1, ty1);
}

static void fillTriangle(displayCanvas_t *displayCanvas, int x1, int y1, int x2, int y2, int x3, int y3)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    int tx1, ty1, tx2, ty2, tx3, ty3;
    rasterTransformPoint(&ctx->state, x1, y1, &tx1, &ty1);
    rasterTransformPoint(&ctx->state, x2, y2, &tx2, &ty2);
    rasterTransformPoint(&ctx->state, x3, y3, &tx3, &ty3);

    // Sort vertices by ascending Y
    if (ty1 > ty2) { int t = ty1; ty1 = ty2; ty2 = t; t = tx1; tx1 = tx2; tx2 = t; }
    if (ty2 > ty3) { int t = ty2; ty2 = ty3; ty3 = t; t = tx2; tx2 = tx3; tx3 = t; }
    if (ty1 > ty2) { int t = ty1; ty1 = ty2; ty2 = t; t = tx1; tx1 = tx2; tx2 = t; }

    const int totalH = ty3 - ty1;
    if (totalH <= 0) {
        int xmin = MIN(tx1, MIN(tx2, tx3));
        int xmax = MAX(tx1, MAX(tx2, tx3));
        rasterFillSpan(ctx, ty1, xmin, xmax + 1, ctx->state.fillColor);
        return;
    }

    const max7456RasterDrawState_t *s = &ctx->state;
    const int cy0 = MAX(0, (int)s->clipY0);
    const int cy1 = MIN((int)ctx->height, (int)s->clipY1);
    const int yStart = MAX(ty1, cy0);
    const int yEnd = MIN(ty3, cy1 - 1);
    if (yStart > yEnd) {
        return;
    }

    uint8_t solidPx = RASTER_PX_WHITE;
    const bool useSolid = (ctx->fb != NULL) && rasterTrySolidPx(s, s->fillColor, &solidPx);
    const uint8_t fillByte = (solidPx == RASTER_PX_WHITE) ? 0xAAu
        : ((solidPx == RASTER_PX_BLACK) ? 0x00u : RASTER_BYTE_TRANS);
    const int cx0 = MAX(0, (int)s->clipX0);
    const int cx1 = MIN((int)MAX7456_RASTER_FB_WIDTH, (int)s->clipX1);

    // 16.16 fixed-point DDA stepping: at most 3 divisions per triangle total
    const int32_t dxa = ((int32_t)(tx3 - tx1) * 65536) / totalH;
    int32_t fxa = (int32_t)tx1 * 65536 + (yStart - ty1) * dxa;

    const int h1 = ty2 - ty1;
    const int h2 = ty3 - ty2;
    const int32_t dxb1 = (h1 > 0) ? (((int32_t)(tx2 - tx1) * 65536) / h1) : 0;
    const int32_t dxb2 = (h2 > 0) ? (((int32_t)(tx3 - tx2) * 65536) / h2) : 0;

    bool inSecond = (yStart > ty2) || (h1 <= 0);
    int32_t dxb = inSecond ? dxb2 : dxb1;
    int32_t fxb = inSecond
        ? ((int32_t)tx2 * 65536 + (yStart - ty2) * dxb2)
        : ((int32_t)tx1 * 65536 + (yStart - ty1) * dxb1);

    for (int y = yStart; y <= yEnd; y++) {
        if (!inSecond && y > ty2) {
            inSecond = true;
            dxb = dxb2;
            fxb = (int32_t)tx2 * 65536 + (y - ty2) * dxb2;
        }
        if (inSecond ? (h2 > 0) : (h1 > 0)) {
            int xa = (fxa >= 0) ? ((fxa + 32768) / 65536) : ((fxa - 32768) / 65536);
            int xb = (fxb >= 0) ? ((fxb + 32768) / 65536) : ((fxb - 32768) / 65536);
            if (xa > xb) {
                int t = xa; xa = xb; xb = t;
            }
            if (useSolid) {
                int x0 = MAX(xa, cx0);
                int x1 = MIN(xb + 1, cx1);
                if (x0 < x1) {
                    uint8_t *row = ctx->fb[y];
                    while (x0 < x1 && (x0 & 3) != 0) {
                        const uint8_t col = (uint8_t)(x0 >> 2);
                        uint8_t b = row[col];
                        if (b >= 0xC0u) {
                            b = RASTER_BYTE_TRANS;
                        }
                        const uint8_t sh = (uint8_t)(6u - 2u * (x0 & 3));
                        row[col] = (uint8_t)((b & ~(3u << sh)) | (solidPx << sh));
                        x0++;
                    }
                    while (x0 + 4 <= x1) {
                        row[x0 >> 2] = fillByte;
                        x0 += 4;
                    }
                    while (x0 < x1) {
                        const uint8_t col = (uint8_t)(x0 >> 2);
                        uint8_t b = row[col];
                        if (b >= 0xC0u) {
                            b = RASTER_BYTE_TRANS;
                        }
                        const uint8_t sh = (uint8_t)(6u - 2u * (x0 & 3));
                        row[col] = (uint8_t)((b & ~(3u << sh)) | (solidPx << sh));
                        x0++;
                    }
                }
            } else {
                rasterFillSpan(ctx, y, xa, xb + 1, s->fillColor);
            }
        }
        fxa += dxa;
        fxb += dxb;
    }
}

static void fillStrokeTriangle(displayCanvas_t *displayCanvas, int x1, int y1, int x2, int y2, int x3, int y3)
{
    fillTriangle(displayCanvas, x1, y1, x2, y2, x3, y3);
    strokeTriangle(displayCanvas, x1, y1, x2, y2, x3, y3);
}

static void strokeRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    const max7456RasterDrawState_t *s = &ctx->state;
    // Fast axis-aligned solid thin rectangle (peripheral bars, throttle, sticks, battery bars)
    uint8_t solidPx = RASTER_PX_WHITE;
    if (s->ctmIsIdentity && s->strokeWidth <= 1u && s->outlineType == DISPLAY_CANVAS_OUTLINE_TYPE_NONE
        && ctx->fb && rasterTrySolidPx(s, s->strokeColor, &solidPx)) {
        const int rx0 = x;
        const int ry0 = y;
        const int rx1 = x + w - 1;
        const int ry1 = y + h - 1;
        rasterFillSpan(ctx, ry0, rx0, rx1 + 1, s->strokeColor);
        if (ry1 > ry0) {
            rasterFillSpan(ctx, ry1, rx0, rx1 + 1, s->strokeColor);
        }
        const int ya = MAX(ry0 + 1, MAX(0, (int)s->clipY0));
        const int yb = MIN(ry1 - 1, MIN((int)ctx->height - 1, (int)s->clipY1 - 1));
        if (ya <= yb) {
            const int cx0 = MAX(0, (int)s->clipX0);
            const int cx1 = MIN((int)MAX7456_RASTER_FB_WIDTH, (int)s->clipX1);
            const bool drawL = (rx0 >= cx0 && rx0 < cx1);
            const bool drawR = (rx1 > rx0 && rx1 >= cx0 && rx1 < cx1);
            if (drawL && drawR && (rx0 >> 2) == (rx1 >> 2)) {
                const uint8_t col = (uint8_t)(rx0 >> 2);
                const uint8_t shL = (uint8_t)(6u - 2u * (rx0 & 3));
                const uint8_t shR = (uint8_t)(6u - 2u * (rx1 & 3));
                const uint8_t mask = (uint8_t)~((3u << shL) | (3u << shR));
                const uint8_t bits = (uint8_t)((solidPx << shL) | (solidPx << shR));
                uint8_t *p = &ctx->fb[ya][col];
                for (int yy = ya; yy <= yb; yy++, p += MAX7456_RASTER_FB_COLS) {
                    uint8_t b = *p;
                    if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                    *p = (uint8_t)((b & mask) | bits);
                }
            } else {
                if (drawL) {
                    const uint8_t col = (uint8_t)(rx0 >> 2);
                    const uint8_t sh = (uint8_t)(6u - 2u * (rx0 & 3));
                    const uint8_t mask = (uint8_t)~(3u << sh);
                    const uint8_t bits = (uint8_t)(solidPx << sh);
                    uint8_t *p = &ctx->fb[ya][col];
                    for (int yy = ya; yy <= yb; yy++, p += MAX7456_RASTER_FB_COLS) {
                        uint8_t b = *p;
                        if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                        *p = (uint8_t)((b & mask) | bits);
                    }
                }
                if (drawR) {
                    const uint8_t col = (uint8_t)(rx1 >> 2);
                    const uint8_t sh = (uint8_t)(6u - 2u * (rx1 & 3));
                    const uint8_t mask = (uint8_t)~(3u << sh);
                    const uint8_t bits = (uint8_t)(solidPx << sh);
                    uint8_t *p = &ctx->fb[ya][col];
                    for (int yy = ya; yy <= yb; yy++, p += MAX7456_RASTER_FB_COLS) {
                        uint8_t b = *p;
                        if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                        *p = (uint8_t)((b & mask) | bits);
                    }
                }
            }
        }
        return;
    }
    int x0, y0, x1, y1, x2, y2, x3, y3;
    rasterTransformPoint(s, x, y, &x0, &y0);
    rasterTransformPoint(s, x + w - 1, y, &x1, &y1);
    rasterTransformPoint(s, x + w - 1, y + h - 1, &x2, &y2);
    rasterTransformPoint(s, x, y + h - 1, &x3, &y3);
    rasterStrokeLine(ctx, x0, y0, x1, y1);
    rasterStrokeLine(ctx, x1, y1, x2, y2);
    rasterStrokeLine(ctx, x2, y2, x3, y3);
    rasterStrokeLine(ctx, x3, y3, x0, y0);
}

static inline void rasterFillBytes32(uint8_t *dst, uint8_t val, int count)
{
    const uint32_t w32 = (uint32_t)val * 0x01010101u;
    int i = 0;
    while (i + 4 <= count) {
        memcpy(dst + i, &w32, 4u);
        i += 4;
    }
    while (i < count) {
        dst[i++] = val;
    }
}

static void fillRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    const max7456RasterDrawState_t *s = &ctx->state;
    // Fast axis-aligned path when CTM has no rotation/skew
    if (s->ctm[1] == 0.0f && s->ctm[2] == 0.0f) {
        int tx0, ty0, tx1, ty1;
        rasterTransformPoint(s, x, y, &tx0, &ty0);
        rasterTransformPoint(s, x + w, y + h, &tx1, &ty1);
        if (tx0 > tx1) { int t = tx0; tx0 = tx1; tx1 = t; }
        if (ty0 > ty1) { int t = ty0; ty0 = ty1; ty1 = t; }
        if (tx0 < s->clipX0) { tx0 = s->clipX0; }
        if (tx1 > s->clipX1) { tx1 = s->clipX1; }
        if (tx0 < 0) { tx0 = 0; }
        if (tx1 > (int)MAX7456_RASTER_FB_WIDTH) { tx1 = (int)MAX7456_RASTER_FB_WIDTH; }
        if (ty0 < s->clipY0) { ty0 = s->clipY0; }
        if (ty1 > s->clipY1) { ty1 = s->clipY1; }
        if (ty0 < 0) { ty0 = 0; }
        if (ty1 > (int)ctx->height) { ty1 = (int)ctx->height; }
        if (tx1 <= tx0 || ty1 <= ty0 || !ctx->fb) {
            return;
        }

        // Fast 32-bit word-fill path for byte-aligned solid / native micro-alpha spans
        bool useByteFast = false;
        uint8_t fillByte = RASTER_BYTE_TRANS;
        if (s->alpha == 0 || s->fillColor == DISPLAY_CANVAS_COLOR_TRANSPARENT) {
            useByteFast = true;
            fillByte = RASTER_BYTE_TRANS;
        } else if (s->fillColor == DISPLAY_CANVAS_COLOR_BLACK || s->fillColor == DISPLAY_CANVAS_COLOR_WHITE) {
            const bool isWhite = (s->fillColor == DISPLAY_CANVAS_COLOR_WHITE) ^ s->inverted;
            if (s->alpha >= 192) {
                useByteFast = true;
                fillByte = isWhite ? 0xAAu : 0x00u;
            } else if (s->alpha <= 100 && !isWhite) {
                useByteFast = true;
                fillByte = MAX7456_RASTER_CODE_ALPHA_33_SMOKED;
            } else if (s->alpha > 100 && s->alpha < 192) {
                useByteFast = true;
                fillByte = isWhite ? MAX7456_RASTER_CODE_ALPHA_50_FROSTED : MAX7456_RASTER_CODE_ALPHA_50_CHECKER;
            }
        }

        if (useByteFast) {
            const int midX0 = (tx0 + 3) & ~3;
            const int midX1 = tx1 & ~3;
            const int colStart = midX0 >> 2;
            const int colCount = (midX1 > midX0) ? ((midX1 - midX0) >> 2) : 0;
            uint8_t solidPx = RASTER_PX_TRANS;
            const bool isOpaqueSolid = rasterTrySolidPx(s, s->fillColor, &solidPx);
            const int leftLim = MIN(midX0, tx1);
            // Single aligned byte-column fast path (4-px vertical bars)
            if (colCount == 1 && tx0 == midX0 && tx1 == midX1) {
                uint8_t *p = &ctx->fb[ty0][colStart];
                for (int yy = ty0; yy < ty1; yy++, p += MAX7456_RASTER_FB_COLS) {
                    *p = fillByte;
                }
                return;
            }
            // Narrow single-column solid vertical fill fast path (interior of 4-px bars)
            if (isOpaqueSolid && colCount == 0 && (tx0 >> 2) == ((tx1 - 1) >> 2)) {
                const uint8_t col = (uint8_t)(tx0 >> 2);
                uint8_t clearMask = 0xFFu;
                uint8_t setBits = 0u;
                for (int xx = tx0; xx < tx1; xx++) {
                    const uint8_t sh = (uint8_t)(6u - 2u * (xx & 3));
                    clearMask &= (uint8_t)~(3u << sh);
                    setBits |= (uint8_t)(solidPx << sh);
                }
                uint8_t *p = &ctx->fb[ty0][col];
                for (int yy = ty0; yy < ty1; yy++, p += MAX7456_RASTER_FB_COLS) {
                    uint8_t b = *p;
                    if (b >= 0xC0u) b = RASTER_BYTE_TRANS;
                    *p = (uint8_t)((b & clearMask) | setBits);
                }
                return;
            }
            if (isOpaqueSolid) {
                for (int yy = ty0; yy < ty1; yy++) {
                    int xx = tx0;
                    while (xx < leftLim) {
                        rasterPutFastPixelUnchecked(ctx, xx++, yy, solidPx);
                    }
                    if (colCount > 0) {
                        rasterFillBytes32(&ctx->fb[yy][colStart], fillByte, colCount);
                        xx = midX1;
                    }
                    while (xx < tx1) {
                        rasterPutFastPixelUnchecked(ctx, xx++, yy, solidPx);
                    }
                }
            } else if (fillByte == MAX7456_RASTER_CODE_ALPHA_33_SMOKED) {
                // Smoked-glass tint acts as a background: never overwrite existing slow-layer widgets.
                for (int yy = ty0; yy < ty1; yy++) {
                    int xx = tx0;
                    while (xx < leftLim) {
                        if (ctx->fb[yy][xx >> 2] == RASTER_BYTE_TRANS) {
                            rasterPutFastPixelUnchecked(ctx, xx, yy, RASTER_PX_BLACK);
                        }
                        xx++;
                    }
                    if (colCount > 0) {
                        uint8_t *dst = &ctx->fb[yy][colStart];
                        for (int ci = 0; ci < colCount; ci++) {
                            if (dst[ci] == RASTER_BYTE_TRANS) {
                                dst[ci] = fillByte;
                            }
                        }
                        xx = midX1;
                    }
                    while (xx < tx1) {
                        if (ctx->fb[yy][xx >> 2] == RASTER_BYTE_TRANS) {
                            rasterPutFastPixelUnchecked(ctx, xx, yy, RASTER_PX_BLACK);
                        }
                        xx++;
                    }
                }
            } else {
                const bool isWhite = (s->fillColor == DISPLAY_CANVAS_COLOR_WHITE) ^ s->inverted;
                const uint8_t edgePx = isWhite ? RASTER_PX_WHITE : RASTER_PX_BLACK;
                const int alphaThresh = ((int)s->alpha * 16) >> 8;
                for (int yy = ty0; yy < ty1; yy++) {
                    const uint8_t *bRow = &rasterBayer4x4[(yy & 3) << 2];
                    int xx = tx0;
                    while (xx < leftLim) {
                        rasterPutFastPixelUnchecked(ctx, xx, yy, ((int)bRow[xx & 3] < alphaThresh) ? edgePx : RASTER_PX_TRANS);
                        xx++;
                    }
                    if (colCount > 0) {
                        rasterFillBytes32(&ctx->fb[yy][colStart], fillByte, colCount);
                        xx = midX1;
                    }
                    while (xx < tx1) {
                        rasterPutFastPixelUnchecked(ctx, xx, yy, ((int)bRow[xx & 3] < alphaThresh) ? edgePx : RASTER_PX_TRANS);
                        xx++;
                    }
                }
            }
            return;
        }

        for (int yy = ty0; yy < ty1; yy++) {
            rasterFillSpan(ctx, yy, tx0, tx1, s->fillColor);
        }
        return;
    }
    fillTriangle(displayCanvas, x, y, x + w - 1, y, x + w - 1, y + h - 1);
    fillTriangle(displayCanvas, x, y, x + w - 1, y + h - 1, x, y + h - 1);
}

static void fillStrokeRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    fillRect(displayCanvas, x, y, w, h);
    strokeRect(displayCanvas, x, y, w, h);
}

static void strokeEllipseInRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    if (w <= 1 || h <= 1) {
        return;
    }
    const int cx = x + w / 2;
    const int cy = y + h / 2;
    const int rx = w / 2;
    const int ry = h / 2;
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    const max7456RasterDrawState_t *s = &ctx->state;
    uint8_t solidPx = RASTER_PX_WHITE;
    // Fast integer monotonic-dx ellipse outline (zero float, zero trig, 4-way symmetry)
    if (ctx->fb && s->ctmIsIdentity && s->strokeWidth <= 1u && s->outlineType == DISPLAY_CANVAS_OUTLINE_TYPE_NONE
        && rasterTrySolidPx(s, s->strokeColor, &solidPx) && rx <= 120 && ry <= 288) {
        const int cx0 = MAX(0, (int)s->clipX0);
        const int cx1 = MIN((int)MAX7456_RASTER_FB_WIDTH, (int)s->clipX1);
        const int cy0 = MAX(0, (int)s->clipY0);
        const int cy1 = MIN((int)ctx->height, (int)s->clipY1);
        const int32_t rx2 = (int32_t)rx * (int32_t)rx;
        const int32_t ry2 = (int32_t)ry * (int32_t)ry;
        const int32_t rhs = rx2 * ry2;
        int32_t dx = rx;
        int32_t prevDx = rx;
        for (int dy = 0; dy <= ry; dy++) {
            const int32_t dyTerm = (int32_t)dy * (int32_t)dy * rx2;
            while (dx > 0 && dx * dx * ry2 + dyTerm > rhs) {
                dx--;
            }
            const int32_t xHi = (dy == 0) ? dx : MAX(dx, prevDx - 1);
            const int yTop = cy - dy;
            const int yBot = cy + dy;
            const bool topOk = (yTop >= cy0 && yTop < cy1);
            const bool botOk = (dy != 0 && yBot >= cy0 && yBot < cy1);
            for (int32_t ox = dx; ox <= xHi; ox++) {
                const int xl = cx - (int)ox;
                const int xr = cx + (int)ox;
                if (topOk) {
                    if (xl >= cx0 && xl < cx1) {
                        rasterPutFastPixelUnchecked(ctx, xl, yTop, solidPx);
                    }
                    if (ox != 0 && xr >= cx0 && xr < cx1) {
                        rasterPutFastPixelUnchecked(ctx, xr, yTop, solidPx);
                    }
                }
                if (botOk) {
                    if (xl >= cx0 && xl < cx1) {
                        rasterPutFastPixelUnchecked(ctx, xl, yBot, solidPx);
                    }
                    if (ox != 0 && xr >= cx0 && xr < cx1) {
                        rasterPutFastPixelUnchecked(ctx, xr, yBot, solidPx);
                    }
                }
            }
            prevDx = dx;
        }
        return;
    }
    displayCanvasStrokeArc(displayCanvas, cx, cy, rx, ry, 0, 360);
}

static void fillEllipseInRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    const max7456RasterDrawState_t *s = &ctx->state;
    int tx, ty;
    rasterTransformPoint(s, x + w / 2, y + h / 2, &tx, &ty);
    const int rx = w / 2;
    const int ry = h / 2;
    if (rx <= 0 || ry <= 0 || !ctx->fb) {
        return;
    }
    const float frx = (float)rx;
    const float invRy = 1.0f / (float)ry;
    const int cx0 = MAX(0, (int)s->clipX0);
    const int cx1 = MIN((int)MAX7456_RASTER_FB_WIDTH, (int)s->clipX1);
    const int cy0 = MAX(0, (int)s->clipY0);
    const int cy1 = MIN((int)ctx->height, (int)s->clipY1);

    // Fast pure-integer path for native 33% smoked-glass backdrop (e.g., home radar):
    // monotonic dx scan + 4-px aligned 0xEE byte fills (zero sqrtf, zero float, zero Bayer edges).
    if (s->fillColor == DISPLAY_CANVAS_COLOR_BLACK && !s->inverted && s->alpha > 0 && s->alpha <= 100
        && rx <= 120 && ry <= 288) {
        const uint8_t fillByte = MAX7456_RASTER_CODE_ALPHA_33_SMOKED;
        const int alignedCx0 = (cx0 + 3) & ~3;
        const int alignedCx1 = cx1 & ~3;
        const int32_t rx2 = (int32_t)rx * (int32_t)rx;
        const int32_t ry2 = (int32_t)ry * (int32_t)ry;
        const int32_t rhs = rx2 * ry2;
        int32_t dx = rx;
        for (int dy = 0; dy <= ry; dy++) {
            const int32_t dyTerm = (int32_t)dy * (int32_t)dy * rx2;
            while (dx > 0 && dx * dx * ry2 + dyTerm > rhs) {
                dx--;
            }
            const int lx = MAX((tx - (int)dx + 2) & ~3, alignedCx0);
            const int rx1 = MIN((tx + (int)dx + 2) & ~3, alignedCx1);
            const int colCount = (rx1 > lx) ? ((rx1 - lx) >> 2) : 0;
            if (colCount > 0) {
                const int colStart = lx >> 2;
                const int y0 = ty - dy;
                if (y0 >= cy0 && y0 < cy1) {
                    rasterFillBytes32(&ctx->fb[y0][colStart], fillByte, colCount);
                }
                if (dy != 0) {
                    const int y1 = ty + dy;
                    if (y1 >= cy0 && y1 < cy1) {
                        rasterFillBytes32(&ctx->fb[y1][colStart], fillByte, colCount);
                    }
                }
            }
        }
        return;
    }

    for (int dy = 0; dy <= ry; dy++) {
        const float ny = (float)dy * invRy;
        const float inside = 1.0f - ny * ny;
        const int dx = (inside > 0.0f) ? rasterRound(frx * sqrtf(inside)) : 0;
        rasterFillSpan(ctx, ty - dy, tx - dx, tx + dx + 1, s->fillColor);
        if (dy != 0) {
            rasterFillSpan(ctx, ty + dy, tx - dx, tx + dx + 1, s->fillColor);
        }
    }
}

static void fillStrokeEllipseInRect(displayCanvas_t *displayCanvas, int x, int y, int w, int h)
{
    fillEllipseInRect(displayCanvas, x, y, w, h);
    strokeEllipseInRect(displayCanvas, x, y, w, h);
}

static void ctmReset(displayCanvas_t *displayCanvas)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.ctm[0] = 1.0f;
    ctx->state.ctm[1] = 0.0f;
    ctx->state.ctm[2] = 0.0f;
    ctx->state.ctm[3] = 1.0f;
    ctx->state.ctm[4] = 0.0f;
    ctx->state.ctm[5] = 0.0f;
    ctx->state.ctmIsIdentity = true;
}

static void ctmSet(displayCanvas_t *displayCanvas, float m11, float m12, float m21, float m22, float m31, float m32)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.ctm[0] = m11;
    ctx->state.ctm[1] = m12;
    ctx->state.ctm[2] = m21;
    ctx->state.ctm[3] = m22;
    ctx->state.ctm[4] = m31;
    ctx->state.ctm[5] = m32;
    ctx->state.ctmIsIdentity = (m11 == 1.0f && m12 == 0.0f && m21 == 0.0f && m22 == 1.0f && m31 == 0.0f && m32 == 0.0f);
}

static void ctmConcat(max7456RasterDrawState_t *s, float a, float b, float c, float d, float tx, float ty)
{
    const float m0 = s->ctm[0], m1 = s->ctm[1];
    const float m2 = s->ctm[2], m3 = s->ctm[3];
    const float m4 = s->ctm[4], m5 = s->ctm[5];
    s->ctm[0] = a * m0 + b * m2;
    s->ctm[1] = a * m1 + b * m3;
    s->ctm[2] = c * m0 + d * m2;
    s->ctm[3] = c * m1 + d * m3;
    s->ctm[4] = tx * m0 + ty * m2 + m4;
    s->ctm[5] = tx * m1 + ty * m3 + m5;
    s->ctmIsIdentity = false;
}

static void ctmTranslate(displayCanvas_t *displayCanvas, float tx, float ty)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctmConcat(&ctx->state, 1.0f, 0.0f, 0.0f, 1.0f, tx, ty);
}

static void ctmScale(displayCanvas_t *displayCanvas, float sx, float sy)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctmConcat(&ctx->state, sx, 0.0f, 0.0f, sy, 0.0f, 0.0f);
}

static void ctmRotate(displayCanvas_t *displayCanvas, float r)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    const float c = cos_approx(r);
    const float s = sin_approx(r);
    ctmConcat(&ctx->state, c, s, -s, c, 0.0f, 0.0f);
}

static void contextPush(displayCanvas_t *displayCanvas)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    if (ctx->stackDepth < MAX7456_RASTER_CTX_STACK_MAX) {
        ctx->stack[ctx->stackDepth++] = ctx->state;
    }
}

static void contextPop(displayCanvas_t *displayCanvas)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    if (ctx->stackDepth > 0) {
        ctx->state = ctx->stack[--ctx->stackDepth];
    }
}

static bool getCapabilities(const displayCanvas_t *displayCanvas, displayCanvasCapabilities_t *caps)
{
    const max7456RasterCanvas_t *ctx = (const max7456RasterCanvas_t *)displayCanvas->device;
    if (!ctx || !caps) {
        return false;
    }
    caps->width = MAX7456_RASTER_FB_WIDTH;
    caps->height = ctx->height;
    caps->subpixelWidth = MAX7456_RASTER_SUBPIXEL_W;
    caps->grayLevels = 17;
    caps->alphaLevels = 3;
    caps->colorCount = 0;
    caps->maxFps = ctx->isPal ? 50 : 60;
    caps->flags = DISPLAY_CANVAS_CAP_PIXELS
                | DISPLAY_CANVAS_CAP_GRAY
                | DISPLAY_CANVAS_CAP_ALPHA
                | DISPLAY_CANVAS_CAP_TEXT_HYBRID
                | DISPLAY_CANVAS_CAP_SUBPIXEL_X
                | DISPLAY_CANVAS_CAP_PRIORITY_SCHED;
    return true;
}

static void setGrayLevel(displayCanvas_t *displayCanvas, uint8_t luma)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.grayLevel = luma;
}

static void setAlpha(displayCanvas_t *displayCanvas, uint8_t alpha)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    ctx->state.alpha = alpha;
}

static void strokeArcNative(displayCanvas_t *displayCanvas, int cx, int cy, int rx, int ry, int startDeg, int endDeg)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    const int spanDeg = endDeg - startDeg;
    if (!ctx || !ctx->fb || rx <= 0 || ry <= 0 || spanDeg == 0) {
        return;
    }
    int steps = abs(spanDeg) / 20;
    if (steps < 4) {
        steps = 4;
    } else if (steps > 16) {
        steps = 16;
    }
    const float startRad = DEGREES_TO_RADIANS((float)startDeg);
    const float stepRad = DEGREES_TO_RADIANS((float)spanDeg / (float)steps);
    const float cosStep = cos_approx(stepRad);
    const float sinStep = sin_approx(stepRad);
    float s = sin_approx(startRad);
    float c = cos_approx(startRad);
    int prevX = 0;
    int prevY = 0;
    const bool identity = ctx->state.ctmIsIdentity;
    const float frx = (float)rx;
    const float fry = (float)ry;
    for (int i = 0; i <= steps; i++) {
        int tx, ty;
        const int px = cx + rasterRound(s * frx);
        const int py = cy - rasterRound(c * fry);
        if (identity) {
            tx = px;
            ty = py;
        } else {
            rasterTransformPoint(&ctx->state, px, py, &tx, &ty);
        }
        if (i > 0) {
            rasterStrokeLine(ctx, prevX, prevY, tx, ty);
        }
        prevX = tx;
        prevY = ty;
        const float nextS = s * cosStep + c * sinStep;
        const float nextC = c * cosStep - s * sinStep;
        s = nextS;
        c = nextC;
    }
    ctx->state.penX = (int16_t)prevX;
    ctx->state.penY = (int16_t)prevY;
}

static void beginFrame(displayCanvas_t *displayCanvas)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    if (ctx->onBeginFrame) {
        ctx->onBeginFrame(ctx->callbackCtx);
    }
}

static void commitFrame(displayCanvas_t *displayCanvas)
{
    max7456RasterCanvas_t *ctx = (max7456RasterCanvas_t *)displayCanvas->device;
    if (ctx->onCommitFrame) {
        ctx->onCommitFrame(ctx->callbackCtx);
    }
}

static const displayCanvasVTable_t max7456RasterCanvasVTable = {
    .setStrokeColor = setStrokeColor,
    .setFillColor = setFillColor,
    .setStrokeAndFillColor = setStrokeAndFillColor,
    .setColorInversion = setColorInversion,
    .setPixel = setPixel,
    .setPixelToStrokeColor = setPixelToStrokeColor,
    .setPixelToFillColor = setPixelToFillColor,
    .setStrokeWidth = setStrokeWidth,
    .setLineOutlineType = setLineOutlineType,
    .setLineOutlineColor = setLineOutlineColor,

    .clipToRect = clipToRect,
    .clearRect = clearRect,
    .resetDrawingState = resetDrawingState,
    .drawCharacter = drawCharacter,
    .drawCharacterMask = drawCharacterMask,
    .drawString = drawString,
    .drawStringMask = drawStringMask,
    .moveToPoint = moveToPoint,
    .strokeLineToPoint = strokeLineToPoint,
    .strokeTriangle = strokeTriangle,
    .fillTriangle = fillTriangle,
    .fillStrokeTriangle = fillStrokeTriangle,
    .strokeRect = strokeRect,
    .fillRect = fillRect,
    .fillStrokeRect = fillStrokeRect,
    .strokeEllipseInRect = strokeEllipseInRect,
    .fillEllipseInRect = fillEllipseInRect,
    .fillStrokeEllipseInRect = fillStrokeEllipseInRect,

    .ctmReset = ctmReset,
    .ctmSet = ctmSet,
    .ctmTranslate = ctmTranslate,
    .ctmScale = ctmScale,
    .ctmRotate = ctmRotate,

    .contextPush = contextPush,
    .contextPop = contextPop,

    .getCapabilities = getCapabilities,
    .setGrayLevel = setGrayLevel,
    .setAlpha = setAlpha,
    .strokeArc = strokeArcNative,
    .beginFrame = beginFrame,
    .commitFrame = commitFrame,
};

void max7456RasterCanvasInit(max7456RasterCanvas_t *ctx,
                             uint8_t (*fb)[MAX7456_RASTER_FB_COLS],
                             uint16_t height,
                             bool isPal)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->fb = fb;
    ctx->height = (height > MAX7456_RASTER_PAL_HEIGHT) ? MAX7456_RASTER_PAL_HEIGHT : height;
    ctx->isPal = isPal;
    rasterResetState(ctx);
}

void max7456RasterCanvasSetBuffer(max7456RasterCanvas_t *ctx,
                                  uint8_t (*fb)[MAX7456_RASTER_FB_COLS])
{
    ctx->fb = fb;
}

void max7456RasterCanvasBind(displayCanvas_t *canvas,
                             max7456RasterCanvas_t *ctx)
{
    canvas->vTable = &max7456RasterCanvasVTable;
    canvas->device = ctx;
    canvas->width = MAX7456_RASTER_FB_WIDTH;
    canvas->height = ctx->height;
    canvas->gridElementWidth = 4;
    canvas->gridElementHeight = 18;
}

void max7456RasterCanvasClear(max7456RasterCanvas_t *ctx)
{
    if (!ctx || !ctx->fb || ctx->height == 0) {
        return;
    }
    memset(ctx->fb, RASTER_BYTE_TRANS, (size_t)ctx->height * MAX7456_RASTER_FB_COLS);
}

uint8_t max7456RasterCanvasGetPixel(const max7456RasterCanvas_t *ctx, int x, int y)
{
    if (!ctx || !ctx->fb || (unsigned)x >= MAX7456_RASTER_FB_WIDTH || (unsigned)y >= ctx->height) {
        return RASTER_PX_TRANS;
    }
    const uint8_t b = ctx->fb[y][x >> 2];
    if (b >= 0xC0u) {
        return b;
    }
    const uint8_t shift = (uint8_t)(6u - 2u * (x & 3));
    return (uint8_t)((b >> shift) & 3u);
}

#endif // ENABLE_OSD_GRAPHICS
