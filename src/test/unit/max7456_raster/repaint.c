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

#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#define ENABLE_MAX7456_RASTER 1
typedef int32_t timeDelta_t;
#define MAX_BYTES2SEND 32
#define MAX_ENCODE_US 100
#define MAX_BYTES2SEND_POLLED 32
#define MAX_ENCODE_US_POLLED 100
#define MAX7456ADD_DMM 4
#define MAX7456ADD_DMAH 5
#define MAX7456ADD_DMAL 6
#define MAX7456ADD_DMDI 7
#define DMM_AUTO_INC 1
#define END_STRING 255
#define INVALID_PREVIOUS_REGISTER_STATE 255
#define max7456_callbackReady NULL
#define spiIsBusy(dev) false
#define getActiveLayerBuffer() desired
#define max7456RasterIsActive() active
#define micros() 0
#define cmpTimeUs(a,b) ((a)-(b))
#define spiSequence(dev,s) consume(s)
typedef uint32_t timeUs_t;
typedef struct {
    union {
        struct { void *bus, *next; } link;
        struct { uint8_t *txData; } buffers;
    } u;
    int len;
    bool end;
    void *callback;
} busSegment_t;

static uint8_t desired[480], shadowBuffer[480], display[480], spiBuf[32];
static uint8_t previousBlackWhiteRegister, previousInvertRegister, displayMemoryModeReg;
static bool active, fontIsLoading, max7456ActiveDma;
static bool restartRepaint, forceRepaint;
static unsigned writes;
static int maxScreenSize = 480;

static void consume(busSegment_t *s)
{
    assert(s->len <= (int)sizeof(spiBuf) && s->u.buffers.txData == spiBuf);
    int pos = 0;
    bool inc = false;
    for (int i = 0; i < s->len; i += 2) {
        const int value = spiBuf[i + 1];
        switch (spiBuf[i]) {
        case 4: inc = value & 1; break;
        case 5: pos = value << 8; break;
        case 6: pos |= value; break;
        case 7:
            if (inc && value == 255) { inc = false; break; }
            assert(pos < maxScreenSize);
            display[pos] = value;
            writes++;
            if (inc) pos++;
            break;
        default: assert(0);
        }
    }
}

#include "stock.inc"

int main(void)
{
    memset(desired, 32, sizeof(desired));
    for (int standard = 0; standard < 2; standard++) {
        maxScreenSize = standard ? 390 : 480;
        memset(shadowBuffer, 0, sizeof(shadowBuffer));
        assert(max7456DrawScreen());
        memset(shadowBuffer, 32, sizeof(shadowBuffer));
        memset(display, 0xa0, sizeof(display));
        writes = 0;
        active = true;
        assert(!max7456DrawScreen() && !writes);
        max7456RepaintAfterRaster();
        active = false;
        unsigned calls = 0;
        while (max7456DrawScreen()) {
            assert(++calls < 100);
        }
        assert(!forceRepaint && (int)writes == maxScreenSize);
        assert(!memcmp(display, desired, maxScreenSize));
        while (max7456DrawScreen()) {
            assert(++calls < 100);
        }
        assert((int)writes == maxScreenSize);
    }
    puts("Stock repaint PASS");
    return 0;
}
