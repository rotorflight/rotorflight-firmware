/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>

#include "sbus2_esc.h"

int sbus2EscFindBlock(uint32_t seen)
{
    // slot 0 is the receiver's own
    seen &= ~1U;

    if (seen == 0)
        return -1;

    // the lowest slot that answers
    const unsigned start = __builtin_ctz(seen);

    if (start + SBUS2_ESC_SLOTS > SBUS2_SLOT_COUNT_TOTAL)
        return -1;

    const uint32_t mask = ((1U << SBUS2_ESC_SLOTS) - 1) << start;

    // all 8 slots of the block
    return ((seen & mask) == mask) ? (int)start : -1;
}

// Temperature sensor value (°C, bit 14 set; negative in two's complement)
// to 0.1°C, kept inside int16
static int16_t sbus2EscTemperature(uint16_t value)
{
    const int32_t temp = (value & 0x8000) ? (int16_t)value : (value & 0x3FFF);

    if (temp > INT16_MAX / 10)
        return INT16_MAX / 10 * 10;
    if (temp < INT16_MIN / 10)
        return INT16_MIN / 10 * 10;

    return temp * 10;
}

void sbus2EscDecode(const uint16_t *block, sbus2EscValues_t *values)
{
    values->current = (block[0] & 0x3FFF) * 10U;
    values->voltage = (block[1] & 0x7FFF) * 10U;
    values->consumption = block[2];
    values->rpm = block[3];
    values->temperature = sbus2EscTemperature(block[4]);
    values->throttle = block[6] * 10U;
}
