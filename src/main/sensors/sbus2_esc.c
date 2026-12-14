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

// All 8 slots from start seen
static bool sbus2EscBlockSeen(uint32_t seen, unsigned start)
{
    if (start + SBUS2_ESC_SLOTS > SBUS2_SLOT_COUNT_TOTAL)
        return false;

    const uint32_t mask = ((1U << SBUS2_ESC_SLOTS) - 1) << start;

    return (seen & mask) == mask;
}

int sbus2EscFindBlock(uint32_t seen, const uint16_t *slots)
{
    // slot 0 is the receiver's own
    seen &= ~1U;

    if (seen == 0)
        return -1;

    // The block starts with its voltage slot, the one with bit 15 set.
    // Nothing else in the block sets it (it would take 327A or 196k RPM).
    for (unsigned start = 1; start + SBUS2_ESC_SLOTS <= SBUS2_SLOT_COUNT_TOTAL; start++) {
        if ((slots[start] & SBUS2_ESC_VOLTAGE_FLAG) && sbus2EscBlockSeen(seen, start))
            return start;
    }

    // No voltage slot: the lowest slot that answers
    const unsigned start = __builtin_ctz(seen);

    return sbus2EscBlockSeen(seen, start) ? (int)start : -1;
}

// °C to 0.1°C, kept inside int16
static int16_t sbus2EscTemperature(uint16_t value)
{
    const int32_t temp = (int16_t)value;

    if (temp > INT16_MAX / 10)
        return INT16_MAX / 10 * 10;
    if (temp < INT16_MIN / 10)
        return INT16_MIN / 10 * 10;

    return temp * 10;
}

void sbus2EscDecode(const uint16_t *block, sbus2EscValues_t *values)
{
    values->voltage = (block[0] & ~SBUS2_ESC_VOLTAGE_FLAG) * 10U;
    values->consumption = block[1];
    values->rpm = block[2] * 6U;
    values->current = block[3] * 10U;
    values->temperature = sbus2EscTemperature(block[4]);
    values->temperature2 = sbus2EscTemperature(block[5]);
    values->becCurrent = block[6] * 10U;
    values->pwm = block[7] * 10U;
}
