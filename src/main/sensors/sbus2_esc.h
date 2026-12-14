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

#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Futaba S.BUS2 ESC sensor decoding, for the S.BUS2 master in
 * sensors/esc_sensor.c
 *
 *  - 4 slot pages of 8 slots, 32 slots in all
 *  - Slot id of slot n: 0x03, page in bits 4..3, (n & 7) bit-reversed in
 *    bits 7..5 (as sbus2SlotIds[] in telemetry/sbus2.c)
 *  - Slot value: data[0] << 8 | data[1]
 *
 * ESC sensor block, 8 slots, Kontronik / Scorpion layout (as
 * send_scorpion_kontronik() in telemetry/sbus2_sensors.c):
 *
 *      +0:     Voltage (0.01V, bit 15 set)
 *      +1:     Consumption (mAh)
 *      +2:     RPM / 6
 *      +3:     Current (0.01A)
 *      +4:     Temperature (°C)
 *      +5:     BEC temperature (°C)
 *      +6:     BEC current (0.01A)
 *      +7:     PWM (%)
 */

#define SBUS2_PAGE_COUNT            4
#define SBUS2_SLOTS_PER_PAGE        8
#define SBUS2_SLOT_COUNT_TOTAL      (SBUS2_PAGE_COUNT * SBUS2_SLOTS_PER_PAGE)
#define SBUS2_ESC_SLOTS             8

// Voltage slot marker
#define SBUS2_ESC_VOLTAGE_FLAG      0x8000

typedef struct {
    uint32_t    voltage;        // mV
    uint32_t    current;        // mA
    uint32_t    consumption;    // mAh
    uint32_t    rpm;            // RPM
    int16_t     temperature;    // 0.1°C
    int16_t     temperature2;   // 0.1°C
    uint32_t    becCurrent;     // mA
    uint16_t    pwm;            // 0.1%
} sbus2EscValues_t;

// Slot number from a slot id, or -1
static inline int sbus2SlotNumber(uint8_t id)
{
    if ((id & 0x07) != 0x03)
        return -1;

    const uint8_t rev = id >> 5;
    const uint8_t pos = ((rev & 1) << 2) | (rev & 2) | ((rev & 4) >> 2);
    const uint8_t page = ((id & 0x10) ? 1 : 0) | ((id & 0x08) ? 2 : 0);

    return page * SBUS2_SLOTS_PER_PAGE + pos;
}

// First slot of the ESC block among the slots seen, or -1
int sbus2EscFindBlock(uint32_t seen, const uint16_t *slots);

// Decode the 8 slots of an ESC block
void sbus2EscDecode(const uint16_t *block, sbus2EscValues_t *values);
