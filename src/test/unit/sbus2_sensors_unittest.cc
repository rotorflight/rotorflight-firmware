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

/*
 * SBUS2 telemetry slots written by the sensor encoders.
 */

#include <stdint.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "telemetry/sbus2.h"
#include "telemetry/sbus2_sensors.h"

const uint8_t sbus2SlotIds[SBUS2_SLOT_COUNT] = { 0 };
sbus2_telemetry_frame_t sbusTelemetryData[SBUS2_SLOT_COUNT];
uint8_t sbusTelemetryDataUsed[SBUS2_SLOT_COUNT];
}

static const uint8_t ESC_SLOT = 8;

static uint16_t slotValue(uint8_t slot)
{
    return sbusTelemetryData[slot].payload.data[0] << 8 | sbusTelemetryData[slot].payload.data[1];
}

// floats, as handleSbus2Telemetry() passes them
static void sendTemperatures(float temp, float becTemp)
{
    memset(sbusTelemetryData, 0xAA, sizeof(sbusTelemetryData));
    send_kontronik(ESC_SLOT, 2220.0f, 350, 1800, 4800.0f, temp, becTemp, 150.0f, 70.0f);
}

TEST(Sbus2SensorsTest, EscTemperatures)
{
    sendTemperatures(44.0f, 38.0f);
    EXPECT_EQ(44, slotValue(ESC_SLOT + 4));
    EXPECT_EQ(38, slotValue(ESC_SLOT + 5));

    // neighbours
    EXPECT_EQ(4800, slotValue(ESC_SLOT + 3));
    EXPECT_EQ(150, slotValue(ESC_SLOT + 6));
}

TEST(Sbus2SensorsTest, EscTemperaturesBelowZeroAreSentAsZero)
{
    sendTemperatures(-12.0f, -5.0f);
    EXPECT_EQ(0, slotValue(ESC_SLOT + 4));
    EXPECT_EQ(0, slotValue(ESC_SLOT + 5));
}
