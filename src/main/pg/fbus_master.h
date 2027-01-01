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

#include "common/utils.h"
#include "pg/pg.h"
#include "pg/bus_servo.h"

// Channels in a 16-channel frame (CH1-16 analog, CH17-18 digital in the
// flags byte) and in a 24-channel frame (CH1-24 analog)
#define FBUS_MASTER_CHANNELS_16_COUNT 18
#define FBUS_MASTER_CHANNELS_24_COUNT 24

STATIC_ASSERT(BUS_SERVO_CHANNELS >= FBUS_MASTER_CHANNELS_24_COUNT, fbus_master_channels_exceed_bus_servos);


#define FBUS_MASTER_MAX_FORWARDED_SENSORS 8

#define FBUS_MASTER_TELEMETRY_RATE_MIN_HZ 25
#define FBUS_MASTER_TELEMETRY_RATE_MAX_HZ 550
#define FBUS_MASTER_DISCOVERY_TIME_MIN_MS 100
#define FBUS_MASTER_DISCOVERY_TIME_MAX_MS 10000

#define FBUS_MASTER_BAUD_FAST 460800
#define FBUS_MASTER_BAUD_SLOW 115200

// At 115200 a frame plus the sensor reply takes 4-5ms, so the frame rate is capped
#define FBUS_MASTER_FRAME_RATE_MAX_SLOW_HZ 150

typedef struct fbusMasterConfig_s {
    uint16_t frameRate;
    uint8_t pinSwap;

    // When ON, the UART output is electrically inverted (F.Bus signal uses
    // inverted logic). When OFF, the output is non-inverted.
    uint8_t inverted;

    uint16_t telemetryRate;
    uint16_t sensorDiscoveryTimeMs;
    // List of sensor physical IDs to forward to the receiver (max 8)
    // 0xFF = disabled slot, 0..FBUS_MAX_PHYS_ID = valid physical IDs
    uint8_t forwardedSensors[FBUS_MASTER_MAX_FORWARDED_SENSORS];
    // ON = 460800 baud (FBUS), OFF = 115200 baud (F.Port2 speed)
    uint8_t baudFast;

    // Channel count, busOutChannels_e (pg/bus_servo.h): 8, 12, 16 or 24. 8 sends the
    // 8-channel frame, 16 the 16-channel frame with the digital channels
    // (CH17-18, S17-18), 24 the 24-channel frame.
    uint8_t channels;

} fbusMasterConfig_t;

PG_DECLARE(fbusMasterConfig_t, fbusMasterConfig);
