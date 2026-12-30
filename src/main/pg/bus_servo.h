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

#include <math.h>

#include "common/maths.h"
#include "common/utils.h"

// Servo N is channel N on the wire: a bus output (SBUS, F.Bus) sends the same
// finished servo output (flight/servos.c) that goes to PWM output N on boards
// that have one.
//
// A channel is an 11-bit value. 1500us is 992 and one us is 1.6 steps, the
// usual SBUS / F.Bus scale (1000us = 192, 2000us = 1792). The whole field,
// 0-2047, is 880-2159us: the signal range of a servo sent on a bus.
#define BUS_SERVO_VALUE_MAX        2047
#define BUS_SERVO_VALUE_CENTER     992
#define BUS_SERVO_VALUE_PER_US     1.6f

#define BUS_SERVO_MIN_SIGNAL       880
#define BUS_SERVO_MAX_SIGNAL       2159

// The channel value for a servo output in us
static inline uint16_t busServoValue(float us)
{
    const long value = lrintf((us - 1500.0f) * BUS_SERVO_VALUE_PER_US) + BUS_SERVO_VALUE_CENTER;
    return constrain(value, 0, BUS_SERVO_VALUE_MAX);
}

// A digital channel (CH17-18) for a servo output in us: on above 1500us. An unused servo
// rests at 1500us, which must be off.
static inline uint16_t busServoDigitalValue(float us)
{
    return (us > 1500.0f) ? 1 : 0;
}

// Bus output channel count setting (sbus_out_channels, fbus_master_channels).
// SBUS offers 8, 12 and 16; F.Bus 8, 12, 16 and 24.
typedef enum {
    BUS_OUT_CHANNELS_8 = 0,
    BUS_OUT_CHANNELS_12,
    BUS_OUT_CHANNELS_16,
    BUS_OUT_CHANNELS_24,
    BUS_OUT_CHANNELS_COUNT
} busOutChannels_e;

// Analog channel count (8, 12, 16 or 24) for a busOutChannels_e setting
uint8_t busOutChannelCount(uint8_t setting);

// busOutChannels_e setting for a channel count, BUS_OUT_CHANNELS_COUNT if invalid
uint8_t busOutChannelSetting(uint8_t count);

// Servos a bus output with this many analog channels sends. The 16-channel
// frame also has the two digital channels (CH17-18), on above 1500us,
// taken from S17 and S18.
uint8_t busOutServoCount(uint8_t channels);

// Servos the configured bus outputs send (the larger if SBUS and F.Bus are
// both set up), 0 without a bus output
uint8_t getBusServoCount(void);

// Whether a bus output (SBUS or F.Bus) is set up on a serial port
#if defined(USE_SBUS_OUTPUT) || defined(USE_FBUS_MASTER)
bool hasBusServosConfigured(void);
#else
static inline bool hasBusServosConfigured(void) { return false; }
#endif
