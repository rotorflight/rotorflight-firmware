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

#include "platform.h"

#if defined(USE_SBUS_OUTPUT) || defined(USE_FBUS_MASTER)

#include "common/maths.h"

#include "drivers/fbus_master.h"
#include "drivers/sbus_output.h"

#include "io/serial.h"

#include "pg/bus_servo.h"
#include "pg/fbus_master.h"
#include "pg/sbus_output.h"

static const uint8_t busOutChannelCounts[BUS_OUT_CHANNELS_COUNT] = { 8, 12, 16, 24 };

bool hasBusServosConfigured(void)
{
    return findSerialPortConfig(FUNCTION_SBUS_OUT) || findSerialPortConfig(FUNCTION_FBUS_MASTER);
}

uint8_t busOutChannelCount(uint8_t setting)
{
    return busOutChannelCounts[MIN(setting, BUS_OUT_CHANNELS_COUNT - 1)];
}

uint8_t busOutChannelSetting(uint8_t count)
{
    for (int i = 0; i < BUS_OUT_CHANNELS_COUNT; i++) {
        if (busOutChannelCounts[i] == count) {
            return i;
        }
    }
    return BUS_OUT_CHANNELS_COUNT;
}

uint8_t busOutServoCount(uint8_t channels)
{
    return (channels == 16) ? 18 : channels;
}

// The servos the running bus outputs send. A driver opens its port at boot only:
// a port function changed over MSP takes effect after the reboot, and until then
// the running driver keeps sending, so its servos must keep being processed.
uint8_t getBusServoCount(void)
{
    uint8_t count = 0;
#ifdef USE_FBUS_MASTER
    if (fbusMasterIsEnabled()) {
        count = MAX(count, busOutServoCount(busOutChannelCount(fbusMasterConfig()->channels)));
    }
#endif
#ifdef USE_SBUS_OUTPUT
    if (sbusOutIsEnabled()) {
        count = MAX(count, busOutServoCount(MIN(busOutChannelCount(sbusOutConfig()->channels), 16)));
    }
#endif
    return MIN(count, MAX_SUPPORTED_SERVOS);
}

#else

uint8_t getBusServoCount(void)
{
    return 0;
}

#endif
