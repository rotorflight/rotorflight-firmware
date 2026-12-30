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

#include <string.h>

#include "platform.h"

#include "build/atomic.h"

#include "pg/gps.h"
#include "pg/fbus_master.h"

#include "common/maths.h"
#include "config/feature.h"
#include "fc/runtime_config.h"
#include "drivers/nvic.h"
#include "drivers/time.h"
#include "io/gps.h"

#include "scheduler/scheduler.h"

#include "drivers/fbus_sensor.h"
#include "sensors/sensors.h"

#ifdef USE_FBUS_MASTER
#include "drivers/fbus_xact.h"
#endif

#if defined(USE_FBUS_MASTER) || defined(USE_SPORT_MASTER)

static const char* const fbusSensorNames[] = {
    [FBUS_SENSOR_VARIO2]        = "VARIO2",
    [FBUS_SENSOR_FLVSS]         = "FLVSS",
    [FBUS_SENSOR_CURRENT]       = "CURRENT",
    [FBUS_SENSOR_GPS]           = "GPS",
    [FBUS_SENSOR_RPM]           = "RPM",
    [FBUS_SENSOR_SP2UART_A]     = "SP2UART_A",
    [FBUS_SENSOR_SP2UART_B]     = "SP2UART_B",
    [FBUS_SENSOR_FAS_150S]      = "FAS_150S",
    [FBUS_SENSOR_SBEC]          = "SBEC",
    [FBUS_SENSOR_AIR_SPEED]     = "AIR_SPEED",
    [FBUS_SENSOR_ESC]           = "ESC",
    [FBUS_SENSOR_PSD_30]        = "PSD_30",
    [FBUS_SENSOR_XACT_SERVO]    = "XACT_SERVO",
    [FBUS_SENSOR_SD1]           = "SD1",
    [FBUS_SENSOR_VS600]         = "VS600",
    [FBUS_SENSOR_GASSUIT]       = "GASSUIT",
    [FBUS_SENSOR_FSD]           = "FSD",
    [FBUS_SENSOR_GATEWAY]       = "GATEWAY",
    [FBUS_SENSOR_REDUNDANCY_BUS] = "REDUNDANCY_BUS",
    [FBUS_SENSOR_S6R]           = "S6R",
};

static fbusGpsData_t fbusGps;

// Latitude and longitude arrive in separate frames. A GPS sample is new once both
// have been received since the last one was fed to the GPS.
#define FBUS_GPS_NEW_LATITUDE   (1 << 0)
#define FBUS_GPS_NEW_LONGITUDE  (1 << 1)
#define FBUS_GPS_NEW_POSITION   (FBUS_GPS_NEW_LATITUDE | FBUS_GPS_NEW_LONGITUDE)
static volatile uint8_t fbusGpsNewPosition;
// Time of the last latitude or longitude. fbusGps.lastUpdateUs is refreshed by every
// GPS value, so it cannot tell when a half position is too old to be completed.
static timeUs_t fbusGpsPositionUs;

static fbusServoData_t fbusServo;
static fbusCurrentData_t fbusCurrent;
static fbusEscData_t fbusEsc;

static fbusFlvssData_t fbusFlvss;

#define FBUS_SENSOR_CACHE_SIZE 32
static fbusSensorData_t sensorCache[FBUS_SENSOR_CACHE_SIZE];
static uint8_t sensorCacheIndex = 0;
static fbusObservedSensor_t observedSensors[FBUS_MAX_OBSERVED_SENSORS];
static uint8_t observedSensorCount = 0;
static fbusSensorForwardBuffer_t forwardBuffers[FBUS_SENSOR_MAX_FORWARD_BUFFERS];

void fbusSensorInit(void)
{
    memset(&fbusGps, 0, sizeof(fbusGpsData_t));
    fbusGpsNewPosition = 0;
    fbusGpsPositionUs = 0;
    memset(&fbusServo, 0, sizeof(fbusServoData_t));
    memset(&fbusCurrent, 0, sizeof(fbusCurrentData_t));
    memset(&fbusEsc, 0, sizeof(fbusEscData_t));
    memset(&fbusFlvss, 0, sizeof(fbusFlvssData_t));
    memset(sensorCache, 0, sizeof(sensorCache));
    sensorCacheIndex = 0;
    memset(observedSensors, 0, sizeof(observedSensors));
    observedSensorCount = 0;
    
    fbusSensorInitForwarding();
}

int32_t fbusGpsConvertLatLon(uint32_t fbusData)
{
    bool isNegative = (fbusData & FBUS_GPS_LAT_LON_BIT30) != 0;
    uint32_t minutesTimes10000 = fbusData & FBUS_GPS_LAT_LON_DATA_MASK;
    
    float minutes = (float)minutesTimes10000 / 10000.0f;
    float degrees = minutes / 60.0f;
    
    int32_t result = (int32_t)(degrees * 1e7f);
    
    if (isNegative) {
        result = -result;
    }
    
    return result;
}

int32_t fbusGpsConvertAltitude(uint32_t fbusData)
{
    return (int32_t)fbusData;
}

// FrSky GPS speed (0x0830): knots * 1000. gpsSol.groundSpeed is in cm/s, as every other GPS
// driver fills it and GPS rescue, the OSD and the telemetry read it.
uint16_t fbusGpsConvertSpeed(uint32_t fbusData)
{
    const float cmPerSec = (float)fbusData * (0.514444f / 10.0f);   // knots/1000 * 51.4444 cm/s

    return (uint16_t)MIN(lrintf(cmPerSec), UINT16_MAX);
}

uint16_t fbusGpsConvertCourse(uint32_t fbusData)
{
    uint16_t result = (uint16_t)(fbusData / 10);
    
    if (result >= 3600) {
        result = result % 3600;
    }
    
    return result;
}

bool fbusGpsConvertTime(uint32_t fbusData, fbusGpsTime_t *time)
{
    if (time) {
        memset(time, 0, sizeof(*time));
    }

    // Extract bytes: D3 is type, D4-D6 are data
    uint8_t type = (fbusData >> 24) & 0xFF;

    if (type == FBUS_GPS_TIME_TYPE_TIME && time) {
        time->seconds = (fbusData >> 16) & 0xFF;
        time->minutes = (fbusData >> 8) & 0xFF;
        time->hours = fbusData & 0xFF;
        return true;
    }

    return false;
}

bool fbusGpsConvertDate(uint32_t fbusData, fbusGpsDate_t *date)
{
    if (date) {
        memset(date, 0, sizeof(*date));
    }

    // Extract bytes: D3 is type, D4-D6 are data
    uint8_t type = (fbusData >> 24) & 0xFF;

    if (type == FBUS_GPS_TIME_TYPE_DATE && date) {
        date->day = (fbusData >> 16) & 0xFF;
        date->month = (fbusData >> 8) & 0xFF;
        date->year = 2000 + (fbusData & 0xFF);  // Assuming year is offset from 2000
        return true;
    }

    return false;
}

void fbusServoConvertData(uint32_t fbusData, uint16_t *current, uint16_t *voltage, uint16_t *temperature)
{
    *current = (fbusData & FBUS_SERVO_CURRENT_MASK);
    *voltage = ((fbusData & FBUS_SERVO_VOLTAGE_MASK) >> 8);
    *temperature = ((fbusData & FBUS_SERVO_TEMP_MASK) >> 16);
}

static uint16_t fbusFlvssConvertCellVoltage(uint16_t rawVoltage)
{
    return (rawVoltage + 2U) / 5U;
}

static void fbusFlvssUpdatePackVoltage(void)
{
    if (fbusFlvss.cellCount == 0 || fbusFlvss.cellCount > FBUS_FLVSS_MAX_CELLS) {
        fbusFlvss.voltageCentiVolts = 0;
        fbusFlvss.hasVoltage = false;
        return;
    }

    uint32_t totalVoltageCentiVolts = 0;

    for (uint8_t cellIndex = 0; cellIndex < fbusFlvss.cellCount; cellIndex++) {
        const uint16_t cellVoltage = fbusFlvss.cellVoltageCentiVolts[cellIndex];

        if (cellVoltage == 0) {
            fbusFlvss.voltageCentiVolts = 0;
            fbusFlvss.hasVoltage = false;
            return;
        }

        totalVoltageCentiVolts += cellVoltage;
    }

    fbusFlvss.voltageCentiVolts = totalVoltageCentiVolts;
    fbusFlvss.hasVoltage = true;
}

static fbusDetectedSensorType_e classifySensorTypeByAppId(uint16_t appId)
{
    // FrSky S.Port protocol: Application ID and physical ID are independent.
    // Classify by App ID signatures/ranges so sensors remain detectable even
    // when physical IDs are reconfigured.

    // GPS signature block: 0x0800, 0x0820, 0x0830, 0x0840, 0x0850 (+ low nibble group)
    if ((appId >= FBUS_GPS_LATITUDE_BASE && appId <= (FBUS_GPS_LATITUDE_BASE + 0x0F)) ||
        (appId >= FBUS_GPS_ALTITUDE_BASE && appId <= (FBUS_GPS_ALTITUDE_BASE + 0x0F)) ||
        (appId >= FBUS_GPS_SPEED_BASE && appId <= (FBUS_GPS_SPEED_BASE + 0x0F)) ||
        (appId >= FBUS_GPS_COURSE_BASE && appId <= (FBUS_GPS_COURSE_BASE + 0x0F)) ||
        (appId >= FBUS_GPS_TIME_BASE && appId <= (FBUS_GPS_TIME_BASE + 0x0F))) {
        return FBUS_DETECTED_SENSOR_GPS;
    }

    // XACT Servo signature block: 0x6800~0x680F
    if (appId >= FBUS_SERVO_DATA_BASE && appId <= (FBUS_SERVO_DATA_BASE + 0x0F)) {
        return FBUS_DETECTED_SENSOR_XACT_SERVO;
    }

    // ESC signature blocks from FrSky S.Port v3.5.8 table:
    // 0x0B50~0x0B5F (ESC_V/ESC_C), 0x0B60~0x0B6F (RPM/Consumption), 0x0B70~0x0B7F (Temp)
    if ((appId >= FBUS_ESC_POWER_BASE && appId <= (FBUS_ESC_POWER_BASE + 0x0F)) ||
        (appId >= FBUS_ESC_RPM_CONS_BASE && appId <= (FBUS_ESC_RPM_CONS_BASE + 0x0F)) ||
        (appId >= FBUS_ESC_TEMP_BASE && appId <= (FBUS_ESC_TEMP_BASE + 0x0F))) {
        return FBUS_DETECTED_SENSOR_ESC;
    }

    if (appId >= FBUS_FLVSS_VOLTAGE_BASE && appId <= (FBUS_FLVSS_VOLTAGE_BASE + 0x0F)) {
        return FBUS_DETECTED_SENSOR_FLVSS;
    }

    // FAS current/voltage sensor signatures seen in field captures and FrSky IDs:
    // current 0x0200~0x020F, voltage 0x0210~0x021F, high-precision current 0x0220~0x022F
    if ((appId >= 0x0200 && appId <= 0x020F) ||
        (appId >= 0x0210 && appId <= 0x021F) ||
        (appId >= 0x0220 && appId <= 0x022F)) {
        return FBUS_DETECTED_SENSOR_FAS_150S;
    }

    // FrSKY RPM S.PORT sensor https://www.frsky-rc.com/product/rpm/
    if ((appId >= FBUS_RPM_TEMP1_BASE && appId <= (FBUS_RPM_TEMP1_BASE + 0x0F)) ||
        (appId >= FBUS_RPM_TEMP2_BASE && appId <= (FBUS_RPM_TEMP2_BASE + 0x0F)) ||
        (appId >= FBUS_RPM_BASE && appId <= (FBUS_RPM_BASE + 0x0F))) {
        return FBUS_DETECTED_SENSOR_RPM;
    }

    return FBUS_DETECTED_SENSOR_UNKNOWN;
}

static fbusObservedSensor_t* getObservedSensor(uint8_t physicalId, fbusSensorSource_e source)
{
    for (uint8_t i = 0; i < observedSensorCount; i++) {
        if (observedSensors[i].physicalId == physicalId && observedSensors[i].source == source) {
            return &observedSensors[i];
        }
    }
    return NULL;
}

static fbusObservedSensor_t* getObservedSensorByPhysicalId(uint8_t physicalId)
{
    for (uint8_t i = 0; i < observedSensorCount; i++) {
        if (observedSensors[i].physicalId == physicalId) {
            return &observedSensors[i];
        }
    }
    return NULL;
}

static fbusObservedSensor_t* ensureObservedSensor(uint8_t physicalId, fbusSensorSource_e source)
{
    fbusObservedSensor_t *sensor = getObservedSensor(physicalId, source);
    if (!sensor && observedSensorCount < FBUS_MAX_OBSERVED_SENSORS) {
        sensor = &observedSensors[observedSensorCount++];
        sensor->physicalId = physicalId;
        sensor->source = source;
        sensor->appIdCount = 0;
        sensor->appIdNext = 0;
        sensor->packetCount = 0;
        sensor->detectedType = FBUS_DETECTED_SENSOR_UNKNOWN;
    }

    return sensor;
}

static fbusObservedSensor_t* trackObservedSensor(uint8_t physicalId, uint16_t appId, timeUs_t currentTimeUs, fbusSensorSource_e source)
{
    fbusObservedSensor_t *sensor = ensureObservedSensor(physicalId, source);

    if (sensor) {
        sensor->lastSeenUs = currentTimeUs;
        sensor->packetCount++;

        bool appIdExists = false;
        for (uint8_t i = 0; i < sensor->appIdCount; i++) {
            if (sensor->appIds[i] == appId) {
                appIdExists = true;
                break;
            }
        }

        if (!appIdExists) {
            if (sensor->appIdCount < FBUS_OBSERVED_APP_IDS) {
                sensor->appIds[sensor->appIdCount++] = appId;
            } else {
                // full: replace the one learned longest ago
                sensor->appIds[sensor->appIdNext] = appId;
                sensor->appIdNext = (sensor->appIdNext + 1) % FBUS_OBSERVED_APP_IDS;
            }
        }

        if (sensor->detectedType == FBUS_DETECTED_SENSOR_UNKNOWN) {
            const fbusDetectedSensorType_e detected = classifySensorTypeByAppId(appId);
            if (detected != FBUS_DETECTED_SENSOR_UNKNOWN) {
                sensor->detectedType = detected;
            }
        }
    }

    return sensor;
}

bool fbusSensorIsForwardablePhysicalId(uint8_t physicalId)
{
    return physicalId < FBUS_MAX_PHYSICAL_ID && physicalId != FBUS_FC_MSP_PHYSICAL_ID &&
           physicalId != FBUS_FC_COMMON_PHYSICAL_ID;
}

bool fbusSensorFixForwardedIds(uint8_t *physicalIds, uint8_t count)
{
    bool fixed = false;
    for (uint8_t i = 0; i < count; i++) {
        if (physicalIds[i] != FBUS_INVALID_PHYSICAL_ID && !fbusSensorIsForwardablePhysicalId(physicalIds[i])) {
            physicalIds[i] = FBUS_INVALID_PHYSICAL_ID;
            fixed = true;
        }
    }
    return fixed;
}

void fbusSensorInitForwarding(void)
{
    memset(forwardBuffers, 0, sizeof(forwardBuffers));

    for (uint8_t i = 0; i < FBUS_SENSOR_MAX_FORWARD_BUFFERS; i++) {
#ifdef USE_FBUS_MASTER
        const uint8_t physicalId = fbusMasterConfig()->forwardedSensors[i];
        // A reserved ID is never answered for, so it must not show as forwarded either
        forwardBuffers[i].physicalId = fbusSensorIsForwardablePhysicalId(physicalId) ?
            physicalId : FBUS_INVALID_PHYSICAL_ID;
#else
        forwardBuffers[i].physicalId = FBUS_INVALID_PHYSICAL_ID;
#endif
    }
}

bool fbusSensorIsForwarded(uint8_t physicalId)
{
    for (uint8_t i = 0; i < FBUS_SENSOR_MAX_FORWARD_BUFFERS; i++) {
        if (forwardBuffers[i].physicalId != FBUS_INVALID_PHYSICAL_ID && forwardBuffers[i].physicalId == physicalId) {
            return true;
        }
    }
    return false;
}

static fbusSensorForwardBuffer_t* getForwardBuffer(uint8_t physicalId)
{
    for (uint8_t i = 0; i < FBUS_SENSOR_MAX_FORWARD_BUFFERS; i++) {
        if (forwardBuffers[i].physicalId != FBUS_INVALID_PHYSICAL_ID && forwardBuffers[i].physicalId == physicalId) {
            return &forwardBuffers[i];
        }
    }
    return NULL;
}

// Runs in the FBUS master UART RX callback
static void addFrameToBuffer(uint8_t physicalId, uint16_t appId, uint32_t data, timeUs_t currentTimeUs)
{
    fbusSensorForwardBuffer_t *buffer = getForwardBuffer(physicalId);
    if (!buffer) {
        return;
    }

    buffer->active = true;
    buffer->lastUpdateUs = currentTimeUs;

    // App ID 0: a sensor with nothing to send this time, still alive
    if (appId == 0) {
        return;
    }

    // keep the latest value for each App ID
    uint8_t slot = buffer->valueCount;
    for (uint8_t i = 0; i < buffer->valueCount; i++) {
        if (buffer->values[i].appId == appId) {
            slot = i;
            break;
        }
    }
    if (slot == FBUS_FORWARDED_VALUES) {
        // more App IDs than kept: reuse one already sent
        for (uint8_t i = 0; i < FBUS_FORWARDED_VALUES; i++) {
            if (!buffer->values[i].fresh) {
                slot = i;
                break;
            }
        }
        if (slot == FBUS_FORWARDED_VALUES) {
            return;
        }
    } else if (slot == buffer->valueCount) {
        buffer->valueCount++;
    }

    buffer->values[slot].appId = appId;
    buffer->values[slot].data = data;
    buffer->values[slot].fresh = true;
    buffer->lastValue = slot;
}

bool fbusSensorPeekForwardedFrame(uint8_t physicalId, fbusSensorFrame_t *frame)
{
    if (!frame) {
        return false;
    }

    bool result = false;

    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        const fbusSensorForwardBuffer_t *buffer = getForwardBuffer(physicalId);
        if (buffer) {
            result = true;
            frame->physicalId = physicalId;
            // a silent sensor's last value is not reported either (see fbusSensorGetForwardedFrame)
            frame->valid = buffer->valueCount > 0 && buffer->active &&
                           cmpTimeUs(micros(), buffer->lastUpdateUs) <= FBUS_FORWARDED_STALE_US;
            frame->appId = frame->valid ? buffer->values[buffer->lastValue].appId : 0;
            frame->data = frame->valid ? buffer->values[buffer->lastValue].data : 0;
        }
    }

    return result;
}

bool fbusSensorGetForwardedFrame(uint8_t physicalId, fbusSensorFrame_t *frame)
{
    bool result = false;

    // addFrameToBuffer() runs in the FBUS master UART RX callback
    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        fbusSensorForwardBuffer_t *buffer = getForwardBuffer(physicalId);
        const timeUs_t currentTimeUs = micros();
        if (buffer && buffer->active &&
            cmpTimeUs(currentTimeUs, buffer->lastUpdateUs) <= FBUS_FORWARDED_STALE_US) {
            result = true;
            frame->physicalId = physicalId;
            frame->appId = 0;
            frame->data = 0;
            frame->valid = false;

            int8_t send = -1;
            for (uint8_t n = 0; n < buffer->valueCount; n++) {
                const uint8_t i = (buffer->nextValue + n) % buffer->valueCount;
                if (buffer->values[i].fresh) {
                    send = i;
                    break;
                }
            }
            if (send < 0) {
                // nothing new: repeat the value sent longest ago, if that was a while ago
                timeDelta_t oldest = FBUS_FORWARDED_REPEAT_US;
                for (uint8_t i = 0; i < buffer->valueCount; i++) {
                    const timeDelta_t age = cmpTimeUs(currentTimeUs, buffer->values[i].lastSentUs);
                    if (age > oldest) {
                        oldest = age;
                        send = i;
                    }
                }
            }
            if (send >= 0) {
                fbusForwardedValue_t *value = &buffer->values[send];
                frame->appId = value->appId;
                frame->data = value->data;
                frame->valid = true;
                value->fresh = false;
                value->lastSentUs = currentTimeUs;
                buffer->nextValue = (send + 1) % buffer->valueCount;
            }
        }
    }

    return result;
}

bool fbusSensorProcessDataWithSource(uint8_t physicalId, uint16_t appId, uint32_t data, fbusSensorSource_e source)
{
    timeUs_t currentTimeUs = micros();
    fbusObservedSensor_t *observed = trackObservedSensor(physicalId, appId, currentTimeUs, source);
    const fbusDetectedSensorType_e detectedType = observed ? observed->detectedType : FBUS_DETECTED_SENSOR_UNKNOWN;
    
    // Store in cache
    sensorCache[sensorCacheIndex].physicalId = physicalId;
    sensorCache[sensorCacheIndex].appId = appId;
    sensorCache[sensorCacheIndex].data = data;
    sensorCache[sensorCacheIndex].valid = true;
    sensorCache[sensorCacheIndex].lastUpdateUs = currentTimeUs;
    sensorCacheIndex = (sensorCacheIndex + 1) % FBUS_SENSOR_CACHE_SIZE;

    if (fbusSensorIsForwarded(physicalId)) {
        addFrameToBuffer(physicalId, appId, data, currentTimeUs);
    }

    if (detectedType == FBUS_DETECTED_SENSOR_GPS) {
        if (appId >= FBUS_GPS_LATITUDE_BASE && appId <= (FBUS_GPS_LATITUDE_BASE + 0x0F)) {
            if (data & FBUS_GPS_LAT_LON_BIT31) {
                fbusGps.longitude = fbusGpsConvertLatLon(data);
                fbusGpsNewPosition |= FBUS_GPS_NEW_LONGITUDE;
            } else {
                fbusGps.latitude = fbusGpsConvertLatLon(data);
                fbusGpsNewPosition |= FBUS_GPS_NEW_LATITUDE;
            }
            fbusGpsPositionUs = currentTimeUs;
            fbusGps.hasPosition = true;
            fbusGps.lastUpdateUs = currentTimeUs;  

        } else if (appId >= FBUS_GPS_ALTITUDE_BASE && appId <= (FBUS_GPS_ALTITUDE_BASE + 0x0F)) {
            fbusGps.altitudeCm = fbusGpsConvertAltitude(data);
            fbusGps.hasAltitude = true;
            fbusGps.lastUpdateUs = currentTimeUs;
            
        } else if (appId >= FBUS_GPS_SPEED_BASE && appId <= (FBUS_GPS_SPEED_BASE + 0x0F)) {
            fbusGps.speedMilliKnots = data;
            fbusGps.hasSpeed = true;
            fbusGps.lastUpdateUs = currentTimeUs;
            
        } else if (appId >= FBUS_GPS_COURSE_BASE && appId <= (FBUS_GPS_COURSE_BASE + 0x0F)) {
            fbusGps.courseDeg = fbusGpsConvertCourse(data);
            fbusGps.hasCourse = true;
            fbusGps.lastUpdateUs = currentTimeUs;
            
        } else if (appId >= FBUS_GPS_TIME_BASE && appId <= (FBUS_GPS_TIME_BASE + 0x0F)) {
            uint8_t type = (data >> 24) & 0xFF;
            if (type == FBUS_GPS_TIME_TYPE_TIME) {
                fbusGps.hasTime = fbusGpsConvertTime(data, &fbusGps.time);
            } else if (type == FBUS_GPS_TIME_TYPE_DATE) {
                fbusGps.hasDate = fbusGpsConvertDate(data, &fbusGps.date);
            }
            fbusGps.lastUpdateUs = currentTimeUs;
        }
        
        return true;
    }
    
    if (detectedType == FBUS_DETECTED_SENSOR_XACT_SERVO) {
        if (appId >= FBUS_SERVO_DATA_BASE && appId <= (FBUS_SERVO_DATA_BASE + 0x0F)) {
#ifdef USE_FBUS_MASTER
            // Only the FBUS master link can send XACT read/write frames, so servo
            // programming tracking is scoped to sensors observed on that source.
            if (source == FBUS_SENSOR_SOURCE_FBUS) {
                fbusXactTrackServo(physicalId, appId, currentTimeUs);
            }
#endif
            fbusServoConvertData(data, &fbusServo.currentDeciAmps,
                                &fbusServo.voltageDeciVolts,
                                &fbusServo.temperatureDegC);
            fbusServo.hasData = true;
            fbusServo.lastUpdateUs = currentTimeUs;
        }
        
        return true;
    }

    if (detectedType == FBUS_DETECTED_SENSOR_FAS_150S) {
        if (appId >= FBUS_CURRENT_BASE && appId <= (FBUS_CURRENT_BASE + 0x0F)) {
            fbusCurrent.currentDeciAmps = data;
            fbusCurrent.hasCurrent = true;
            fbusCurrent.lastUpdateUs = currentTimeUs;
            return true;
        }

        if (appId >= FBUS_VOLTAGE_BASE && appId <= (FBUS_VOLTAGE_BASE + 0x0F)) {
            fbusCurrent.voltageCentiVolts = data;
            fbusCurrent.hasVoltage = true;
            fbusCurrent.lastUpdateUs = currentTimeUs;
            return true;
        }

        if (appId >= FBUS_HIGH_PREC_CURRENT_BASE && appId <= (FBUS_HIGH_PREC_CURRENT_BASE + 0x0F)) {
            fbusCurrent.currentMilliAmps = (uint16_t)(data & 0xFFFF);
            fbusCurrent.hasHighPrecisionCurrent = true;
            fbusCurrent.lastUpdateUs = currentTimeUs;
            return true;
        }

        return false;
    }

    if (detectedType == FBUS_DETECTED_SENSOR_FLVSS) {
        if (appId >= FBUS_FLVSS_VOLTAGE_BASE && appId <= (FBUS_FLVSS_VOLTAGE_BASE + 0x0F)) {
            const uint8_t cellBaseIndex = data & 0x0FU;
            const uint8_t totalCellCount = (data >> 4) & 0x0FU;
            const uint16_t firstCellRaw = (data >> 8) & 0x0FFFU;
            const uint16_t secondCellRaw = (data >> 20) & 0x0FFFU;

            if (cellBaseIndex >= FBUS_FLVSS_MAX_CELLS || (cellBaseIndex & 0x01U) || totalCellCount == 0 || totalCellCount > FBUS_FLVSS_MAX_CELLS) {
                return false;
            }

            if (fbusFlvss.cellCount != totalCellCount) {
                memset(fbusFlvss.cellVoltageCentiVolts, 0, sizeof(fbusFlvss.cellVoltageCentiVolts));
            }

            fbusFlvss.cellCount = totalCellCount;
            fbusFlvss.cellVoltageCentiVolts[cellBaseIndex] = fbusFlvssConvertCellVoltage(firstCellRaw);

            if ((cellBaseIndex + 1U) < totalCellCount) {
                fbusFlvss.cellVoltageCentiVolts[cellBaseIndex + 1U] = fbusFlvssConvertCellVoltage(secondCellRaw);
            }

            fbusFlvss.lastUpdateUs = currentTimeUs;
            fbusFlvssUpdatePackVoltage();
            return true;
        }

        return false;
    }

    if (detectedType == FBUS_DETECTED_SENSOR_ESC) {
        // ESC_POWER 0x0B50~0x0B5F:
        // bits 0..15 voltage (V/100), bits 16..31 current (A/100)
        if (appId >= FBUS_ESC_POWER_BASE && appId <= (FBUS_ESC_POWER_BASE + 0x0F)) {
            fbusEsc.voltageCentiVolts = (uint16_t)(data & 0xFFFFU);
            fbusEsc.currentCentiAmps = (uint16_t)((data >> 16) & 0xFFFFU);
            fbusEsc.hasPower = true;
            fbusEsc.lastUpdateUs = currentTimeUs;
            return true;
        }

        // ESC_R&C 0x0B60~0x0B6F:
        // bits 0..15 ERPM/100, bits 16..31 consumption (mAh)
        if (appId >= FBUS_ESC_RPM_CONS_BASE && appId <= (FBUS_ESC_RPM_CONS_BASE + 0x0F)) {
            fbusEsc.erpm = (uint32_t)(data & 0xFFFFU) * 100U;
            fbusEsc.consumptionMah = (uint16_t)((data >> 16) & 0xFFFFU);
            fbusEsc.hasRpm = true;
            fbusEsc.hasConsumption = true;
            fbusEsc.lastUpdateUs = currentTimeUs;
            return true;
        }

        // ESC_TEMP 0x0B70~0x0B7F:
        // bits 0..7 temperature (C)
        if (appId >= FBUS_ESC_TEMP_BASE && appId <= (FBUS_ESC_TEMP_BASE + 0x0F)) {
            fbusEsc.temperatureDegC = (uint8_t)(data & 0xFFU);
            fbusEsc.hasTemperature = true;
            fbusEsc.lastUpdateUs = currentTimeUs;
            return true;
        }

        return false;
    }

    if (detectedType == FBUS_DETECTED_SENSOR_RPM) {
        if (appId >= FBUS_RPM_TEMP1_BASE && appId <= (FBUS_RPM_TEMP1_BASE + 0x0F)) {
            fbusEsc.temperatureDegC = (uint8_t)(data & 0xFFU);
            fbusEsc.hasTemperature = true;
            fbusEsc.lastUpdateUs = currentTimeUs;
            return true;
        }
        if (appId >= FBUS_RPM_TEMP2_BASE && appId <= (FBUS_RPM_TEMP2_BASE + 0x0F)) {
            fbusEsc.temperature2DegC = (uint8_t)(data & 0xFFU);
            fbusEsc.hasTemperature = true;
            fbusEsc.lastUpdateUs = currentTimeUs;
            return true;
        }
        if (appId >= FBUS_RPM_BASE && appId <= (FBUS_RPM_BASE + 0x0F)) {
            // Sensor goes as high as 300k RPM, we need 19 bits for that.
            fbusEsc.erpm = (uint32_t)(data & 0x7FFFFU);
            fbusEsc.hasRpm = true;
            fbusEsc.lastUpdateUs = currentTimeUs;
            return true;
        }
        return false;
    }
    
    return false;
}

bool fbusSensorProcessData(uint8_t physicalId, uint16_t appId, uint32_t data)
{
    return fbusSensorProcessDataWithSource(physicalId, appId, data, FBUS_SENSOR_SOURCE_FBUS);
}

void fbusSensorObservePhysicalIdWithSource(uint8_t physicalId, fbusSensorSource_e source)
{
    fbusObservedSensor_t *sensor = ensureObservedSensor(physicalId, source);
    if (sensor) {
        sensor->lastSeenUs = micros();
    }
}

void fbusSensorObservePhysicalId(uint8_t physicalId)
{
    fbusSensorObservePhysicalIdWithSource(physicalId, FBUS_SENSOR_SOURCE_FBUS);
}

void fbusSensorUpdate(timeUs_t currentTimeUs)
{
    // fbusSensorProcessData() runs in the FBUS master UART RX callback and writes these
    // structs: check and expire in one block, so that a value received in between is not cleared.
    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        if (fbusGps.lastUpdateUs > 0 && cmpTimeUs(currentTimeUs, fbusGps.lastUpdateUs) > 1000000) {
            fbusGps.hasPosition = false;
            fbusGps.hasAltitude = false;
            fbusGps.hasSpeed = false;
            fbusGps.hasCourse = false;
            fbusGps.hasTime = false;
            fbusGps.hasDate = false;
        }

        // A latitude must not pair with a much later longitude, or the other way round
        if (fbusGpsNewPosition && cmpTimeUs(currentTimeUs, fbusGpsPositionUs) > 1000000) {
            fbusGpsNewPosition = 0;
        }

        if (fbusServo.lastUpdateUs > 0 && cmpTimeUs(currentTimeUs, fbusServo.lastUpdateUs) > 1000000) {
            fbusServo.hasData = false;
        }

        if (fbusCurrent.lastUpdateUs > 0 && cmpTimeUs(currentTimeUs, fbusCurrent.lastUpdateUs) > 1000000) {
            fbusCurrent.hasCurrent = false;
            fbusCurrent.hasVoltage = false;
            fbusCurrent.hasHighPrecisionCurrent = false;
        }

        if (fbusEsc.lastUpdateUs > 0 && cmpTimeUs(currentTimeUs, fbusEsc.lastUpdateUs) > 1000000) {
            fbusEsc.hasPower = false;
            fbusEsc.hasRpm = false;
            fbusEsc.hasConsumption = false;
            fbusEsc.hasTemperature = false;
        }

        if (fbusFlvss.lastUpdateUs > 0 && cmpTimeUs(currentTimeUs, fbusFlvss.lastUpdateUs) > 1000000) {
            memset(fbusFlvss.cellVoltageCentiVolts, 0, sizeof(fbusFlvss.cellVoltageCentiVolts));
            fbusFlvss.voltageCentiVolts = 0;
            fbusFlvss.cellCount = 0;
            fbusFlvss.hasVoltage = false;
        }
    }

#ifdef USE_GPS
    if (gpsUsesFbusTransport()) {
        if (fbusGps.hasPosition) {
            // Feed each new position once, as a serial GPS does: onGpsNewData() and
            // GPS rescue treat every GPS_MSP_UPDATE as a new sample.
            fbusGpsData_t gps;
            bool newPosition = false;

            ATOMIC_BLOCK(NVIC_PRIO_MAX) {
                if ((fbusGpsNewPosition & FBUS_GPS_NEW_POSITION) == FBUS_GPS_NEW_POSITION) {
                    fbusGpsNewPosition = 0;
                    memcpy(&gps, &fbusGps, sizeof(gps));
                    newPosition = true;
                }
            }

            if (newPosition) {
                gpsSol.llh.lat = gps.latitude;
                gpsSol.llh.lon = gps.longitude;

                if (gps.hasAltitude) {
                    gpsSol.llh.altCm = gps.altitudeCm;
                }

                if (gps.hasSpeed) {
                    gpsSol.groundSpeed = fbusGpsConvertSpeed(gps.speedMilliKnots);
                    gpsSol.speed3d = gpsSol.groundSpeed;
                }

                if (gps.hasCourse) {
                    gpsSol.groundCourse = gps.courseDeg;
                }

                gpsSol.numSat = 5;
                gpsSol.hdop = 100;
                gpsData.lastMessage = millis();
                gpsSetFixState(true);
                GPS_update |= GPS_MSP_UPDATE;
            }
        } else {
            sensorsClear(SENSOR_GPS);
            gpsSetFixState(false);
            gpsSol.numSat = 0;
        }
    }
#endif
}

void fbusSensorGetGpsData(fbusGpsData_t *gpsData)
{
    if (gpsData) {
        ATOMIC_BLOCK(NVIC_PRIO_MAX) {
            memcpy(gpsData, &fbusGps, sizeof(fbusGpsData_t));
        }
    }
}

bool fbusSensorHasGpsData(void)
{
    timeUs_t currentTimeUs = micros();
    
    if (fbusGps.hasPosition && fbusGps.lastUpdateUs > 0) {
        if (cmpTimeUs(currentTimeUs, fbusGps.lastUpdateUs) < 1000000) {
            return true;
        }
    }
    
    return false;
}

void fbusSensorGetServoData(fbusServoData_t *servoData)
{
    if (servoData) {
        ATOMIC_BLOCK(NVIC_PRIO_MAX) {
            memcpy(servoData, &fbusServo, sizeof(fbusServoData_t));
        }
    }
}

bool fbusSensorHasServoData(void)
{
    timeUs_t currentTimeUs = micros();
    
    if (fbusServo.hasData && fbusServo.lastUpdateUs > 0) {
        if (cmpTimeUs(currentTimeUs, fbusServo.lastUpdateUs) < 1000000) {
            return true;
        }
    }
    
    return false;
}

void fbusSensorGetCurrentData(fbusCurrentData_t *currentData)
{
    if (currentData) {
        ATOMIC_BLOCK(NVIC_PRIO_MAX) {
            memcpy(currentData, &fbusCurrent, sizeof(fbusCurrentData_t));
        }
    }
}

bool fbusSensorHasCurrentData(void)
{
    timeUs_t currentTimeUs = micros();

    if ((fbusCurrent.hasCurrent || fbusCurrent.hasVoltage || fbusCurrent.hasHighPrecisionCurrent)
        && fbusCurrent.lastUpdateUs > 0) {
        if (cmpTimeUs(currentTimeUs, fbusCurrent.lastUpdateUs) < 1000000) {
            return true;
        }
    }

    return false;
}

bool fbusSensorGetBatteryVoltageCentiVolts(uint32_t *voltageCentiVolts)
{
    const timeUs_t currentTimeUs = micros();
    const bool hasCurrentVoltage = fbusCurrent.hasVoltage
        && fbusCurrent.lastUpdateUs > 0
        && cmpTimeUs(currentTimeUs, fbusCurrent.lastUpdateUs) < 1000000;
    const bool hasFlvssVoltage = fbusFlvss.hasVoltage
        && fbusFlvss.lastUpdateUs > 0
        && cmpTimeUs(currentTimeUs, fbusFlvss.lastUpdateUs) < 1000000;

    if (voltageCentiVolts) {
        *voltageCentiVolts = hasCurrentVoltage ? fbusCurrent.voltageCentiVolts
            : (hasFlvssVoltage ? fbusFlvss.voltageCentiVolts : 0);
    }

    return hasCurrentVoltage || hasFlvssVoltage;
}

void fbusSensorGetEscData(fbusEscData_t *escData)
{
    if (escData) {
        ATOMIC_BLOCK(NVIC_PRIO_MAX) {
            memcpy(escData, &fbusEsc, sizeof(fbusEscData_t));
        }
    }
}

bool fbusSensorHasEscData(void)
{
    timeUs_t currentTimeUs = micros();

    if ((fbusEsc.hasPower || fbusEsc.hasRpm || fbusEsc.hasConsumption || fbusEsc.hasTemperature )
        && fbusEsc.lastUpdateUs > 0) {
        if (cmpTimeUs(currentTimeUs, fbusEsc.lastUpdateUs) < 1000000) {
            return true;
        }
    }

    return false;
}

void fbusSensorGetFlvssData(fbusFlvssData_t *flvssData)
{
    if (flvssData) {
        ATOMIC_BLOCK(NVIC_PRIO_MAX) {
            memcpy(flvssData, &fbusFlvss, sizeof(fbusFlvssData_t));
        }
    }
}

bool fbusSensorHasFlvssData(void)
{
    timeUs_t currentTimeUs = micros();

    if (fbusFlvss.hasVoltage && fbusFlvss.lastUpdateUs > 0) {
        if (cmpTimeUs(currentTimeUs, fbusFlvss.lastUpdateUs) < 1000000) {
            return true;
        }
    }

    return false;
}

uint8_t fbusSensorGetObservedCount(void)
{
    return observedSensorCount;
}

const fbusObservedSensor_t* fbusSensorGetObserved(uint8_t index)
{
    if (index < observedSensorCount) {
        return &observedSensors[index];
    }
    return NULL;
}

void fbusSensorClearObserved(void)
{
    memset(observedSensors, 0, sizeof(observedSensors));
    observedSensorCount = 0;
}

// The observed sensors are updated by the FBUS master UART RX callback.
bool fbusSensorIsObservedOnFbus(uint8_t physicalId)
{
    bool found = false;

    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        found = getObservedSensor(physicalId, FBUS_SENSOR_SOURCE_FBUS) != NULL;
    }

    return found;
}

int8_t fbusSensorFindFbusPhysicalId(uint16_t appId)
{
    int8_t physicalId = -1;

    if (appId == 0) {
        return -1;
    }

    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        for (uint8_t i = 0; i < observedSensorCount && physicalId < 0; i++) {
            const fbusObservedSensor_t *sensor = &observedSensors[i];
            if (sensor->source != FBUS_SENSOR_SOURCE_FBUS) {
                continue;
            }
            for (uint8_t j = 0; j < sensor->appIdCount; j++) {
                if (sensor->appIds[j] == appId) {
                    physicalId = sensor->physicalId;
                    break;
                }
            }
        }
    }

    return physicalId;
}

uint8_t fbusSensorCountFbusAppId(uint16_t appId)
{
    uint8_t count = 0;

    if (appId == 0) {
        return 0;
    }

    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        for (uint8_t i = 0; i < observedSensorCount; i++) {
            const fbusObservedSensor_t *sensor = &observedSensors[i];
            if (sensor->source != FBUS_SENSOR_SOURCE_FBUS) {
                continue;
            }
            for (uint8_t j = 0; j < sensor->appIdCount; j++) {
                if (sensor->appIds[j] == appId) {
                    count++;
                    break;
                }
            }
        }
    }

    return count;
}

const char* fbusSensorGetName(uint8_t physicalId)
{
    fbusObservedSensor_t *observed = getObservedSensorByPhysicalId(physicalId);
    if (observed) {
        switch (observed->detectedType) {
            case FBUS_DETECTED_SENSOR_GPS:
                return "GPS";
            case FBUS_DETECTED_SENSOR_ESC:
                return "ESC";
            case FBUS_DETECTED_SENSOR_FAS_150S:
                return "FAS_150S";
            case FBUS_DETECTED_SENSOR_FLVSS:
                return "FLVSS";
            case FBUS_DETECTED_SENSOR_XACT_SERVO:
                return "XACT_SERVO";
            case FBUS_DETECTED_SENSOR_RPM:
                return "RPM";
            case FBUS_DETECTED_SENSOR_UNKNOWN:
            default:
                break;
        }
    }

    if (physicalId < sizeof(fbusSensorNames) / sizeof(fbusSensorNames[0]) && fbusSensorNames[physicalId]) {
        return fbusSensorNames[physicalId];
    }
    return "UNKNOWN";
}

const char* fbusSensorGetSourceName(fbusSensorSource_e source)
{
    switch (source) {
        case FBUS_SENSOR_SOURCE_SPORT:
            return "SPORT";
        case FBUS_SENSOR_SOURCE_FBUS:
            return "FBUS";
        default:
            return "UNKNOWN";
    }
}

#endif // USE_FBUS_MASTER || USE_SPORT_MASTER
