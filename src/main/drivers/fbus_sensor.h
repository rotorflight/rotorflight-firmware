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

#include <stdint.h>
#include <stdbool.h>
#include "common/time.h"

// Frame forwarding configuration
#define FBUS_FORWARDED_VALUES 16            // App IDs kept per forwarded sensor (an RB sends 9)
// A sensor is polled in turn with every other sensor on the line, and less often while servos
// are programmed (see fbusMasterPrepareFrame), so allow a few seconds without data
#define FBUS_FORWARDED_STALE_US 3000000     // no data for this long: stop answering for it
#define FBUS_FORWARDED_REPEAT_US 500000     // a value not sent for this long is sent again
#define FBUS_SENSOR_MAX_FORWARD_BUFFERS 8

// FBUS Sensor Physical IDs
typedef enum {
    FBUS_SENSOR_VARIO2      = 0x00,
    FBUS_SENSOR_FLVSS       = 0x01,
    FBUS_SENSOR_CURRENT     = 0x02,
    FBUS_SENSOR_GPS         = 0x03,
    FBUS_SENSOR_RPM         = 0x04,
    FBUS_SENSOR_SP2UART_A   = 0x05,  // Host
    FBUS_SENSOR_SP2UART_B   = 0x06,  // Remote
    FBUS_SENSOR_FAS_150S    = 0x07,
    FBUS_SENSOR_SBEC        = 0x08,
    FBUS_SENSOR_AIR_SPEED   = 0x09,
    FBUS_SENSOR_ESC         = 0x0A,
    FBUS_SENSOR_PSD_30      = 0x0B,
    FBUS_SENSOR_XACT_SERVO  = 0x0C,
    FBUS_SENSOR_SD1         = 0x10,
    FBUS_SENSOR_VS600       = 0x12,
    FBUS_SENSOR_GASSUIT     = 0x16,
    FBUS_SENSOR_FSD         = 0x17,
    FBUS_SENSOR_GATEWAY     = 0x18,
    FBUS_SENSOR_REDUNDANCY_BUS = 0x19,
    FBUS_SENSOR_S6R         = 0x1A,
    FBUS_MAX_PHYSICAL_ID    = 0x1B,
} fbusSensorPhysicalId_e;

#define FBUS_MAX_PHYS_ID FBUS_MAX_PHYSICAL_ID
#define FBUS_INVALID_PHYSICAL_ID UINT8_MAX

// Physical IDs the FC answers itself on the receiver's F.Bus/S.Port line.
// A sensor using one of them cannot be forwarded to the radio.
#define FBUS_FC_MSP_PHYSICAL_ID     0x0D
#define FBUS_FC_COMMON_PHYSICAL_ID  0x1B

// FBUS GPS Data IDs
typedef enum {
    FBUS_GPS_LATITUDE_BASE  = 0x0800,  // 0x0800~0x080f, bit31 differentiates latitude/longitude
    FBUS_GPS_ALTITUDE_BASE  = 0x0820,  // 0x0820~0x082f
    FBUS_GPS_SPEED_BASE     = 0x0830,  // 0x0830~0x083f
    FBUS_GPS_COURSE_BASE    = 0x0840,  // 0x0840~0x084f
    FBUS_GPS_TIME_BASE      = 0x0850,  // 0x0850~0x085f
} fbusGpsDataId_e;

// GPS Latitude/Longitude bit definitions
#define FBUS_GPS_LAT_LON_BIT31      (1U << 31)  // 0=Latitude, 1=Longitude
#define FBUS_GPS_LAT_LON_BIT30      (1U << 30)  // 0=North/East, 1=South/West
#define FBUS_GPS_LAT_LON_DATA_MASK  0x3FFFFFFF  // Bits 0-29: Data

// GPS Time data byte definitions
#define FBUS_GPS_TIME_TYPE_TIME     0x00  // D3: UTC Time (Second/Minute/Hour)
#define FBUS_GPS_TIME_TYPE_DATE     0x01  // D3: Date (Date/Month/Year)

// FBUS Servo Data IDs
typedef enum {
    FBUS_SERVO_DATA_BASE        = 0x6800,  // 0x6800~0x680F
} fbusServoDataId_e;

// FBUS FAS/Current sensor Data IDs
typedef enum {
    FBUS_CURRENT_BASE           = 0x0200,  // 0x0200~0x020F, Current (A/10)
    FBUS_VOLTAGE_BASE           = 0x0210,  // 0x0210~0x021F, Voltage (V/100)
    FBUS_HIGH_PREC_CURRENT_BASE = 0x0220,  // 0x0220~0x022F, Current (A/1000)
} fbusCurrentDataId_e;

typedef enum {
    FBUS_FLVSS_VOLTAGE_BASE     = 0x0300,  // 0x0300~0x030F, Packed cell voltages (V/500)
} fbusFlvssDataId_e;

// FBUS ESC Data IDs
typedef enum {
    FBUS_ESC_POWER_BASE         = 0x0B50,  // 0x0B50~0x0B5F, ESC V/C
    FBUS_ESC_RPM_CONS_BASE      = 0x0B60,  // 0x0B60~0x0B6F, ESC RPM/Consumption
    FBUS_ESC_TEMP_BASE          = 0x0B70,  // 0x0B70~0x0B7F, ESC Temperature
} fbusEscDataId_e;

// Servo data byte definitions
#define FBUS_SERVO_CURRENT_MASK     0x000000FF  // Bits 0-7: Current (0.1A, 0~25.5A)
#define FBUS_SERVO_VOLTAGE_MASK     0x0000FF00  // Bits 8-15: Voltage (0.1V, 0~25.5V)
#define FBUS_SERVO_TEMP_MASK        0x00FF0000  // Bits 16-23: Temperature (1°C, 0~255°C)

// FrSKY RPM S.PORT sensor https://www.frsky-rc.com/product/rpm/
typedef enum {
    FBUS_RPM_TEMP1_BASE         = 0x0400,  // 0x0400~0x040F, Temperature
    FBUS_RPM_TEMP2_BASE         = 0x0410,  // 0x0410~0x041F, Temperature
    FBUS_RPM_BASE               = 0x0500,  // 0x0500~0x050F, RPM Sensor
} fbusRpmDataId_e;


// FBUS Sensor data structure
typedef struct {
    uint8_t physicalId;
    uint16_t appId;
    uint32_t data;
    bool valid;
    timeUs_t lastUpdateUs;
} fbusSensorData_t;

// Frame buffer for forwarding to receiver
typedef struct {
    uint8_t physicalId;
    uint16_t appId;
    uint32_t data;
    bool valid;
} fbusSensorFrame_t;

// A forwarded sensor's latest value for each of its App IDs. Sent one App ID after
// another, so a value the sensor sends often cannot crowd out the others.
typedef struct {
    uint16_t appId;
    uint32_t data;
    bool fresh;          // not yet sent to the receiver
    timeUs_t lastSentUs;
} fbusForwardedValue_t;

typedef struct {
    uint8_t physicalId;  // Physical ID this buffer is for
    fbusForwardedValue_t values[FBUS_FORWARDED_VALUES];
    uint8_t valueCount;
    uint8_t nextValue;   // where the next search for a fresh value starts
    uint8_t lastValue;   // the value received last
    bool active;         // a frame has been received from the sensor
    timeUs_t lastUpdateUs;
} fbusSensorForwardBuffer_t;

// GPS specific time/date structures
typedef struct {
    uint8_t hours;          // UTC hours
    uint8_t minutes;        // UTC minutes
    uint8_t seconds;        // UTC seconds
} fbusGpsTime_t;

typedef struct {
    uint8_t day;            // Day
    uint8_t month;          // Month
    uint16_t year;          // Year
} fbusGpsDate_t;

// GPS specific data structure
typedef struct {
    int32_t latitude;       // Latitude in degrees * 1e7 (Rotorflight format)
    int32_t longitude;      // Longitude in degrees * 1e7 (Rotorflight format)
    int32_t altitudeCm;     // Altitude in cm
    uint32_t speedMilliKnots; // Speed in knots * 1000 (FrSky GPS Speed 0x0830 U32 format)
    uint16_t courseDeg;     // Course in degrees * 10 (Rotorflight groundCourse format)
    fbusGpsTime_t time;     // UTC time
    fbusGpsDate_t date;     // UTC date
    bool hasPosition;       // Position data valid
    bool hasAltitude;       // Altitude data valid
    bool hasSpeed;          // Speed data valid
    bool hasCourse;         // Course data valid
    bool hasTime;           // Time data valid
    bool hasDate;           // Date data valid
    timeUs_t lastUpdateUs;
} fbusGpsData_t;

// Servo specific data structure
typedef struct {
    uint16_t currentDeciAmps;   // Current in 0.1A (0~255 = 0~25.5A)
    uint16_t voltageDeciVolts;  // Voltage in 0.1V (0~255 = 0~25.5V)
    uint16_t temperatureDegC;   // Temperature in °C (0~255°C)
    bool hasData;               // Data valid
    timeUs_t lastUpdateUs;
} fbusServoData_t;

// Current sensor specific data structure (CURRENT/FAS-150S)
typedef struct {
    uint32_t currentDeciAmps;        // Current in 0.1A from 0x0200~0x020F
    uint32_t voltageCentiVolts;      // Voltage in 0.01V from 0x0210~0x021F
    uint16_t currentMilliAmps;       // Current in 0.001A from 0x0220~0x022F
    bool hasCurrent;
    bool hasVoltage;
    bool hasHighPrecisionCurrent;
    timeUs_t lastUpdateUs;
} fbusCurrentData_t;

// ESC sensor specific data structure (ESC)
typedef struct {
    uint16_t voltageCentiVolts;      // Voltage in 0.01V from 0x0B50~0x0B5F (bits 0..15)
    uint16_t currentCentiAmps;       // Current in 0.01A from 0x0B50~0x0B5F (bits 16..31)
    uint32_t erpm;                   // ERPM from 0x0B60~0x0B6F (bits 0..15)
    uint16_t consumptionMah;         // Consumption in mAh from 0x0B60~0x0B6F (bits 16..31)
    uint8_t temperatureDegC;         // Temperature in C from 0x0B70~0x0B7F (bits 0..7)
    uint8_t temperature2DegC;         // Temperature in C from 0x0B70~0x0B7F (bits 0..7)
    bool hasPower;
    bool hasRpm;
    bool hasConsumption;
    bool hasTemperature;
    timeUs_t lastUpdateUs;
} fbusEscData_t;

// FLVSS cell sensor data structure
#define FBUS_FLVSS_MAX_CELLS 8

typedef struct {
    uint16_t cellVoltageCentiVolts[FBUS_FLVSS_MAX_CELLS];
    uint32_t voltageCentiVolts;      // Sum of the cells, 0.01V
    uint8_t cellCount;
    bool hasVoltage;                 // Every cell reported, pack voltage valid
    timeUs_t lastUpdateUs;
} fbusFlvssData_t;

// Function prototypes
void fbusSensorInit(void);
void fbusSensorUpdate(timeUs_t currentTimeUs);
bool fbusSensorProcessData(uint8_t physicalId, uint16_t appId, uint32_t data);
void fbusSensorObservePhysicalId(uint8_t physicalId);
void fbusSensorGetGpsData(fbusGpsData_t *gpsData);
bool fbusSensorHasGpsData(void);
void fbusSensorGetServoData(fbusServoData_t *servoData);
bool fbusSensorHasServoData(void);
void fbusSensorGetCurrentData(fbusCurrentData_t *currentData);
bool fbusSensorHasCurrentData(void);
bool fbusSensorGetBatteryVoltageCentiVolts(uint32_t *voltageCentiVolts);
void fbusSensorGetEscData(fbusEscData_t *escData);
bool fbusSensorHasEscData(void);
void fbusSensorGetFlvssData(fbusFlvssData_t *flvssData);
bool fbusSensorHasFlvssData(void);

// GPS data conversion functions
int32_t fbusGpsConvertLatLon(uint32_t fbusData);
int32_t fbusGpsConvertAltitude(uint32_t fbusData);
uint16_t fbusGpsConvertSpeed(uint32_t fbusData);
uint16_t fbusGpsConvertCourse(uint32_t fbusData);
bool fbusGpsConvertTime(uint32_t fbusData, fbusGpsTime_t *time);
bool fbusGpsConvertDate(uint32_t fbusData, fbusGpsDate_t *date);

// Servo data conversion functions
void fbusServoConvertData(uint32_t fbusData, uint16_t *current, uint16_t *voltage, uint16_t *temperature);

// Observed sensor tracking:
// the observed table is keyed by (physicalId, source), so allow a full set of
// physical IDs for each supported source.
#define FBUS_MAX_OBSERVED_SENSORS_PER_SOURCE 32
// App IDs remembered per device. With more, the one learned longest ago is replaced,
// so every App ID a device sends is found within one round of its values.
#define FBUS_OBSERVED_APP_IDS 16
typedef enum {
    FBUS_DETECTED_SENSOR_UNKNOWN = 0,
    FBUS_DETECTED_SENSOR_GPS,
    FBUS_DETECTED_SENSOR_ESC,
    FBUS_DETECTED_SENSOR_FAS_150S,
    FBUS_DETECTED_SENSOR_FLVSS,
    FBUS_DETECTED_SENSOR_XACT_SERVO,
    FBUS_DETECTED_SENSOR_RPM,
} fbusDetectedSensorType_e;

typedef enum {
    FBUS_SENSOR_SOURCE_FBUS = 0,
    FBUS_SENSOR_SOURCE_SPORT,
    FBUS_SENSOR_SOURCE_COUNT,
} fbusSensorSource_e;

#define FBUS_MAX_OBSERVED_SENSORS (FBUS_MAX_OBSERVED_SENSORS_PER_SOURCE * FBUS_SENSOR_SOURCE_COUNT)

typedef struct {
    uint8_t physicalId;
    fbusSensorSource_e source;
    uint16_t appIds[FBUS_OBSERVED_APP_IDS];
    uint8_t appIdCount;
    uint8_t appIdNext;    // the entry replaced next once the table is full
    timeUs_t lastSeenUs;
    uint32_t packetCount;
    fbusDetectedSensorType_e detectedType;
} fbusObservedSensor_t;

uint8_t fbusSensorGetObservedCount(void);
const fbusObservedSensor_t* fbusSensorGetObserved(uint8_t index);
void fbusSensorClearObserved(void);
// Whether a device with this physical ID has answered on the FBUS master line
bool fbusSensorIsObservedOnFbus(uint8_t physicalId);
// The physical ID of the device on the FBUS master line that sends this App ID, or -1
int8_t fbusSensorFindFbusPhysicalId(uint16_t appId);
// How many devices on the FBUS master line send this App ID
uint8_t fbusSensorCountFbusAppId(uint16_t appId);
const char* fbusSensorGetName(uint8_t physicalId);
const char* fbusSensorGetSourceName(fbusSensorSource_e source);

// Frame forwarding functions
// Whether a sensor with this physical ID can be forwarded: a valid ID
// that is not one of the IDs the FC answers itself
bool fbusSensorIsForwardablePhysicalId(uint8_t physicalId);
// Replace every ID that cannot be forwarded with FBUS_INVALID_PHYSICAL_ID.
// Returns true if any ID was replaced.
bool fbusSensorFixForwardedIds(uint8_t *physicalIds, uint8_t count);
void fbusSensorInitForwarding(void);
bool fbusSensorIsForwarded(uint8_t physicalId);
// The value received last, without taking it. False if the sensor is not forwarded.
bool fbusSensorPeekForwardedFrame(uint8_t physicalId, fbusSensorFrame_t *frame);
// The next value not yet sent, one App ID after another. With none, the value sent longest
// ago if that was over FBUS_FORWARDED_REPEAT_US ago (a sensor may send a value that does not
// change only now and then), else frame->valid is false. False if the sensor is not forwarded
// or has sent nothing for FBUS_FORWARDED_STALE_US.
bool fbusSensorGetForwardedFrame(uint8_t physicalId, fbusSensorFrame_t *frame);
bool fbusSensorProcessDataWithSource(uint8_t physicalId, uint16_t appId, uint32_t data, fbusSensorSource_e source);
void fbusSensorObservePhysicalIdWithSource(uint8_t physicalId, fbusSensorSource_e source);
