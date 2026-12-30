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
 * ESC telemetry frames, from the serial port to escSensorData_t: which
 * protocols report a BEC temperature, and the data age when the frames stop.
 * temperature2 is the second temperature of the ESC, whatever it measures.
 */

#include <stdint.h>
#include <string.h>

#include <deque>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "build/debug.h"

#include "config/feature.h"

#include "drivers/motor.h"
#include "drivers/serial.h"

#include "flight/mixer.h"

#include "io/serial.h"

#include "pg/esc_sensor.h"
#include "pg/motor.h"

#include "scheduler/scheduler.h"

#include "sensors/esc_sensor.h"

// the storage PG_REGISTER would define
escSensorConfig_t escSensorConfig_System;
escSensorConfig_t escSensorConfig_Copy;
motorConfig_t motorConfig_System;

int32_t debug[DEBUG_VALUE_COUNT];
uint8_t debugMode;
uint8_t debugAxis;

const uint32_t baudRates[] = { 0 };
uint8_t armingFlags;
}

typedef std::vector<uint8_t> frame_t;

// after the boot delay of all protocols
static timeUs_t testTimeUs = 10000000;

static serialPort_t testPort;
static serialPortConfig_t testPortConfig;
static serialReceiveCallbackPtr testCallback;
static std::deque<uint8_t> testRx;
static frame_t testReply;       // sent by the ESC after the next request

extern "C" {
timeUs_t micros(void) { return testTimeUs; }
timeMs_t millis(void) { return testTimeUs / 1000; }

bool featureIsEnabled(const uint32_t mask) { return mask == FEATURE_ESC_SENSOR; }
uint8_t getMotorCount(void) { return 1; }
bool motorIsEnabled(void) { return true; }
bool isMotorProtocolCastlePWM(void) { return false; }
void setTaskEnabled(taskId_e, bool) {}
void getTaskInfo(taskId_e, taskInfo_t *) {}
void rescheduleTask(taskId_e, timeDelta_t) {}
void blackboxLogCustomData(const uint8_t *, size_t) {}

const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) { return &testPortConfig; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr callback, void *, uint32_t, portMode_e, portOptions_e)
{
    testCallback = callback;
    return &testPort;
}
void closeSerialPort(serialPort_t *) {}
serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e) { return NULL; }
uint32_t serialRxBytesWaiting(const serialPort_t *) { return testRx.size(); }
uint8_t serialRead(serialPort_t *)
{
    const uint8_t c = testRx.front();
    testRx.pop_front();
    return c;
}
void serialWriteBuf(serialPort_t *, const uint8_t *data, int count)
{
    // half duplex: the request is received too
    for (int i = 0; i < count; i++) {
        testCallback(data[i], NULL);
    }
    for (uint8_t c : testReply) {
        testCallback(c, NULL);
    }
    testReply.clear();
}
}

static const escSensorData_t *receive(uint8_t protocol, const frame_t &frame)
{
    escSensorConfigMutable()->protocol = protocol;
    escSensorConfigMutable()->halfDuplex = false;
    escSensorConfigMutable()->update_hz = ESC_SENSOR_TASK_FREQ_HZ;
    testRx.clear();

    EXPECT_TRUE(escSensorInit());

    escSensorData_t *data = getEscSensorData(0);
    memset(data, 0, sizeof(*data));
    data->age = ESC_DATA_INVALID;

    escSensorProcess(testTimeUs);

    for (uint8_t c : frame) {
        if (testCallback) {
            testCallback(c, NULL);
        } else {
            testRx.push_back(c);
        }
    }

    escSensorProcess(testTimeUs);

    EXPECT_EQ(0, data->age) << "frame not accepted";
    return data;
}

TEST(EscSensorTest, HobbywingV4CapacitorTemperatureIsNotBec)
{
    const frame_t frame = {
        0x9B, 0, 0, 1,          // sync, counter
        0x01, 0x00, 0x01, 0x00, // throttle, PWM
        0x00, 0x10, 0x00,       // RPM
        0x08, 0x00, 0x00, 0x00, // voltage, current
        0x08, 0x00, 0x09, 0x00, // FET, capacitor temperature (ADC)
    };
    const escSensorData_t *data = receive(ESC_SENSOR_PROTO_HW4, frame);

    EXPECT_GT(data->temperature, 0);
    EXPECT_GT(data->temperature2, 0);
    EXPECT_NE(data->temperature, data->temperature2);
    EXPECT_EQ(0, data->bec_temperature);
}

TEST(EscSensorTest, FlyrotorMotorTemperatureIsNotBec)
{
    frame_t frame = {
        0x73, 0xFF, 0, 15,       // sync, telemetry, length
        0x09, 0xD8, 0x04, 0xB0, // voltage, current
        0x01, 0x5E, 0x04, 0xB0, // capacity, eRPM
        50, 44 + 30, 46 + 30, 61 + 30, // PWM, ESC, MCU, motor temperature
        80, 0, 60,              // BEC voltage, status, throttle
    };
    uint8_t crc = 0;
    for (uint8_t c : frame) {
        crc ^= c;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1;
        }
    }
    frame.push_back(crc);
    frame.push_back(0x65);
    const escSensorData_t *data = receive(ESC_SENSOR_PROTO_FLY, frame);

    EXPECT_EQ(440, data->temperature);
    EXPECT_EQ(610, data->temperature2);
    EXPECT_EQ(0, data->bec_temperature);
}

TEST(EscSensorTest, KontronikBecTemperature)
{
    frame_t frame(36, 0);
    memcpy(frame.data(), "KODL", 4);
    frame[26] = 44;             // FET temperature
    frame[27] = 38;             // BEC temperature
    uint32_t crc = 0xFFFFFFFF;
    for (uint8_t c : frame) {
        crc ^= c;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
        }
    }
    crc = ~crc;
    for (int i = 0; i < 4; i++) {
        frame.push_back(crc >> (8 * i));
    }
    const escSensorData_t *data = receive(ESC_SENSOR_PROTO_KONTRONIK, frame);

    EXPECT_EQ(440, data->temperature);
    EXPECT_EQ(380, data->temperature2);
    EXPECT_EQ(380, data->bec_temperature);
}

TEST(EscSensorTest, OpenYgeBecTemperature)
{
    frame_t frame(32, 0);
    frame[0] = 0xA5;            // sync
    frame[1] = 3;               // version
    frame[3] = 34;              // frame length
    frame[6 + 1] = 44 + 40;     // ESC temperature
    frame[6 + 16] = 38 + 40;    // BEC temperature
    frame[6 + 18] = 50 + 40;    // capacitor temperature
    uint16_t crc = 0;
    for (uint8_t c : frame) {
        crc ^= c << 8;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
    }
    frame.push_back(crc & 0xFF);
    frame.push_back(crc >> 8);
    const escSensorData_t *data = receive(ESC_SENSOR_PROTO_OPENYGE, frame);

    EXPECT_EQ(440, data->temperature);
    EXPECT_EQ(380, data->temperature2);
    EXPECT_EQ(380, data->bec_temperature);
}

// XDFLY, OMPHOBBY and ZTW share one implementation and differ in the sync byte
// of the parameter frames
typedef struct {
    uint8_t protocol;
    uint8_t sync;
    bool halfDuplex;
} xdflyVariant_t;

class XdflyTimeoutTest : public ::testing::TestWithParam<xdflyVariant_t> {
protected:
    virtual void SetUp()
    {
        escSensorConfigMutable()->protocol = GetParam().protocol;
        escSensorConfigMutable()->halfDuplex = GetParam().halfDuplex;
        ASSERT_TRUE(escSensorInit());

        if (GetParam().halfDuplex) {
            testReply = handshakeReply(GetParam().sync);
        }
        run(100);
        ASSERT_TRUE(testReply.empty()) << "no handshake request";
    }

    static void run(int ms)
    {
        for (int i = 0; i < ms; i += 4) {
            testTimeUs += 4000;
            escSensorProcess(testTimeUs);
        }
    }

    static frame_t handshakeReply(uint8_t sync)
    {
        frame_t frame = { sync, 8, 0xCD, 0x00, 0x55, 0x55 };
        uint16_t crc = 0xFFFF;
        for (uint8_t c : frame) {
            crc ^= c;
            for (int i = 0; i < 8; i++) {
                crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
            }
        }
        frame.push_back(crc >> 8);
        frame.push_back(crc & 0xFF);
        return frame;
    }

    static void telemetry(void)
    {
        frame_t frame(32, 0);
        frame[0] = 0xDD;        // sync
        frame[1] = 1;           // version
        frame[2] = 32;          // frame length
        frame[4] = 252;         // voltage
        for (uint8_t c : frame) {
            testCallback(c, NULL);
        }
    }
};

TEST_P(XdflyTimeoutTest, DataAgesWhenTheEscGoesSilent)
{
    const escSensorData_t *data = getEscSensorData(0);

    for (int i = 0; i < 40; i++) {
        telemetry();
        run(100);
        ASSERT_EQ(0, data->age);
        ASSERT_EQ(25200U, data->voltage);
    }

    // a short gap keeps the data valid
    run(2000);
    EXPECT_GT(data->age, 0);
    EXPECT_LE(data->age, ESC_BATTERY_AGE_MAX);

    run(4000);
    EXPECT_GT(data->age, ESC_BATTERY_AGE_MAX);

    // valid again with the next frame
    telemetry();
    run(100);
    EXPECT_EQ(0, data->age);
}

INSTANTIATE_TEST_SUITE_P(EscSensorTest, XdflyTimeoutTest, ::testing::Values(
    xdflyVariant_t { ESC_SENSOR_PROTO_XDFLY, 0xA5, false },
    xdflyVariant_t { ESC_SENSOR_PROTO_XDFLY, 0xA5, true },
    xdflyVariant_t { ESC_SENSOR_PROTO_OMPHOBBY, 0xA4, false },
    xdflyVariant_t { ESC_SENSOR_PROTO_OMPHOBBY, 0xA4, true },
    xdflyVariant_t { ESC_SENSOR_PROTO_ZTW, 0xA3, false },
    xdflyVariant_t { ESC_SENSOR_PROTO_ZTW, 0xA3, true }));
