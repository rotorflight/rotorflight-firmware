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

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/bus_servo.h"
#include "pg/fbus_master.h"

#include "drivers/fbus_master.h"
#include "drivers/sbus_output.h"
#include "drivers/serial.h"
#include "io/serial.h"
#include "rx/frsky_crc.h"

// the storage PG_REGISTER would define (its designated initializer is not C++)
fbusMasterConfig_t fbusMasterConfig_System;
fbusMasterConfig_t fbusMasterConfig_Copy;

uint8_t atomic_BASEPRI;
uint32_t armingFlags;

static timeUs_t testTimeUs = 1000;
timeUs_t micros(void) { return testTimeUs; }

// Finished servo outputs (flight/servos.c), in us
static float channelUs[BUS_SERVO_CHANNELS];

float sbusOutGetServoValue(uint8_t channel) { return channelUs[channel]; }

uint8_t busOutChannelCount(uint8_t setting)
{
    static const uint8_t counts[BUS_OUT_CHANNELS_COUNT] = { 8, 12, 16, 24 };
    return counts[setting];
}

// Sensor data the master passes on
static int sensorFrames;
static uint8_t sensorPhysicalId;
static uint16_t sensorAppId;
static uint32_t sensorData;

void fbusSensorProcessData(uint8_t physicalId, uint16_t appId, uint32_t data)
{
    sensorFrames++;
    sensorPhysicalId = physicalId;
    sensorAppId = appId;
    sensorData = data;
}
void fbusSensorUpdate(timeUs_t) {}
bool fbusSensorIsObservedOnFbus(uint8_t) { return false; }
int8_t fbusSensorFindFbusPhysicalId(uint16_t) { return -1; }
uint8_t fbusSensorCountFbusAppId(uint16_t) { return 0; }

// XACT programming that always has a frame to send while busy
static bool xactBusy;
void fbusXactInit(void) {}
bool fbusXactIsBusy(void) { return xactBusy; }
bool fbusXactProcessQueue(fbusMasterDownlink_t *downlink)
{
    downlink->phyID = 0x05;
    downlink->prim = 0x30;
    return xactBusy;
}
void fbusXactSetServoParam(uint8_t, uint8_t, uint16_t, uint16_t) {}
void fbusXactNotifyResponse(uint8_t, uint8_t) {}

// A serial port on a half-duplex line: what is written comes straight back
static serialPort_t testPort;
static serialPortConfig_t testPortConfig;
static serialReceiveCallbackPtr rxCallback;
static uint8_t written[64];
static uint32_t writtenLength;
static bool echo;

const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) { return &testPortConfig; }

serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr callback,
                             void *, uint32_t, portMode_e, portOptions_e)
{
    rxCallback = callback;
    return &testPort;
}

uint32_t serialTxBytesFree(const serialPort_t *) { return 64; }

void serialWriteBuf(serialPort_t *, const uint8_t *data, int count)
{
    memcpy(written, data, count);
    writtenLength = count;
    // the echo starts before the write returns
    for (int i = 0; echo && i < count; i++) {
        rxCallback(data[i], NULL);
    }
}
}

// The FBUS phy ID byte with its check bits
static uint8_t phyIdWithCheckBits(uint8_t id)
{
    #define BIT_OF(v, n) (((v) >> (n)) & 1)
    id |= (BIT_OF(id, 0) ^ BIT_OF(id, 1) ^ BIT_OF(id, 2)) << 5;
    id |= (BIT_OF(id, 2) ^ BIT_OF(id, 3) ^ BIT_OF(id, 4)) << 6;
    id |= (BIT_OF(id, 0) ^ BIT_OF(id, 2) ^ BIT_OF(id, 4)) << 7;
    #undef BIT_OF
    return id;
}

class FbusMasterTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        testTimeUs = 1000;
        memset(fbusMasterConfigMutable(), 0, sizeof(fbusMasterConfig_t));
        fbusMasterConfigMutable()->frameRate = 500;
        fbusMasterConfigMutable()->telemetryRate = 200;
        fbusMasterConfigMutable()->sensorDiscoveryTimeMs = 5000;
        fbusMasterConfigMutable()->baudFast = 1;
        fbusMasterConfigMutable()->channels = BUS_OUT_CHANNELS_16;
        for (int ch = 0; ch < BUS_SERVO_CHANNELS; ch++) {
            channelUs[ch] = 1500;
        }
        sensorFrames = 0;
        writtenLength = 0;
        echo = false;
        xactBusy = false;
        fbusMasterInit();
    }

    const fbusMasterFrame_t *sent() const
    {
        EXPECT_EQ(sizeof(fbusMasterFrame_t), writtenLength);
        return (const fbusMasterFrame_t *)written;
    }

    // A sensor's answer to a poll, as it arrives on the line
    static void receiveSensorFrame(uint8_t physicalId, uint16_t appId, uint32_t data)
    {
        fbusMasterDownlink_t frame = {};
        frame.length = FBUS_DOWNLINK_PAYLOAD_SIZE;
        frame.phyID = phyIdWithCheckBits(physicalId);
        frame.prim = 0x10;
        frame.appId = appId;
        frame.data[0] = data & 0xFF;
        frame.data[1] = (data >> 8) & 0xFF;
        frame.data[2] = (data >> 16) & 0xFF;
        frame.data[3] = (data >> 24) & 0xFF;
        frame.crc = frskyCheckSum(&frame.phyID, FBUS_DOWNLINK_PAYLOAD_SIZE);

        const uint8_t *bytes = (const uint8_t *)&frame;
        for (unsigned i = 0; i < sizeof(frame); i++) {
            rxCallback(bytes[i], NULL);
        }
    }
};

TEST(FbusMasterChannelTest, AnalogChannelsUseTheBusScale)
{
    EXPECT_EQ(192, fbusMasterConvertChannel(1000, false));
    EXPECT_EQ(992, fbusMasterConvertChannel(1500, false));
    EXPECT_EQ(1792, fbusMasterConvertChannel(2000, false));
    // the whole 11-bit field is 880-2159us, limited there, not wrapped
    EXPECT_EQ(0, fbusMasterConvertChannel(880, false));
    EXPECT_EQ(2046, fbusMasterConvertChannel(2159, false));
    EXPECT_EQ(0, fbusMasterConvertChannel(500, false));
    EXPECT_EQ(2047, fbusMasterConvertChannel(2500, false));
}

TEST(FbusMasterChannelTest, DigitalChannelsAreOnAbove1500)
{
    EXPECT_EQ(0, fbusMasterConvertChannel(1000, true));
    // an unused servo rests at 1500us: off
    EXPECT_EQ(0, fbusMasterConvertChannel(1500, true));
    EXPECT_EQ(1, fbusMasterConvertChannel(1501, true));
    EXPECT_EQ(1, fbusMasterConvertChannel(2000, true));
}

TEST_F(FbusMasterTest, DigitalChannelsAreOffAtRest)
{
    fbusMasterUpdate(testTimeUs);
    EXPECT_EQ(992, sent()->c16.channels.chan15);
    EXPECT_EQ(0, sent()->c16.channels.flags & (BIT(0) | BIT(1)));
}

TEST_F(FbusMasterTest, DigitalChannelsSetTheFlags)
{
    channelUs[16] = 1000;
    channelUs[17] = 1000;
    fbusMasterUpdate(testTimeUs);
    EXPECT_EQ(0, sent()->c16.channels.flags & (BIT(0) | BIT(1)));

    channelUs[16] = 2000;
    fbusMasterUpdate(testTimeUs);
    EXPECT_EQ(BIT(0), sent()->c16.channels.flags & (BIT(0) | BIT(1)));

    channelUs[16] = 1000;
    channelUs[17] = 2000;
    fbusMasterUpdate(testTimeUs);
    EXPECT_EQ(BIT(1), sent()->c16.channels.flags & (BIT(0) | BIT(1)));
}

TEST_F(FbusMasterTest, TwelveChannelsSendTheRestAtCenter)
{
    fbusMasterConfigMutable()->channels = BUS_OUT_CHANNELS_12;
    channelUs[11] = 2000;
    channelUs[12] = 2000;
    channelUs[16] = 2000;
    fbusMasterUpdate(testTimeUs);
    EXPECT_EQ(1792, sent()->c16.channels.chan11);
    EXPECT_EQ(992, sent()->c16.channels.chan12);
    // the digital channels are only used with all 16
    EXPECT_EQ(0, sent()->c16.channels.flags & (BIT(0) | BIT(1)));
}

TEST_F(FbusMasterTest, EightChannelFrame)
{
    fbusMasterConfigMutable()->channels = BUS_OUT_CHANNELS_8;
    channelUs[0] = 1000;
    channelUs[7] = 2000;
    fbusMasterUpdate(testTimeUs);

    ASSERT_EQ(sizeof(fbusMasterControl8_t) + sizeof(fbusMasterDownlink_t), writtenLength);
    const fbusMasterControl8_t *control = (const fbusMasterControl8_t *)written;
    EXPECT_EQ(FBUS_CONTROL8_LENGTH, control->length);
    EXPECT_EQ(FBUS_CONTROL_TYPE, control->type);
    EXPECT_EQ(192, control->channels.chan0);
    EXPECT_EQ(1792, control->channels.chan7);
    EXPECT_EQ(frskyCheckSum((uint8_t *)&control->type, sizeof(*control) - 2), control->crc);

    // the downlink slot follows the shorter control frame
    const fbusMasterDownlink_t *downlink = (const fbusMasterDownlink_t *)(written + sizeof(*control));
    EXPECT_EQ(FBUS_DOWNLINK_PAYLOAD_SIZE, downlink->length);
}

TEST_F(FbusMasterTest, TwentyFourChannelFrame)
{
    fbusMasterConfigMutable()->channels = BUS_OUT_CHANNELS_24;
    channelUs[16] = 1000;
    channelUs[23] = 2000;
    fbusMasterUpdate(testTimeUs);

    ASSERT_EQ(sizeof(fbusMasterControl24_t) + sizeof(fbusMasterDownlink_t), writtenLength);
    const fbusMasterControl24_t *control = (const fbusMasterControl24_t *)written;
    EXPECT_EQ(FBUS_CONTROL24_LENGTH, control->length);
    EXPECT_EQ(FBUS_CONTROL_TYPE, control->type);
    EXPECT_EQ(992, control->channels.chan0);
    // CH17-24 are analog in this frame
    EXPECT_EQ(192, control->channels.chan16);
    EXPECT_EQ(1792, control->channels.chan23);
    EXPECT_EQ(frskyCheckSum((uint8_t *)&control->type, sizeof(*control) - 2), control->crc);
}

TEST_F(FbusMasterTest, EchoOfEachFrameSizeIsSkipped)
{
    const uint8_t settings[] = { BUS_OUT_CHANNELS_8, BUS_OUT_CHANNELS_16, BUS_OUT_CHANNELS_24 };
    for (uint8_t setting : settings) {
        fbusMasterConfigMutable()->channels = setting;
        sensorFrames = 0;
        echo = true;
        fbusMasterUpdate(testTimeUs);
        echo = false;
        receiveSensorFrame(0x0C, 0x6800, 0x12345678);
        EXPECT_EQ(1, sensorFrames) << "setting " << (int)setting;
    }
}

TEST_F(FbusMasterTest, AnalogChannelsAreSent)
{
    channelUs[0] = 1000;
    channelUs[15] = 2000;
    fbusMasterUpdate(testTimeUs);
    EXPECT_EQ(192, sent()->c16.channels.chan0);
    EXPECT_EQ(992, sent()->c16.channels.chan1);
    EXPECT_EQ(1792, sent()->c16.channels.chan15);
}

TEST_F(FbusMasterTest, SensorAnswerIsReceived)
{
    fbusMasterUpdate(testTimeUs);
    // the line was quiet while the frame went out: skip what is left of the echo
    for (unsigned i = 0; i < writtenLength; i++) {
        rxCallback(written[i], NULL);
    }

    receiveSensorFrame(0x0C, 0x6800, 0x12345678);
    EXPECT_EQ(1, sensorFrames);
    EXPECT_EQ(0x0C, sensorPhysicalId);
    EXPECT_EQ(0x6800, sensorAppId);
    EXPECT_EQ(0x12345678u, sensorData);
}

TEST_F(FbusMasterTest, ImmediateEchoIsNotTakenAsSensorData)
{
    // the own frame echoes back before serialWriteBuf() returns
    echo = true;
    fbusMasterUpdate(testTimeUs);
    echo = false;

    // the sensor's answer that follows must be read from its first byte
    receiveSensorFrame(0x0C, 0x6800, 0x12345678);
    EXPECT_EQ(1, sensorFrames);
    EXPECT_EQ(0x0C, sensorPhysicalId);
    EXPECT_EQ(0x12345678u, sensorData);
}

TEST_F(FbusMasterTest, TelemetryIsPolledWhileXactIsBusy)
{
    // a long servo read keeps XACT busy for every frame
    xactBusy = true;
    int xactFrames = 0;
    int polls = 0;

    // 200 ms at the 500 Hz frame rate, telemetry due every 5 ms
    for (int i = 0; i < 100; i++) {
        testTimeUs += 2000;
        fbusMasterUpdate(testTimeUs);
        const uint8_t prim = sent()->downlink.prim;
        if (prim == 0x30) {
            xactFrames++;
        } else if (prim == 0x10) {
            polls++;
        }
    }

    // a due poll gets the slot after an XACT frame; XACT keeps the rest
    EXPECT_GE(polls, 30);
    EXPECT_GE(xactFrames, 60);
    EXPECT_EQ(100, polls + xactFrames);
}

TEST_F(FbusMasterTest, XactHasEverySlotWhileNoPollIsDue)
{
    // the first poll goes out at once
    fbusMasterUpdate(testTimeUs);
    EXPECT_EQ(0x10, sent()->downlink.prim);

    // within the telemetry period every frame is XACT's
    xactBusy = true;
    for (int i = 0; i < 4; i++) {
        testTimeUs += 1000;
        fbusMasterUpdate(testTimeUs);
        EXPECT_EQ(0x30, sent()->downlink.prim);
    }
}
