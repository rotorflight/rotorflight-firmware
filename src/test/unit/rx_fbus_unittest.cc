/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <http://www.gnu.org/licenses/>.
 */

// The F.Bus receiver's frame parser (rx/fbus.c, #311): bytes go in through
// the UART callback with a controlled clock, frames come out of the real
// frameStatus().

#include <stdint.h>
#include <string.h>

#include <vector>

extern "C" {
#include "platform.h"

#include "build/debug.h"

#include "drivers/fbus_sensor.h"
#include "drivers/serial.h"
#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "io/serial.h"

#include "pg/rx.h"

#include "rx/rx.h"
#include "rx/fbus.h"
#include "rx/frsky_crc.h"
#include "rx/sbus_channels.h"

#include "telemetry/smartport.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// FBUS_DEBUG_* slots of debug_mode FBUS (rx/fbus.c)
#define DEBUG_FBUS_POLL_PRIM_COMMON 2
#define DEBUG_FBUS_FRAME_ERRORS 6

#define FRAME_16CH_LENGTH 24
#define DOWNLINK_LENGTH 8
#define CONTROL_TYPE_RC 0xFF
#define FRAME_ID_DATA 0x10
#define FRAME_ID_NULL 0x00

static const uint32_t BAUD_FBUS = 460800;
static const uint32_t BAUD_FPORT2 = 115200;

extern "C" {
    uint8_t debugMode;
    int32_t debug[DEBUG_VALUE_COUNT];
    uint8_t armingFlags;
    rssiSource_e rssiSource;

    static timeUs_t nowUs = 1000;
    timeUs_t micros(void) { return nowUs; }
    timeUs_t microsISR(void) { return nowUs; }

    static serialPort_t testPort;
    static serialPortConfig_t testPortConfig;
    static serialReceiveCallbackPtr rxCallback;
    static uint32_t openedBaud;

    const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)
    {
        UNUSED(function);
        return &testPortConfig;
    }

    serialPort_t *openSerialPort(serialPortIdentifier_e identifier, serialPortFunction_e function,
        serialReceiveCallbackPtr callback, void *callbackData, uint32_t baudrate,
        portMode_e mode, portOptions_e options)
    {
        UNUSED(identifier); UNUSED(function); UNUSED(callbackData);
        UNUSED(mode); UNUSED(options);
        rxCallback = callback;
        openedBaud = baudrate;
        return &testPort;
    }

    // No baud rate to set: the speed search stays where it started.
    static serialPortVTable testVTable;

    void serialSetBaudRate(serialPort_t *port, uint32_t baudRate) { UNUSED(port); UNUSED(baudRate); }
    // What the FC sends back on the line
    static std::vector<uint8_t> written;
    void serialWrite(serialPort_t *port, uint8_t ch) { UNUSED(port); written.push_back(ch); }
    void serialWriteBuf(serialPort_t *port, const uint8_t *data, int count) { UNUSED(port); UNUSED(data); UNUSED(count); }
    bool isSerialTransmitBufferEmpty(const serialPort_t *port) { UNUSED(port); return true; }

    static int rcFrames;

    void sbusChannelsInit(const rxConfig_t *rxConfig, rxRuntimeState_t *rxRuntimeState) { UNUSED(rxConfig); UNUSED(rxRuntimeState); }
    uint8_t sbusChannelsDecode(rxRuntimeState_t *rxRuntimeState, const sbusChannels_t *channels)
    {
        UNUSED(rxRuntimeState); UNUSED(channels);
        rcFrames++;
        return RX_FRAME_COMPLETE;
    }
    uint8_t sbusChannelsDecode8ch(rxRuntimeState_t *rxRuntimeState, const sbusChannels8ch_t *channels)
    {
        UNUSED(rxRuntimeState); UNUSED(channels);
        rcFrames++;
        return RX_FRAME_COMPLETE;
    }
    uint8_t sbusChannelsDecode24ch(rxRuntimeState_t *rxRuntimeState, const sbusChannels24ch_t *channels)
    {
        UNUSED(rxRuntimeState); UNUSED(channels);
        rcFrames++;
        return RX_FRAME_COMPLETE;
    }

    void setRssi(uint16_t value, rssiSource_e source) { UNUSED(value); UNUSED(source); }
    void setRssiDirect(uint16_t value, rssiSource_e source) { UNUSED(value); UNUSED(source); }
    int scaleRange(int x, int srcFrom, int srcTo, int destFrom, int destTo)
    {
        return ((x - srcFrom) * (destTo - destFrom)) / (srcTo - srcFrom) + destFrom;
    }

    bool initSmartPortTelemetryExternal(smartPortWriteFrameFn *fn) { UNUSED(fn); return true; }
    void processSmartPortTelemetry(smartPortPayload_t *payload, volatile bool *hasRequest, const uint32_t *requestTimeout)
    {
        UNUSED(payload); UNUSED(hasRequest); UNUSED(requestTimeout);
    }
    void smartPortWriteFrameSerial(const smartPortPayload_t *payload, struct serialPort_s *port, uint16_t checksum)
    {
        UNUSED(payload); UNUSED(port); UNUSED(checksum);
    }

    bool smartPortMspReplyIsPending(void) { return false; }
    uint32_t smartPortMspReplyChunksSent(void) { return 0; }

    int8_t fbusPhyIdStripCheckBits(uint8_t phyId) { return phyId & 0x1F; }
    void fbusMasterRelayRequest(uint8_t phyId, uint8_t frameId, uint16_t appId, uint32_t data)
    {
        UNUSED(phyId); UNUSED(frameId); UNUSED(appId); UNUSED(data);
    }
}

static rxRuntimeState_t rxState;
static rxConfig_t rxConfigTest;

static std::vector<uint8_t> control16(void)
{
    std::vector<uint8_t> frame = { FRAME_16CH_LENGTH, CONTROL_TYPE_RC };
    for (int i = 0; i < FRAME_16CH_LENGTH; i++) {
        frame.push_back(0x20 + i);
    }
    frame.push_back(frskyCheckSum(frame.data() + 1, frame.size() - 1));
    return frame;
}

static std::vector<uint8_t> downlink(uint8_t phyId, uint8_t frameId)
{
    std::vector<uint8_t> frame = { DOWNLINK_LENGTH, phyId, frameId, 0x00, 0x00, 1, 2, 3, 4 };
    frame.push_back(frskyCheckSum(frame.data() + 1, frame.size() - 1));
    return frame;
}

// Each byte `gapUs` after the one before it
static void feed(const std::vector<uint8_t> &bytes, timeUs_t gapUs)
{
    for (uint8_t byte : bytes) {
        nowUs += gapUs;
        rxCallback(byte, NULL);
    }
}

// A pause on the line, as between two frames
static void idle(timeUs_t us)
{
    nowUs += us;
}

static void drain(void)
{
    for (int i = 0; i < 20; i++) {
        rxState.rcFrameStatusFn(&rxState);
    }
}

// The parser keeps its state between tests (static in fbus.c): a long
// idle and a drain put it back at the start of a frame.
static void start(bool fport2)
{
    memset(&rxState, 0, sizeof(rxState));
    memset(&rxConfigTest, 0, sizeof(rxConfigTest));
    testPort.vTable = &testVTable;
    testVTable.serialSetBaudRate = NULL;    // as SITL: no speed search
    ASSERT_TRUE(fbusRxInit(&rxConfigTest, &rxState, fport2));
    ASSERT_NE(nullptr, rxCallback);
    debugMode = DEBUG_FBUS;
    memset(debug, 0, sizeof(debug));
    idle(10000);
    drain();
    rcFrames = 0;
    written.clear();
}

// After the reply delay: frameStatus asks for processing, processFrame writes the reply
static void reply(void)
{
    idle(600);
    // one buffered frame per call
    for (int i = 0; i < 20; i++) {
        if (rxState.rcFrameStatusFn(&rxState) & RX_FRAME_PROCESSING_REQUIRED) {
            rxState.rcProcessFrameFn(&rxState);
            return;
        }
    }
}

// One byte at 115200 takes 87 us; a receiver with a little slack between
// bytes went past the old 120 us timeout and lost every frame (#311).
TEST(FbusRxTest, SlowBaudToleratesGapsBetweenBytes)
{
    start(true);
    EXPECT_EQ(BAUD_FPORT2, openedBaud);

    idle(5000);
    feed(control16(), 150);
    drain();

    EXPECT_EQ(1, rcFrames);
}

TEST(FbusRxTest, SlowBaudStillEndsAFrameOnALongGap)
{
    start(true);

    std::vector<uint8_t> frame = control16();
    std::vector<uint8_t> head(frame.begin(), frame.begin() + 10);
    std::vector<uint8_t> tail(frame.begin() + 10, frame.end());

    idle(5000);
    feed(head, 90);
    idle(400);  // past three byte times: the frame is over
    feed(tail, 90);
    drain();

    EXPECT_EQ(0, rcFrames);
}

TEST(FbusRxTest, FastBaudKeepsTheShortTimeout)
{
    start(false);
    EXPECT_EQ(BAUD_FBUS, openedBaud);

    idle(5000);
    feed(control16(), 22);
    drain();
    EXPECT_EQ(1, rcFrames);

    // 150 us between bytes is a broken frame at 460800
    std::vector<uint8_t> frame = control16();
    std::vector<uint8_t> head(frame.begin(), frame.begin() + 10);
    std::vector<uint8_t> tail(frame.begin() + 10, frame.end());
    idle(5000);
    feed(head, 22);
    idle(150);
    feed(tail, 22);
    drain();
    EXPECT_EQ(1, rcFrames);
}

TEST(FbusRxTest, DownlinkAfterControlFrame)
{
    start(false);

    idle(5000);
    feed(control16(), 22);
    feed(downlink(FBUS_FC_COMMON_PHYSICAL_ID, FRAME_ID_DATA), 22);
    drain();

    EXPECT_EQ(1, rcFrames);
    EXPECT_EQ(FRAME_ID_DATA, debug[DEBUG_FBUS_POLL_PRIM_COMMON]);
    EXPECT_EQ(0, debug[DEBUG_FBUS_FRAME_ERRORS]);
}

// Some receivers send the downlink frame on its own, with a pause after
// the control frame (#311). It used to be dropped.
TEST(FbusRxTest, StandaloneDownlinkFrame)
{
    start(false);

    idle(5000);
    feed(control16(), 22);
    idle(1000);
    feed(downlink(FBUS_FC_COMMON_PHYSICAL_ID, FRAME_ID_DATA), 22);
    drain();

    EXPECT_EQ(1, rcFrames);
    EXPECT_EQ(FRAME_ID_DATA, debug[DEBUG_FBUS_POLL_PRIM_COMMON]);
    EXPECT_EQ(0, debug[DEBUG_FBUS_FRAME_ERRORS]);
}

TEST(FbusRxTest, BadDownlinkChecksumIsAFrameError)
{
    start(false);

    std::vector<uint8_t> frame = downlink(FBUS_FC_COMMON_PHYSICAL_ID, FRAME_ID_DATA);
    frame.back() ^= 0x55;
    idle(5000);
    feed(frame, 22);
    drain();

    EXPECT_EQ(0, debug[DEBUG_FBUS_POLL_PRIM_COMMON]);
    EXPECT_EQ(1, debug[DEBUG_FBUS_FRAME_ERRORS]);
}

// A stray 0x08 between frames starts a downlink; the pause before the
// next control frame ends it, so the control frame is not lost.
TEST(FbusRxTest, StrayDownlinkLengthDoesNotEatTheNextFrame)
{
    start(false);

    idle(5000);
    feed({ DOWNLINK_LENGTH }, 22);
    idle(1000);
    feed(control16(), 22);
    drain();

    EXPECT_EQ(1, rcFrames);
}

// A null poll gets a null reply, a frame of length 8 like a downlink. On a
// half-duplex line the UART can hear it: that echo must not pass for a new
// poll and get a reply of its own.
TEST(FbusRxTest, EchoOfOurReplyIsNotAPoll)
{
    start(false);

    idle(5000);
    feed(control16(), 22);
    feed(downlink(FBUS_FC_COMMON_PHYSICAL_ID, FRAME_ID_NULL), 22);
    reply();
    ASSERT_EQ(10u, written.size());
    EXPECT_EQ(DOWNLINK_LENGTH, written[0]);

    const std::vector<uint8_t> echo = written;
    written.clear();
    feed(echo, 22);
    reply();
    EXPECT_TRUE(written.empty());

    // A poll on its own after our reply has left the line still gets one
    idle(2000);
    feed(downlink(FBUS_FC_COMMON_PHYSICAL_ID, FRAME_ID_NULL), 22);
    reply();
    EXPECT_EQ(10u, written.size());
}

TEST(FbusRxTest, PollLongAfterTheLastReplyIsAnswered)
{
    start(false);

    idle(5000);
    feed(control16(), 22);
    feed(downlink(FBUS_FC_COMMON_PHYSICAL_ID, FRAME_ID_NULL), 22);
    reply();
    ASSERT_EQ(10u, written.size());

    // More than 2^31 us (~36 minutes) without a reply: no echo window left
    written.clear();
    idle(0x80000000u + 5000);
    feed(downlink(FBUS_FC_COMMON_PHYSICAL_ID, FRAME_ID_NULL), 22);
    reply();
    EXPECT_EQ(10u, written.size());
}
