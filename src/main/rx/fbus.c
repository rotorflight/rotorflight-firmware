/*
 * This file is part of Rotorflight.
 *
 * Rotorflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Rotorflight is distributed in the hope that it
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"

#ifdef USE_SERIALRX_FBUS

#include "build/debug.h"

#include "common/maths.h"
#include "common/utils.h"

#include "drivers/time.h"
#include "drivers/fbus_master.h"
#include "drivers/fbus_sensor.h"

#ifdef MSP_FIRMWARE_UPDATE__WARNING_DEAD_CODE__
#include "fc/firmware_update.h"
#endif

#include "fc/runtime_config.h"

#include "io/serial.h"

#ifdef USE_TELEMETRY
#include "telemetry/telemetry.h"
#include "telemetry/smartport.h"
#include "telemetry/sensors.h"
#endif

#include "rx/frsky_crc.h"
#include "rx/rx.h"
#include "rx/sbus_channels.h"
#include "rx/fbus.h"

#include "pg/fbus_master.h"

#define FBUS_MIN_TELEMETRY_RESPONSE_DELAY_US 500
#define FBUS_MAX_TELEMETRY_RESPONSE_DELAY_US 3000
#define FBUS_OTA_MAX_RESPONSE_TIME_US_DEFAULT 200
#define FBUS_OTA_MIN_RESPONSE_DELAY_US_DEFAULT 50
#define FBUS_MAX_TELEMETRY_AGE_MS 500
#define FBUS_FC_COMMON_ID FBUS_FC_COMMON_PHYSICAL_ID
#define FBUS_FC_MSP_ID FBUS_FC_MSP_PHYSICAL_ID
#define FPORT2_BAUDRATE 115200
#define FBUS_BAUDRATE 460800
// FBUS and F.Port2 are the same protocol at two speeds. The receiver streams
// control frames all the time, so the port switches between the two speeds
// until good frames arrive, then keeps that speed.
#define FBUS_BAUD_HUNT_WINDOW_MS 150    // time on one speed before trying the other
#define FBUS_BAUD_LOCK_FRAMES 3         // good frames needed to keep a speed
#define FBUS_BAUD_RELOCK_MS 1000        // no frames this long while disarmed: search again
#define FBUS_PORT_OPTIONS (SERIAL_STOPBITS_1 | SERIAL_PARITY_NO)
// Gap between two bytes that ends a frame: 120 µs, or three byte times when
// that is longer. At 115200 one byte alone takes 87 µs, so 120 µs left a
// receiver almost no slack between bytes (#311); 460800 keeps 120 µs.
#define FBUS_RX_TIMEOUT 120 // µs
#define FBUS_RX_TIMEOUT_BYTES 3
#define FBUS_BITS_PER_BYTE 10   // start, 8 data, stop
#define FBUS_CONTROL_FRAME_LENGTH_8CH 13
#define FBUS_CONTROL_FRAME_LENGTH_16CH 24
#define FBUS_CONTROL_FRAME_LENGTH_24CH 35
#define FBUS_OTA_DATA_FRAME_LENGTH 32
#define FBUS_DOWNLINK_FRAME_LENGTH 8
#define FBUS_UPLINK_FRAME_LENGTH 8
#define FBUS_TELEMETRY_MAX_CONSECUTIVE_TELEMETRY_FRAMES 2
#define FBUS_OTA_DATA_FRAME_BYTES 32

#define MS2US(ms)   ((ms) * 1000)

// debug_mode FBUS: how the receiver schedules the two IDs the FC answers on.
// MSP replies go out one 6-byte chunk per poll, so the poll intervals of
// 0x1B and 0x0D bound the MSP throughput a radio can see.
enum {
    DEBUG_FBUS_POLL_INTERVAL_COMMON = 0,    // us between downlink polls of the common ID (0x1B)
    DEBUG_FBUS_POLL_INTERVAL_MSP,           // us between downlink polls of the MSP ID (0x0D)
    DEBUG_FBUS_POLL_PRIM_COMMON,            // frame ID of the last poll of 0x1B (0x00 null, 0x10 data)
    DEBUG_FBUS_POLL_PRIM_MSP,               // frame ID of the last poll of 0x0D (0x30 carries a request)
    DEBUG_FBUS_MSP_REQUESTS,                // MSP request chunks received
    DEBUG_FBUS_MSP_REPLIES,                 // MSP reply chunks sent
    DEBUG_FBUS_FRAME_ERRORS,                // frames dropped by the checksum or type checks
    DEBUG_FBUS_RESPONSE_DELAY,              // us from the end of the downlink frame to our uplink
};

enum {
    DEBUG_FBUS_NO_ERROR = 0,
    DEBUG_FBUS_ERROR_TIMEOUT,
    DEBUG_FBUS_ERROR_OVERSIZE,
    DEBUG_FBUS_ERROR_SIZE,
    DEBUG_FBUS_ERROR_CHECKSUM,
    DEBUG_FBUS_ERROR_PHYID_CRC,
    DEBUG_FBUS_ERROR_TYPE,
    DEBUG_FBUS_ERROR_TYPE_SIZE,
    DEBUG_FBUS_ERROR_OTA_BAD_ADDRESS,
};

typedef enum {
    CFT_RC = 0xFF,
    CFT_OTA_START = 0xF0,
    CFT_OTA_DATA = 0xF1,
    CFT_OTA_STOP = 0xF2
} fbus_control_frame_type_e;

typedef enum {
    FT_CONTROL,
    FT_DOWNLINK
} frame_type_e;

typedef enum {
    FS_CONTROL_FRAME_START,
    FS_CONTROL_FRAME_TYPE,
    FS_CONTROL_FRAME_DATA,
    FS_DOWNLINK_FRAME_START,
    FS_DOWNLINK_FRAME_DATA
} frame_state_e;

enum {
    FBUS_FRAME_ID_NULL = 0x00,
    FBUS_FRAME_ID_DATA = 0x10,
    FBUS_FRAME_ID_WORK = 0x20,
    FBUS_FRAME_ID_IDLE = 0x21,
    FBUS_FRAME_ID_READ = 0x30,
    FBUS_FRAME_ID_WRITE = 0x31,
    FBUS_FRAME_ID_RESPONSE = 0x32,
    FBUS_FRAME_ID_OTA_START = 0xF0,
    FBUS_FRAME_ID_OTA_DATA = 0xF1,
    FBUS_FRAME_ID_OTA_STOP = 0xF2
};

typedef struct {
    union {
        sbusChannels8ch_t channels_8ch;
        sbusChannels_t channels_16ch;
        sbusChannels24ch_t channels_24ch;
    };
    uint8_t rssi;
} rcData_t;

typedef struct {
    uint8_t phyID;
    /*uint8_t phyID : 5;*/
    /*uint8_t phyXOR : 3;*/
    smartPortPayload_t telemetryData;
} fbusDownlinkData_t;

typedef struct {
    uint8_t type;
    union {
        rcData_t rc;
        uint8_t ota[FBUS_OTA_DATA_FRAME_BYTES];
    };
} fbusControlFrame_t;

typedef struct {
    uint8_t type;
    uint8_t length;
    union {
        fbusControlFrame_t control;
        fbusDownlinkData_t downlink;
    };
} fbusFrame_t;

// RX frames ring buffer
#define NUM_RX_BUFFERS 15

typedef struct fbusBuffer_s {
    uint8_t data[sizeof(fbusFrame_t)+1]; // +1 for CRC
    uint8_t length;
    timeUs_t arrivalUs;                  // end of a downlink frame, for debug_mode FBUS
} fbusBuffer_t;

typedef struct {
    uint32_t size;
    uint8_t  crc;
} firmwareUpdateHeader_t;

static volatile fbusBuffer_t rxBuffer[NUM_RX_BUFFERS];
static volatile uint8_t rxBufferWriteIndex = 0;
static volatile uint8_t rxBufferReadIndex = 0;

static serialPort_t *fbusPort;

static uint32_t fbusBaudRate;
static volatile timeDelta_t fbusRxTimeoutUs = FBUS_RX_TIMEOUT;

// Our own uplink frame (length byte 8, like a downlink) is on the wire for its
// bytes plus the end-of-frame gap after the write. On a half-duplex line the
// UART may hear it: a standalone downlink is not taken in that window, so an
// echo of our reply can not pass for a new poll.
#define FBUS_UPLINK_FRAME_BYTES (FBUS_UPLINK_FRAME_LENGTH + 2)    // length, payload, checksum
static volatile timeUs_t uplinkWrittenUs = 0;
static volatile timeDelta_t uplinkEchoWindowUs = 0;

static void fbusSetBaudRate(uint32_t baudRate)
{
    fbusBaudRate = baudRate;
    const timeDelta_t bytesUs = FBUS_RX_TIMEOUT_BYTES * FBUS_BITS_PER_BYTE * 1000000 / baudRate;
    fbusRxTimeoutUs = MAX(FBUS_RX_TIMEOUT, bytesUs);
    uplinkEchoWindowUs = FBUS_UPLINK_FRAME_BYTES * FBUS_BITS_PER_BYTE * 1000000 / baudRate + fbusRxTimeoutUs;
}

static bool inUplinkEchoWindow(timeUs_t currentTimeUs)
{
    // Unsigned elapsed time: cmpTimeUs() turns negative after ~35 minutes without an uplink,
    // which would hold the window open for good
    return uplinkWrittenUs && (timeUs_t)(currentTimeUs - uplinkWrittenUs) <= (timeUs_t)uplinkEchoWindowUs;
}
static bool fbusBaudLocked;
static uint8_t fbusBaudGoodFrames;
static timeUs_t fbusBaudLastEventUs;    // last speed switch or last good frame

#ifdef USE_TELEMETRY_SMARTPORT
static smartPortPayload_t *mspPayload = NULL;
static bool telemetryEnabled = false;
static volatile timeUs_t lastTelemetryFrameReceivedUs;
static volatile bool clearToSend = false;
static volatile bool sendNullFrame = false;
static uint8_t downlinkPhyID;
static const smartPortPayload_t emptySmartPortFrame = { .frameId = 0, .valueId = 0, .data = 0 };
static smartPortPayload_t *otaResponsePayload = NULL;
static bool otaMode = false;
static bool otaDataNeedsProcessing = false;
static uint16_t otaMinResponseDelay = FBUS_OTA_MIN_RESPONSE_DELAY_US_DEFAULT;
static uint16_t otaMaxResponseTime = FBUS_OTA_MAX_RESPONSE_TIME_US_DEFAULT;
static uint32_t otaDataAddress;
static uint8_t otaDataBuffer[FBUS_OTA_DATA_FRAME_BYTES];
static timeUs_t otaFrameEndTimestamp = 0;
static bool firmwareUpdateError = false;

#ifdef MSP_FIRMWARE_UPDATE__WARNING_DEAD_CODE__
static uint8_t firmwareUpdateCRC;
static timeUs_t readyToUpdateFirmwareTimestamp = 0;
#endif
#endif

static volatile uint16_t frameErrors = 0;

static void reportFrameError(uint8_t errorReason)
{
    UNUSED(errorReason);
    frameErrors++;
    DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_FRAME_ERRORS, frameErrors);
}

static void clearWriteBuffer(void)
{
    rxBuffer[rxBufferWriteIndex].length = 0;
}

static bool nextWriteBuffer(void)
{
    const uint8_t nextWriteIndex = (rxBufferWriteIndex + 1) % NUM_RX_BUFFERS;

    if (nextWriteIndex != rxBufferReadIndex) {
        rxBufferWriteIndex = nextWriteIndex;
        clearWriteBuffer();
        return true;
    } else {
        clearWriteBuffer();
        return false;
    }
}

static uint8_t writeBuffer(uint8_t byte)
{
    volatile uint8_t * const buffer = rxBuffer[rxBufferWriteIndex].data;
    volatile uint8_t * const buflen = &rxBuffer[rxBufferWriteIndex].length;

    buffer[*buflen] = byte;
    *buflen += 1;

    return *buflen;
}

// UART RX ISR
static void fbusDataReceive(uint16_t byte, void *callback_data)
{
    UNUSED(callback_data);

    static volatile frame_state_e state = FS_CONTROL_FRAME_START;
    static volatile timeUs_t lastRxByteTimestamp = 0;
    static unsigned controlFrameSize;

    const timeUs_t currentTimeUs = micros();
    const timeUs_t timeSincePreviousRxByte = lastRxByteTimestamp ? currentTimeUs - lastRxByteTimestamp : 0;

    lastRxByteTimestamp = currentTimeUs;
#if defined(USE_TELEMETRY_SMARTPORT)
    clearToSend = false;
#endif

    if ((state != FS_CONTROL_FRAME_START) && (timeSincePreviousRxByte > (timeUs_t)fbusRxTimeoutUs)) {
        state = FS_CONTROL_FRAME_START;
    }

    switch (state) {
        case FS_CONTROL_FRAME_START:
            if ((byte == FBUS_CONTROL_FRAME_LENGTH_8CH) ||
                (byte == FBUS_CONTROL_FRAME_LENGTH_16CH) ||
                (byte == FBUS_CONTROL_FRAME_LENGTH_24CH) ||
                (byte == FBUS_OTA_DATA_FRAME_LENGTH)) {
                clearWriteBuffer();
                writeBuffer(FT_CONTROL);
                writeBuffer(byte);
                controlFrameSize = byte + 4;
                state = FS_CONTROL_FRAME_TYPE;
            } else if (byte == FBUS_DOWNLINK_FRAME_LENGTH && !inUplinkEchoWindow(currentTimeUs)) {
                // A downlink frame on its own, not right after a control
                // frame: some receivers send them so (#311). The length is
                // none of the control frames', and the checksum still has
                // to pass. Not while our own uplink may echo back.
                clearWriteBuffer();
                writeBuffer(FT_DOWNLINK);
                writeBuffer(byte);
                state = FS_DOWNLINK_FRAME_DATA;
            }
            break;

        case FS_CONTROL_FRAME_TYPE:
            if ((byte == CFT_RC) || ((byte >= CFT_OTA_START) && (byte <= CFT_OTA_STOP))) {
                unsigned controlFrameType = byte;
                writeBuffer(controlFrameType);
                state = FS_CONTROL_FRAME_DATA;
            } else {
                state = FS_CONTROL_FRAME_START;
            }
            break;

        case FS_CONTROL_FRAME_DATA:
            if (writeBuffer(byte) >= controlFrameSize) {
                nextWriteBuffer();
                state = FS_DOWNLINK_FRAME_START;
            }
            break;

        case FS_DOWNLINK_FRAME_START:
            if (byte == FBUS_DOWNLINK_FRAME_LENGTH) {
                writeBuffer(FT_DOWNLINK);
                writeBuffer(byte);
                state = FS_DOWNLINK_FRAME_DATA;
            } else {
                state = FS_CONTROL_FRAME_START;
            }
            break;

        case FS_DOWNLINK_FRAME_DATA:
            if (writeBuffer(byte) >= (FBUS_DOWNLINK_FRAME_LENGTH + 3)) {
#if defined(USE_TELEMETRY_SMARTPORT)
                fbusFrame_t *frame = (fbusFrame_t *)rxBuffer[rxBufferWriteIndex].data;
                if ((frame->control.type >= FBUS_FRAME_ID_OTA_START) && (frame->control.type <= FBUS_FRAME_ID_OTA_STOP)) {
                    otaFrameEndTimestamp = currentTimeUs;
                }
                lastTelemetryFrameReceivedUs = currentTimeUs;
                rxBuffer[rxBufferWriteIndex].arrivalUs = currentTimeUs;
#endif
                nextWriteBuffer();
                state = FS_CONTROL_FRAME_START;
            }
            break;

        default:
            state = FS_CONTROL_FRAME_START;
            break;
    }
}

#if defined(USE_TELEMETRY_SMARTPORT)
static void writeUplinkFramePhyID(uint8_t phyID, const smartPortPayload_t *payload)
{
    uplinkWrittenUs = micros();
    serialWrite(fbusPort, FBUS_UPLINK_FRAME_LENGTH);
    serialWrite(fbusPort, phyID);

    uint16_t checksum = 0;
    frskyCheckSumStep(&checksum, phyID);

    uint8_t *data = (uint8_t *)payload;
    for (unsigned i = 0; i < sizeof(smartPortPayload_t); ++i, ++data) {
        serialWrite(fbusPort, *data);
        frskyCheckSumStep(&checksum, *data);
    }

    frskyCheckSumFini(&checksum);
    serialWrite(fbusPort, checksum);
}

static void writeUplinkFrame(const smartPortPayload_t *payload)
{
    writeUplinkFramePhyID(FBUS_FC_COMMON_ID, payload);
}

#ifdef USE_FBUS_MASTER
static uint8_t fbusPhyIdWithCheckBits(uint8_t phyID)
{
    uint8_t checkedPhyID = phyID;
    checkedPhyID |= (fbusGetBit(checkedPhyID, 0) ^ fbusGetBit(checkedPhyID, 1) ^ fbusGetBit(checkedPhyID, 2)) << 5;
    checkedPhyID |= (fbusGetBit(checkedPhyID, 2) ^ fbusGetBit(checkedPhyID, 3) ^ fbusGetBit(checkedPhyID, 4)) << 6;
    checkedPhyID |= (fbusGetBit(checkedPhyID, 0) ^ fbusGetBit(checkedPhyID, 2) ^ fbusGetBit(checkedPhyID, 4)) << 7;
    return checkedPhyID;
}

// The bare 5-bit ID of a physical ID byte, or -1 if its check bits are wrong
static int8_t fbusPhyIdStripCheckBits(uint8_t phyID)
{
    const uint8_t id = phyID & 0x1F;
    return (fbusPhyIdWithCheckBits(id) == phyID) ? id : -1;
}
#endif
#endif

static void fbusBaudGoodFrame(timeUs_t currentTimeUs)
{
    fbusBaudLastEventUs = currentTimeUs;
    if (!fbusBaudLocked && ++fbusBaudGoodFrames >= FBUS_BAUD_LOCK_FRAMES) {
        fbusBaudLocked = true;
    }
}

static void fbusBaudService(timeUs_t currentTimeUs)
{
    // SITL's TCP port has no baud rate
    if (!fbusPort->vTable->serialSetBaudRate) {
        fbusBaudLocked = true;
        return;
    }

    const timeDelta_t idleUs = cmpTimeUs(currentTimeUs, fbusBaudLastEventUs);
    if (fbusBaudLocked) {
        // A lost link while armed is the radio, not a changed receiver setting
        if (ARMING_FLAG(ARMED) || idleUs < MS2US(FBUS_BAUD_RELOCK_MS)) {
            return;
        }
        fbusBaudLocked = false;
    } else if (idleUs < MS2US(FBUS_BAUD_HUNT_WINDOW_MS)) {
        return;
    }

    fbusSetBaudRate((fbusBaudRate == FBUS_BAUDRATE) ? FPORT2_BAUDRATE : FBUS_BAUDRATE);
    serialSetBaudRate(fbusPort, fbusBaudRate);
    fbusBaudGoodFrames = 0;
    fbusBaudLastEventUs = currentTimeUs;
}

static uint8_t frameStatus(rxRuntimeState_t *rxRuntimeConfig)
{
#ifdef USE_TELEMETRY_SMARTPORT
    static smartPortPayload_t payloadBuffer;
    static bool hasTelemetryRequest = false;
    static uint32_t otaPrevDataAddress;
    static bool otaJustStarted = false;
    static bool otaGotData = false;
#endif
    static timeUs_t frameReceivedTimestamp = 0;

    uint8_t result = RX_FRAME_PENDING;
    timeUs_t currentTimeUs = micros();

    if (rxBufferReadIndex != rxBufferWriteIndex) {
        volatile uint8_t *buffer = rxBuffer[rxBufferReadIndex].data;
        uint8_t buflen = rxBuffer[rxBufferReadIndex].length;
        fbusFrame_t *frame = (fbusFrame_t *)buffer;

        if (!frskyCheckSumIsGood((uint8_t *)buffer + 2, buflen - 2)) {  // Skip buffer type and len.
            reportFrameError(DEBUG_FBUS_ERROR_CHECKSUM);
        } else {
            switch (frame->type) {
                case FT_CONTROL:
                    switch (frame->control.type) {
                        case CFT_RC:
                            switch (frame->length) {
                                case FBUS_CONTROL_FRAME_LENGTH_8CH:
                                    result = sbusChannelsDecode8ch(rxRuntimeConfig, &frame->control.rc.channels_8ch);
                                    break;
                                case FBUS_CONTROL_FRAME_LENGTH_16CH:
                                    result = sbusChannelsDecode(rxRuntimeConfig, &frame->control.rc.channels_16ch);
                                    break;
                                case FBUS_CONTROL_FRAME_LENGTH_24CH:
                                    result = sbusChannelsDecode24ch(rxRuntimeConfig, &frame->control.rc.channels_24ch);
                                    break;
                                default:
                                    result = RX_FRAME_DROPPED;
                            }
                            setRssi(scaleRange(frame->control.rc.rssi, 0, 100, 0, RSSI_MAX_VALUE), RSSI_SOURCE_RX_PROTOCOL);
                            frameReceivedTimestamp = currentTimeUs;
                            fbusBaudGoodFrame(currentTimeUs);
#if defined(USE_TELEMETRY_SMARTPORT)
                            otaMode = false;
#endif
                            break;

#if defined(USE_TELEMETRY_SMARTPORT)
                        case CFT_OTA_START: {
                            uint8_t otaMinResponseDelayByte = frame->control.ota[0];
                            if ((otaMinResponseDelayByte > 0) && (otaMinResponseDelayByte <= 4)) {
                                otaMinResponseDelay = otaMinResponseDelayByte * 100;
                            } else {
                                otaMinResponseDelay = FBUS_OTA_MIN_RESPONSE_DELAY_US_DEFAULT;
                            }

                            uint8_t otaMaxResponseTimeByte = frame->control.ota[1];
                            if (otaMaxResponseTimeByte > 0) {
                                otaMaxResponseTime = otaMaxResponseTimeByte * 100;
                            } else {
                                otaMaxResponseTime = FBUS_OTA_MAX_RESPONSE_TIME_US_DEFAULT;
                            }

                            otaMode = true;
                            break;
                        }

                        case CFT_OTA_DATA:
                            if (otaMode) {
                                memcpy(otaDataBuffer, frame->control.ota, sizeof(otaDataBuffer));
                                otaGotData = true;
                            } else {
                                reportFrameError(DEBUG_FBUS_ERROR_TYPE);
                            }
                            break;

                        case CFT_OTA_STOP:
                            if (!otaMode) {
                                reportFrameError(DEBUG_FBUS_ERROR_TYPE);
                            }
                            break;
#endif
                        default:
                            reportFrameError(DEBUG_FBUS_ERROR_TYPE);
                            break;
                    }
                    break;

                case FT_DOWNLINK:
#if defined(USE_TELEMETRY_SMARTPORT)
                    if (!telemetryEnabled) {
                        break;
                    }

                    downlinkPhyID = frame->downlink.phyID;
                    uint8_t frameId = frame->downlink.telemetryData.frameId;

                    // Poll intervals from the time each frame arrived, not the time it
                    // was drained: frames queued behind each other would otherwise
                    // report one long interval and then short ones. No interval for
                    // the first poll of an ID, which has nothing to measure from.
                    const timeUs_t arrivalUs = rxBuffer[rxBufferReadIndex].arrivalUs;
                    if (downlinkPhyID == FBUS_FC_COMMON_ID) {
                        static timeUs_t lastCommonPollUs = 0;
                        if (lastCommonPollUs) {
                            DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_POLL_INTERVAL_COMMON, cmpTimeUs(arrivalUs, lastCommonPollUs));
                        }
                        DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_POLL_PRIM_COMMON, frameId);
                        lastCommonPollUs = arrivalUs;
                    } else if (downlinkPhyID == FBUS_FC_MSP_ID) {
                        static timeUs_t lastMspPollUs = 0;
                        if (lastMspPollUs) {
                            DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_POLL_INTERVAL_MSP, cmpTimeUs(arrivalUs, lastMspPollUs));
                        }
                        DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_POLL_PRIM_MSP, frameId);
                        lastMspPollUs = arrivalUs;
                    }

                    switch (frameId) {
                        case FBUS_FRAME_ID_NULL:
                            hasTelemetryRequest = true;
                            sendNullFrame = true;
                            break;

                        case FBUS_FRAME_ID_DATA:
                            hasTelemetryRequest = true;
                            break;

                        case FBUS_FRAME_ID_OTA_START:
                        case FBUS_FRAME_ID_OTA_DATA:
                        case FBUS_FRAME_ID_OTA_STOP:
                            switch (frameId) {
                                case FBUS_FRAME_ID_OTA_START:
                                    if (otaMode) {
                                        otaJustStarted = true;
                                        otaPrevDataAddress = 0;
                                        hasTelemetryRequest = true;
                                        otaDataNeedsProcessing = false;
                                        firmwareUpdateError = false;
                                    } else {
                                        reportFrameError(DEBUG_FBUS_ERROR_TYPE);
                                    }
                                    break;

                                case FBUS_FRAME_ID_OTA_DATA:
                                    if (otaMode) {
                                        otaDataAddress = frame->downlink.telemetryData.data;
                                        if (otaGotData && (otaDataAddress == (otaJustStarted ? 0 : otaPrevDataAddress + FBUS_OTA_DATA_FRAME_BYTES))) { // check that we got a control frame with data and check address
                                            otaPrevDataAddress = otaDataAddress;
                                            otaGotData = false;
                                            otaDataNeedsProcessing = true;
                                        }
                                        hasTelemetryRequest = true;
                                        otaJustStarted = false;
                                    } else {
                                        reportFrameError(DEBUG_FBUS_ERROR_TYPE);
                                    }
                                    break;

                                case FBUS_FRAME_ID_OTA_STOP:
                                    if (otaMode) {
                                        hasTelemetryRequest = true;
                                    } else {
                                        reportFrameError(DEBUG_FBUS_ERROR_TYPE);
                                    }
                                    break;
                            }
                            if (hasTelemetryRequest) {
                                memcpy(&payloadBuffer, &frame->downlink.telemetryData, sizeof(payloadBuffer));
                                otaResponsePayload = &payloadBuffer;
                            }
                            break;

                        default:
                            if ((frameId == FBUS_FRAME_ID_READ) && (downlinkPhyID == FBUS_FC_MSP_ID)) {
                                static uint32_t mspRequestChunks = 0;
                                memcpy(&payloadBuffer, &frame->downlink.telemetryData, sizeof(payloadBuffer));
                                mspPayload = &payloadBuffer;
                                hasTelemetryRequest = true;
                                DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_MSP_REQUESTS, ++mspRequestChunks);
#if defined(USE_FBUS_MASTER)
                            } else if (frameId == FBUS_FRAME_ID_READ || frameId == FBUS_FRAME_ID_WRITE ||
                                       frameId == FBUS_FRAME_ID_WORK || frameId == FBUS_FRAME_ID_IDLE) {
                                // for a device on the FBUS master line: Ethos Device config
                                // (sent to 0x1B) or a request sent to the device's own ID
                                const int8_t phyId = fbusPhyIdStripCheckBits(downlinkPhyID);
                                if (phyId >= 0) {
                                    fbusMasterRelayRequest(phyId, frameId, frame->downlink.telemetryData.valueId,
                                                           frame->downlink.telemetryData.data);
                                }
#endif
                            } else if (downlinkPhyID != FBUS_FC_COMMON_ID) {
#if defined(USE_SMARTPORT_MASTER__WARNING_DEAD_CODE__)
                                int8_t smartportPhyID = smartportMasterStripPhyIDCheckBits(downlinkPhyID);
                                if (smartportPhyID != -1) {
                                    smartportMasterForward(smartportPhyID, &frame->downlink.telemetryData);
                                    hasTelemetryRequest = true;
                                }
#endif
                            }
                            break;

                    }
#endif
                    break;

                default:
                    reportFrameError(DEBUG_FBUS_ERROR_TYPE);
                    break;

            }
        }

        rxBufferReadIndex = (rxBufferReadIndex + 1) % NUM_RX_BUFFERS;
    }

    fbusBaudService(currentTimeUs);

#if defined(USE_TELEMETRY_SMARTPORT)
    // No replies until the speed is known, so the bus never sees our replies at the wrong speed
    if (!fbusBaudLocked) {
        hasTelemetryRequest = false;
        mspPayload = NULL;
        otaResponsePayload = NULL;
    } else if (((mspPayload || hasTelemetryRequest) && cmpTimeUs(currentTimeUs, lastTelemetryFrameReceivedUs) >= FBUS_MIN_TELEMETRY_RESPONSE_DELAY_US)
           || (otaResponsePayload && cmpTimeUs(currentTimeUs, lastTelemetryFrameReceivedUs) >= otaMinResponseDelay)) {
        hasTelemetryRequest = false;
        clearToSend = true;
        result |= RX_FRAME_PROCESSING_REQUIRED;
    }
#endif

    if (frameReceivedTimestamp && (cmpTimeUs(currentTimeUs, frameReceivedTimestamp) > MS2US(FBUS_MAX_TELEMETRY_AGE_MS))) {
        setRssiDirect(0, RSSI_SOURCE_RX_PROTOCOL);
        frameReceivedTimestamp = 0;
    }

#ifdef MSP_FIRMWARE_UPDATE__WARNING_DEAD_CODE__
    if (readyToUpdateFirmwareTimestamp && (cmpTimeUs(currentTimeUs, readyToUpdateFirmwareTimestamp) > 2000000)) {
        readyToUpdateFirmwareTimestamp = 0;
        firmwareUpdateExec(firmwareUpdateCRC);
    }
#endif

    return result;
}

static bool processFrame(const rxRuntimeState_t *rxRuntimeConfig)
{
    UNUSED(rxRuntimeConfig);

#if defined(USE_TELEMETRY_SMARTPORT)
    timeUs_t currentTimeUs = micros();

    if (cmpTimeUs(currentTimeUs, lastTelemetryFrameReceivedUs) > FBUS_MAX_TELEMETRY_RESPONSE_DELAY_US) {
       clearToSend = false;
    }

    if (clearToSend) {
        if (otaResponsePayload) {
            switch (otaResponsePayload->frameId) {
                case FBUS_FRAME_ID_OTA_DATA: {
                    if (otaDataNeedsProcessing && !firmwareUpdateError) { // We have got fresh data
#ifdef MSP_FIRMWARE_UPDATE__WARNING_DEAD_CODE__
                        static uint32_t firmwareUpdateSize;
                        uint32_t receivedSize = otaDataAddress - FBUS_OTA_DATA_FRAME_BYTES;
                        if (otaDataAddress == 0) {
                            static firmwareUpdateHeader_t *header = (firmwareUpdateHeader_t *)otaDataBuffer;
                            firmwareUpdateSize = header->size;
                            firmwareUpdateCRC = header->crc;
                            firmwareUpdateError = !firmwareUpdatePrepare(firmwareUpdateSize);
                        } else if (receivedSize < firmwareUpdateSize) {
                            uint8_t firmwareDataSize = MIN((uint8_t)FBUS_OTA_DATA_FRAME_BYTES, firmwareUpdateSize - receivedSize);
                            firmwareUpdateError = !firmwareUpdateStore(otaDataBuffer, firmwareDataSize);
                        }
#else
                        firmwareUpdateError = true;
#endif
                    }
                    otaDataNeedsProcessing = false;
                    break;
                }

                case FBUS_FRAME_ID_OTA_STOP:
                    otaMode = false;
#ifdef MSP_FIRMWARE_UPDATE__WARNING_DEAD_CODE__
                    readyToUpdateFirmwareTimestamp = currentTimeUs;
#endif
                    break;
            }

            timeDelta_t otaResponseTime = cmpTimeUs(micros(), otaFrameEndTimestamp);
            if (!firmwareUpdateError && (otaResponseTime <= otaMaxResponseTime)) { // We can answer in time (firmwareUpdateStore can take time because it might need to erase flash)
                writeUplinkFramePhyID(downlinkPhyID, otaResponsePayload);
            }

            otaResponsePayload = NULL;
            clearToSend = false;

        } else {
            // Check if we should forward sensor data from FBUS master using telemetry framework
            // This uses the generic sensor IDs and maps them to physical IDs
            bool forwardedSensor = false;

#if defined(USE_FBUS_MASTER)
            // A device's answer to a request from the radio goes first, under the ID
            // the request was sent to (0x1B for Ethos Device config)
            if (!sendNullFrame) {
                const int8_t phyId = fbusPhyIdStripCheckBits(downlinkPhyID);
                uint8_t prim;
                uint16_t appId;
                uint32_t data;
                if (phyId >= 0 && fbusMasterRelayGetAnswer(phyId, &prim, &appId, &data)) {
                    const smartPortPayload_t answer = { .frameId = prim, .valueId = appId, .data = data };
                    writeUplinkFramePhyID(downlinkPhyID, &answer);
                    forwardedSensor = true;
                    clearToSend = false;
                }
            }
#endif

#if defined(USE_FBUS_MASTER) && defined(USE_TELEMETRY)
            // A forwarded sensor answers when the receiver polls its own ID: with its next
            // value, or an empty data frame when nothing new has come in, while the sensor is
            // sending. Never in another device's slot (it could be on the receiver's bus), not
            // for a null poll, and never for the FC's own IDs, which keep their telemetry and
            // MSP replies whatever a forwarded slot is set to.
            if (!forwardedSensor && !sendNullFrame &&
                downlinkPhyID != FBUS_FC_COMMON_ID && downlinkPhyID != FBUS_FC_MSP_ID) {
                const int8_t phyId = fbusPhyIdStripCheckBits(downlinkPhyID);
                for (sensor_id_e sensorId = TELEM_FBUS_SENSOR_1; phyId >= 0 && sensorId <= TELEM_FBUS_SENSOR_8; sensorId++) {
                    if (!telemetrySensorActive(sensorId) || telemetryGetFbusSensorPhysicalId(sensorId) != phyId) {
                        continue;
                    }

                    fbusSensorFrame_t sensorFrame;
                    if (fbusSensorGetForwardedFrame(phyId, &sensorFrame)) {
                        const smartPortPayload_t forwardPayload = {
                            .frameId = FBUS_FRAME_ID_DATA,
                            .valueId = sensorFrame.valid ? sensorFrame.appId : 0,
                            .data = sensorFrame.valid ? sensorFrame.data : 0,
                        };
                        writeUplinkFramePhyID(downlinkPhyID, &forwardPayload);
                        forwardedSensor = true;
                        clearToSend = false;
                    }
                    break;
                }
            }
#endif
            
            // If no forwarded sensor, handle FC telemetry or other sensors
            if (!forwardedSensor) {
                if ((downlinkPhyID == FBUS_FC_COMMON_ID) || (downlinkPhyID == FBUS_FC_MSP_ID)) {
                    // An MSP reply goes out one chunk per poll, so a data poll of the
                    // MSP ID (0x0D) carries the next chunk too, not only a poll that
                    // brought a request. Replies are written under the common ID
                    // (0x1B) whichever ID was polled, which is what the radio
                    // listens for. Sensor data stays on 0x1B. Measured on an X20S:
                    // an 81-byte reply takes 0.39 s instead of 0.48 s.
                    if ((downlinkPhyID == FBUS_FC_MSP_ID) && !mspPayload && !smartPortMspReplyIsPending()) {
                        // Send null frame
                    } else if (!sendNullFrame) {
                        DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_RESPONSE_DELAY, cmpTimeUs(micros(), lastTelemetryFrameReceivedUs));
                        processSmartPortTelemetry(mspPayload, &clearToSend, NULL);
                        DEBUG_SET(DEBUG_FBUS, DEBUG_FBUS_MSP_REPLIES, smartPortMspReplyChunksSent());
                        mspPayload = NULL;
                    }
                } else {
#if defined(USE_SMARTPORT_MASTER__WARNING_DEAD_CODE__)
            int8_t smartportPhyID = smartportMasterStripPhyIDCheckBits(downlinkPhyID);

            if (smartportPhyID != -1) {
                if (sendNullFrame) {
                    if (!smartportMasterPhyIDIsActive(smartportPhyID)) { // send null frame only if the sensor is active
                        clearToSend = false;
                    }
                } else {
                    smartPortPayload_t forwardPayload;
                    if (smartportMasterNextForwardResponse(smartportPhyID, &forwardPayload) || smartportMasterGetSensorPayload(smartportPhyID, &forwardPayload)) {
                        writeUplinkFramePhyID(downlinkPhyID, &forwardPayload);
                    }
                    clearToSend = false; // either we answered or the sensor is not active, do not send null frame
                }
            } else {
                clearToSend = false;
            }
#else
                    clearToSend = false;
#endif
                }
            }
        }

        if (clearToSend) {
            writeUplinkFramePhyID(downlinkPhyID, &emptySmartPortFrame);
            clearToSend = false;
        }

        sendNullFrame = false;
    }
#endif

    return true;
}

bool fbusRxInit(const rxConfig_t *rxConfig, rxRuntimeState_t *rxRuntimeState, bool isFPORT2)
{
    static uint16_t sbusChannelData[26];
    rxRuntimeState->channelData = sbusChannelData;
    sbusChannelsInit(rxConfig, rxRuntimeState);

    rxRuntimeState->channelCount = 26;
    rxRuntimeState->rcFrameStatusFn = frameStatus;
    rxRuntimeState->rcProcessFrameFn = processFrame;

    const serialPortConfig_t *portConfig = findSerialPortConfig(FUNCTION_RX_SERIAL);
    if (!portConfig) {
        return false;
    }

    // Start at the selected speed; fbusBaudService() finds the other if needed
    fbusSetBaudRate(isFPORT2 ? FPORT2_BAUDRATE : FBUS_BAUDRATE);
    fbusBaudLocked = false;
    fbusBaudGoodFrames = 0;
    fbusBaudLastEventUs = micros();

    uint32_t options = FBUS_PORT_OPTIONS |
        (rxConfig->serialrx_inverted ? SERIAL_INVERTED : SERIAL_NOT_INVERTED) |
        (rxConfig->halfDuplex ? SERIAL_BIDIR | SERIAL_BIDIR_PP : SERIAL_UNIDIR) |
        (rxConfig->pinSwap ? SERIAL_PINSWAP : SERIAL_NOSWAP);

    fbusPort = openSerialPort(portConfig->identifier,
        FUNCTION_RX_SERIAL,
        fbusDataReceive,
        NULL,
        fbusBaudRate,
        MODE_RXTX,
        options
    );

    if (fbusPort) {
#if defined(USE_TELEMETRY_SMARTPORT)
        telemetryEnabled = initSmartPortTelemetryExternal(writeUplinkFrame);
#endif

        if (rssiSource == RSSI_SOURCE_NONE) {
            rssiSource = RSSI_SOURCE_RX_PROTOCOL;
        }
    }

    return fbusPort != NULL;
}

#endif
