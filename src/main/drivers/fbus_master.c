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

 //this uses SBUS out and SPORT/FBUS_in

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "platform.h"

#include "build/atomic.h"

#include "pg/fbus_master.h"
#include "pg/bus_servo.h"

#include "common/maths.h"
#include "common/time.h"

#include "drivers/nvic.h"
#include "drivers/time.h"
#include "drivers/sbus_output.h"
#include "drivers/fbus_master.h"
#include "drivers/fbus_sensor.h"
#include "drivers/fbus_xact.h"

#include "flight/mixer.h"
#include "flight/servos.h"

#include "fc/runtime_config.h"
#include "build/build_config.h"
#include "rx/frsky_crc.h"
#include "rx/fbus.h"
#include "io/serial.h"
#define FBUS_MASTER_BUFFER_SIZE 64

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

serialPort_t *fbusMasterPort = NULL;

#define FC_COMMON_ID FBUS_FC_COMMON_PHYSICAL_ID
typedef enum {
    FBUS_MASTER_SCAN_PHY_ID = 0,
    FBUS_MASTER_QUERY_PHY_ID,
}fbusMasterTelemetryState_e;

typedef enum {
    FBUS_MASTER_TELEMETRY = 0,
    FBUS_MASTER_OTA,
}fbusMasterPayloadState_e;

uint8_t phsIdList[FBUS_MAX_PHYS_ID] = {0};
uint8_t physIdsfound = 0;
uint8_t physIdCnt = 0;
uint8_t currentPhysId = 0;
// Shared with the UART RX callback
static volatile uint8_t readIngoreBytes = 0;
static volatile uint8_t readBytes = 0;
uint8_t buffer[FBUS_MASTER_BUFFER_SIZE] = {0};

static timeUs_t nextTelemetryPollTimeUs = 0;
// The last downlink slot went to XACT programming. A telemetry poll that is due then gets the
// next one, so a long servo read or save cannot starve the sensors (and the values forwarded
// from them) of polls.
static bool xactHadLastSlot = false;
static timeUs_t sensorDiscoveryEndTimeUs = 0;

fbusMasterPayloadState_e fbusMasterPayloadState = FBUS_MASTER_TELEMETRY;
fbusMasterTelemetryState_e fbusMasterTelemetryState = FBUS_MASTER_SCAN_PHY_ID;

uint16_t fbusMasterFrameRateHz(void)
{
    const uint16_t rate = fbusMasterConfig()->frameRate;
    return fbusMasterConfig()->baudFast ? rate : MIN(rate, FBUS_MASTER_FRAME_RATE_MAX_SLOW_HZ);
}

static uint16_t fbusMasterTelemetryRateHz(void)
{
    return constrain(fbusMasterConfig()->telemetryRate, FBUS_MASTER_TELEMETRY_RATE_MIN_HZ, FBUS_MASTER_TELEMETRY_RATE_MAX_HZ);
}

static uint16_t fbusMasterDiscoveryTimeMs(void)
{
    return constrain(fbusMasterConfig()->sensorDiscoveryTimeMs, FBUS_MASTER_DISCOVERY_TIME_MIN_MS, FBUS_MASTER_DISCOVERY_TIME_MAX_MS);
}

static timeDelta_t fbusMasterTelemetryPeriodUs(void)
{
    return 1000000 / fbusMasterTelemetryRateHz();
}

static void fbusMasterStartDiscoveryWindow(timeUs_t currentTimeUs)
{
    sensorDiscoveryEndTimeUs = currentTimeUs + ((timeUs_t)fbusMasterDiscoveryTimeMs() * 1000);
}

// Resets phy-ID scanning state and re-arms the discovery window. Exposed so XACT servo
// programming can force a fresh scan (e.g. after a servo's physical ID has been reprogrammed).
void fbusMasterStartDiscovery(void)
{
    physIdsfound = 0;
    physIdCnt = 0;
    currentPhysId = 0;
    fbusMasterTelemetryState = FBUS_MASTER_SCAN_PHY_ID;
    fbusMasterStartDiscoveryWindow(micros());
}

static uint8_t fbusMasterTakeNextScanPhysId(void)
{
    if (currentPhysId >= FBUS_MAX_PHYS_ID) {
        currentPhysId = 0;
    }

    const uint8_t phyId = currentPhysId;
    currentPhysId++;
    return phyId;
}

static void smartportMasterPhyIDFillCheckBits(uint8_t *phyIDByte)
{
    *phyIDByte |= (fbusGetBit(*phyIDByte, 0) ^ fbusGetBit(*phyIDByte, 1) ^ fbusGetBit(*phyIDByte, 2)) << 5;
    *phyIDByte |= (fbusGetBit(*phyIDByte, 2) ^ fbusGetBit(*phyIDByte, 3) ^ fbusGetBit(*phyIDByte, 4)) << 6;
    *phyIDByte |= (fbusGetBit(*phyIDByte, 0) ^ fbusGetBit(*phyIDByte, 2) ^ fbusGetBit(*phyIDByte, 4)) << 7;
}

static int8_t smartportMasterStripPhyIDCheckBits(uint8_t phyID)
{
    uint8_t smartportPhyID = phyID & 0x1F;
    uint8_t phyIDCheck = smartportPhyID;
    smartportMasterPhyIDFillCheckBits(&phyIDCheck);
    return phyID == phyIDCheck ? smartportPhyID : -1;
}

/*
  Requests from the radio for a device on this line, passed on by the receiver:
  Ethos Device config and the radio's device scripts. Reads and writes (0x30/0x31)
  and work/idle (0x20/0x21) go out in the downlink slot; the device's answer (0x32)
  goes back to the radio under the ID the request was sent to.
 */
#define FBUS_RELAY_QUEUE_SIZE           4
#define FBUS_RELAY_ANSWER_TIMEOUT_US    500000

typedef struct {
    uint8_t phyId;      // the device on this line
    uint8_t replyId;    // the ID the radio sent the request to
    uint8_t prim;
    uint16_t appId;
    uint32_t data;
} fbusRelayFrame_t;

// requests, from the receiver task
static fbusRelayFrame_t relayRequests[FBUS_RELAY_QUEUE_SIZE];
static uint8_t relayRequestCount = 0;
// after a read or write, a data poll with its App ID collects the answer: a device may
// answer in the request's own slot, or only when polled (XACT servos)
static fbusRelayFrame_t relayPoll;
static bool relayPollPending = false;
// the request in flight, whose answer is awaited; shared with the UART RX callback.
// The answer is matched on device, App ID and field, so an XACT response for another
// field, or a late answer to an earlier request, is not relayed as this one's answer.
// Kept whole so a repeat of it from the radio is recognised while it is in flight.
static volatile bool relayWaiting = false;
static fbusRelayFrame_t relayWait;
static timeUs_t relayWaitStartUs = 0;
// answers for the radio, written by the UART RX callback
static fbusRelayFrame_t relayAnswers[FBUS_RELAY_QUEUE_SIZE];
static volatile uint8_t relayAnswerCount = 0;

static void relayQueuePush(fbusRelayFrame_t *queue, volatile uint8_t *count, const fbusRelayFrame_t *frame)
{
    if (*count >= FBUS_RELAY_QUEUE_SIZE) {
        // full: drop the oldest
        memmove(&queue[0], &queue[1], sizeof(queue[0]) * (FBUS_RELAY_QUEUE_SIZE - 1));
        (*count)--;
    }
    queue[*count] = *frame;
    (*count)++;
}

static void relayQueuePop(fbusRelayFrame_t *queue, volatile uint8_t *count, uint8_t index)
{
    for (uint8_t i = index; i + 1 < *count; i++) {
        queue[i] = queue[i + 1];
    }
    (*count)--;
}

static bool relayFrameEquals(const fbusRelayFrame_t *a, const fbusRelayFrame_t *b)
{
    return a->phyId == b->phyId && a->replyId == b->replyId && a->prim == b->prim &&
           a->appId == b->appId && a->data == b->data;
}

bool fbusMasterRelayRequest(uint8_t replyId, uint8_t prim, uint16_t appId, uint32_t data)
{
    if (!fbusMasterPort) {
        return false;
    }

    // sent to the device's own ID, or to another ID (Ethos Device config uses 0x1B)
    // for the device that sends this App ID
    int8_t phyId = -1;
    if (replyId != FC_COMMON_ID && fbusSensorIsObservedOnFbus(replyId)) {
        phyId = replyId;
    } else {
        phyId = fbusSensorFindFbusPhysicalId(appId);
    }
    if (phyId < 0) {
        return false;
    }

    // A write is acted on by App ID, not only by physical ID (see fbus_xact.c): with two
    // devices sending the same App ID it would change both, so it is not passed on.
    if (prim == FBUS_FRAME_ID_WRITE && fbusSensorCountFbusAppId(appId) > 1) {
        return false;
    }

    const fbusRelayFrame_t request = {
        .phyId = phyId, .replyId = replyId, .prim = prim, .appId = appId, .data = data,
    };

    // the radio repeats a request until it is answered: keep one copy, and do not send
    // again one in flight or one whose answer waits to be collected
    bool pending = false;
    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        pending = relayWaiting && relayFrameEquals(&relayWait, &request);
        for (uint8_t i = 0; i < relayAnswerCount && !pending; i++) {
            const fbusRelayFrame_t *a = &relayAnswers[i];
            pending = a->replyId == replyId && a->appId == appId && (a->data & 0xFF) == (data & 0xFF);
        }
    }
    for (uint8_t i = 0; i < relayRequestCount && !pending; i++) {
        pending = relayFrameEquals(&relayRequests[i], &request);
    }
    if (!pending) {
        relayQueuePush(relayRequests, &relayRequestCount, &request);
    }
    return true;
}

bool fbusMasterRelayGetAnswer(uint8_t replyId, uint8_t *prim, uint16_t *appId, uint32_t *data)
{
    bool found = false;

    ATOMIC_BLOCK(NVIC_PRIO_MAX) {
        for (uint8_t i = 0; i < relayAnswerCount; i++) {
            if (relayAnswers[i].replyId == replyId) {
                *prim = relayAnswers[i].prim;
                *appId = relayAnswers[i].appId;
                *data = relayAnswers[i].data;
                relayQueuePop(relayAnswers, &relayAnswerCount, i);
                found = true;
                break;
            }
        }
    }

    return found;
}

// fills the downlink with the next relayed frame; false if there is none
static bool relayPrepareDownlink(fbusMasterDownlink_t *downlink, timeUs_t currentTimeUs)
{
    // no settings changes in flight, as for XACT programming
    if (ARMING_FLAG(ARMED)) {
        relayRequestCount = 0;
        relayPollPending = false;
        return false;
    }

    if (relayWaiting && cmpTimeUs(currentTimeUs, relayWaitStartUs) > FBUS_RELAY_ANSWER_TIMEOUT_US) {
        relayWaiting = false;
    }

    fbusRelayFrame_t frame;
    if (relayPollPending) {
        frame = relayPoll;
        relayPollPending = false;
    } else if (relayRequestCount > 0 && !relayWaiting) {
        // the next request waits until the pending answer arrives or times out, so
        // the single wait slot is never overwritten
        frame = relayRequests[0];
        relayQueuePop(relayRequests, &relayRequestCount, 0);
        if (frame.prim == FBUS_FRAME_ID_READ || frame.prim == FBUS_FRAME_ID_WRITE) {
            ATOMIC_BLOCK(NVIC_PRIO_MAX) {
                relayWait = frame;
                relayWaiting = true;
            }
            relayWaitStartUs = currentTimeUs;
            relayPoll = frame;
            relayPoll.prim = FBUS_FRAME_ID_DATA;
            relayPoll.data = 0;
            relayPollPending = true;
        }
    } else {
        return false;
    }

    downlink->length = FBUS_DOWNLINK_PAYLOAD_SIZE;
    downlink->phyID = frame.phyId;
    downlink->prim = frame.prim;
    downlink->appId = frame.appId;
    downlink->data[0] = frame.data & 0xFF;
    downlink->data[1] = (frame.data >> 8) & 0xFF;
    downlink->data[2] = (frame.data >> 16) & 0xFF;
    downlink->data[3] = (frame.data >> 24) & 0xFF;
    return true;
}

// channels[] holds 8 values: CH1-8 analog
static void fbusMasterPrepareControl8(fbusMasterControl8_t *frame, const uint16_t *channels)
{
    memset(frame, 0, sizeof(*frame));

    frame->length = FBUS_CONTROL8_LENGTH;
    frame->type = FBUS_CONTROL_TYPE;

    frame->channels.chan0 = channels[0];
    frame->channels.chan1 = channels[1];
    frame->channels.chan2 = channels[2];
    frame->channels.chan3 = channels[3];
    frame->channels.chan4 = channels[4];
    frame->channels.chan5 = channels[5];
    frame->channels.chan6 = channels[6];
    frame->channels.chan7 = channels[7];

    frame->rssi = 100; //ToDo

    frame->crc = frskyCheckSum(&frame->type, sizeof(*frame) - 2);
}

// channels[] holds FBUS_MASTER_CHANNELS_16_COUNT values: CH1-16 analog, CH17-18 digital
static void fbusMasterPrepareControl16(fbusMasterControl16_t *frame, const uint16_t *channels)
{
    memset(frame, 0, sizeof(*frame));

    frame->length = FBUS_CONTROL16_LENGTH;
    frame->type = FBUS_CONTROL_TYPE;

    frame->channels.chan0 = channels[0];
    frame->channels.chan1 = channels[1];
    frame->channels.chan2 = channels[2];
    frame->channels.chan3 = channels[3];
    frame->channels.chan4 = channels[4];
    frame->channels.chan5 = channels[5];
    frame->channels.chan6 = channels[6];
    frame->channels.chan7 = channels[7];
    frame->channels.chan8 = channels[8];
    frame->channels.chan9 = channels[9];
    frame->channels.chan10 = channels[10];
    frame->channels.chan11 = channels[11];
    frame->channels.chan12 = channels[12];
    frame->channels.chan13 = channels[13];
    frame->channels.chan14 = channels[14];
    frame->channels.chan15 = channels[15];

    // Digital channels 17 and 18, as on SBUS
    frame->channels.flags = channels[16] ? BIT(0) : 0;
    frame->channels.flags |= channels[17] ? BIT(1) : 0;

    frame->rssi = 100; //ToDo

    frame->crc = frskyCheckSum(&frame->type, sizeof(*frame) - 2);
}

// channels[] holds FBUS_MASTER_CHANNELS_24_COUNT values: CH1-24 analog
static void fbusMasterPrepareControl24(fbusMasterControl24_t *frame, const uint16_t *channels)
{
    memset(frame, 0, sizeof(*frame));

    frame->length = FBUS_CONTROL24_LENGTH;
    frame->type = FBUS_CONTROL_TYPE;

    frame->channels.chan0 = channels[0];
    frame->channels.chan1 = channels[1];
    frame->channels.chan2 = channels[2];
    frame->channels.chan3 = channels[3];
    frame->channels.chan4 = channels[4];
    frame->channels.chan5 = channels[5];
    frame->channels.chan6 = channels[6];
    frame->channels.chan7 = channels[7];
    frame->channels.chan8 = channels[8];
    frame->channels.chan9 = channels[9];
    frame->channels.chan10 = channels[10];
    frame->channels.chan11 = channels[11];
    frame->channels.chan12 = channels[12];
    frame->channels.chan13 = channels[13];
    frame->channels.chan14 = channels[14];
    frame->channels.chan15 = channels[15];
    frame->channels.chan16 = channels[16];
    frame->channels.chan17 = channels[17];
    frame->channels.chan18 = channels[18];
    frame->channels.chan19 = channels[19];
    frame->channels.chan20 = channels[20];
    frame->channels.chan21 = channels[21];
    frame->channels.chan22 = channels[22];
    frame->channels.chan23 = channels[23];

    frame->rssi = 100; //ToDo

    frame->crc = frskyCheckSum(&frame->type, sizeof(*frame) - 2);
}

static void fbusMasterPrepareDownlink(fbusMasterDownlink_t *downlink, timeUs_t currentTimeUs)
{
    uint8_t crc;

    memset(downlink, 0, sizeof(*downlink));

    switch (fbusMasterPayloadState) {
        case FBUS_MASTER_TELEMETRY:
            downlink->length = FBUS_DOWNLINK_PAYLOAD_SIZE;

            // XACT servo programming (read/write) is not subject to the telemetry rate throttle
            // below, so reads/writes complete quickly. It alternates with telemetry polls that
            // are due.
            const bool telemetryDue = cmpTimeUs(currentTimeUs, nextTelemetryPollTimeUs) >= 0;
            if (!(xactHadLastSlot && telemetryDue) && fbusXactIsBusy() && fbusXactProcessQueue(downlink)) {
                xactHadLastSlot = true;
                smartportMasterPhyIDFillCheckBits(&downlink->phyID);
                crc = frskyCheckSum((uint8_t *)&downlink->phyID, FBUS_DOWNLINK_PAYLOAD_SIZE);
                downlink->crc = crc;
                break;
            }
            xactHadLastSlot = false;

            // Then the radio's requests for devices on the line, also unthrottled
            if (relayPrepareDownlink(downlink, currentTimeUs)) {
                smartportMasterPhyIDFillCheckBits(&downlink->phyID);
                downlink->crc = frskyCheckSum((uint8_t *)&downlink->phyID, FBUS_DOWNLINK_PAYLOAD_SIZE);
                break;
            }

            if (cmpTimeUs(currentTimeUs, nextTelemetryPollTimeUs) < 0) {
                downlink->phyID = 0;
                downlink->prim = FBUS_FRAME_ID_NULL;
                crc = frskyCheckSum((uint8_t *)&downlink->phyID, FBUS_DOWNLINK_PAYLOAD_SIZE);
                downlink->crc = crc;
                break;
            }

            nextTelemetryPollTimeUs = currentTimeUs + fbusMasterTelemetryPeriodUs();

            if (fbusMasterTelemetryState == FBUS_MASTER_SCAN_PHY_ID && cmpTimeUs(currentTimeUs, sensorDiscoveryEndTimeUs) >= 0) {
                fbusMasterTelemetryState = FBUS_MASTER_QUERY_PHY_ID;
                physIdCnt = 0;
            }
            
            switch (fbusMasterTelemetryState) {
                case FBUS_MASTER_SCAN_PHY_ID:
                    downlink->phyID = fbusMasterTakeNextScanPhysId();
                    downlink->prim = FBUS_FRAME_ID_DATA;
                    break;
                case FBUS_MASTER_QUERY_PHY_ID:
                    if (physIdsfound == 0) {
                        fbusMasterTelemetryState = FBUS_MASTER_SCAN_PHY_ID;
                        currentPhysId = 0;
                        fbusMasterStartDiscoveryWindow(currentTimeUs);
                        downlink->phyID = 0;
                        downlink->prim = FBUS_FRAME_ID_NULL;
                        break;
                    }

                    if (physIdCnt >= physIdsfound) {
                        physIdCnt = 0;
                    }

                    currentPhysId = phsIdList[physIdCnt];
                    downlink->phyID = currentPhysId;
                    downlink->prim = FBUS_FRAME_ID_DATA;
                    physIdCnt++;
                    break;
                
                default:
                    break;
            }
    
            smartportMasterPhyIDFillCheckBits(&downlink->phyID);
            crc = frskyCheckSum((uint8_t *)&downlink->phyID, FBUS_DOWNLINK_PAYLOAD_SIZE);
            downlink->crc = crc;
    
            break;
    
        case FBUS_MASTER_OTA:
            //ToDo
            break;
        
        default:
            break;
    }

}

static void processDownlinkFrame(uint8_t *data)
{
    fbusMasterDownlink_t downlink;
    memcpy(&downlink, data, sizeof(downlink));
    uint8_t chkSum = frskyCheckSum((uint8_t *)&downlink.phyID, FBUS_DOWNLINK_PAYLOAD_SIZE);
    if (chkSum == downlink.crc) {
        const int8_t decodedPhyId = smartportMasterStripPhyIDCheckBits(downlink.phyID);
        if (decodedPhyId < 0) {
            return;
        }

        downlink.phyID = decodedPhyId;
        if (fbusMasterTelemetryState == FBUS_MASTER_SCAN_PHY_ID) {
            bool alreadyInList = false;
            for (uint8_t i = 0; i < physIdsfound; i++) {
                if (phsIdList[i] == downlink.phyID) {
                    alreadyInList = true;
                    break;
                }
            }
            if (!alreadyInList && physIdsfound < ARRAYLEN(phsIdList)) {
                phsIdList[physIdsfound++] = downlink.phyID;
            }
        }
        // Process sensor data for observation tracking and forwarding
        // Only process if it's a data frame (not null/poll frames)
        if (downlink.prim == FBUS_FRAME_ID_DATA && downlink.phyID != FC_COMMON_ID) {
            // Convert 4-byte array to uint32_t (little-endian)
            uint32_t sensorData = downlink.data[0] | (downlink.data[1] << 8) |
                                  (downlink.data[2] << 16) | (downlink.data[3] << 24);
            fbusSensorProcessData(downlink.phyID, downlink.appId, sensorData);
        }
        // Response frame (XACT servo programming and relayed radio requests):
        // appId = App ID (16-bit), data[0] = FIELDID, data[1..2] = DATA1 (little-endian)
        else if (downlink.prim == FBUS_FRAME_ID_RESPONSE) {
            uint16_t appId = downlink.appId;
            uint8_t fieldId = downlink.data[0];
            uint16_t dataValue = (uint16_t)downlink.data[1] | ((uint16_t)downlink.data[2] << 8);

            // field ID is the first data byte of the request
            if (relayWaiting && downlink.phyID == relayWait.phyId && appId == relayWait.appId &&
                fieldId == (relayWait.data & 0xFF)) {
                // the answer to a request from the radio: back to the ID it was sent to
                const fbusRelayFrame_t answer = {
                    .phyId = downlink.phyID,
                    .replyId = relayWait.replyId,
                    .prim = downlink.prim,
                    .appId = appId,
                    .data = downlink.data[0] | (downlink.data[1] << 8) |
                            (downlink.data[2] << 16) | ((uint32_t)downlink.data[3] << 24),
                };
                relayQueuePush(relayAnswers, &relayAnswerCount, &answer);
                relayWaiting = false;
            }

            // Also an XACT answer when a parameter read is in progress for this servo
            // and field; a no-op otherwise, so a relayed answer is never lost to XACT
            // nor an XACT answer to the relay.
            fbusXactSetServoParam(downlink.phyID, fieldId, appId, dataValue);
            fbusXactNotifyResponse(downlink.phyID, fieldId);
        }
    }
}

static FAST_CODE void dataReceive(uint16_t c, void *data)
{
    UNUSED(data);
    // don't listen to self
    if (readIngoreBytes > 0) {
        readIngoreBytes--;
        return;
    }

    buffer[readBytes++] = c;

    if (readBytes >= FBUS_MASTER_BUFFER_SIZE) {
        //sync error
        readBytes = 0;
    } else {
        if (readBytes >= 10 && buffer[0] == FBUS_DOWNLINK_PAYLOAD_SIZE) {
            //process frame, reset readBytes
            processDownlinkFrame(buffer);
            readBytes = 0;
        }
    }
}

uint16_t fbusMasterConvertChannel(float value, bool digital)
{
    // Digital channels (the two in the flags byte) are on at 1500us and above
    if (digital) {
        return (value >= 1500) ? 1 : 0;
    }

    // Analog channels: the 11-bit channel value, see pg/bus_servo.h
    return busServoValue(value);
}

void fbusMasterUpdate(timeUs_t currentTimeUs)
{
    if (!fbusMasterPort)
        return;

    // Keep derived FBUS sensor states (timeouts/GPS mirrors) updated.
    fbusSensorUpdate(currentTimeUs);

    // fbus_master_channels: 8 -> 8-channel frame, 12/16 -> 16-channel frame
    // (at 12, CH13-16 are sent at center), 24 -> 24-channel frame. The
    // digital channels (CH17-18) are only used with all 16.
    const int count = busOutChannelCount(fbusMasterConfig()->channels);
    const int frameChannels = (count <= 8) ? 8 : (count <= 16) ? FBUS_MASTER_CHANNELS_16_COUNT : FBUS_MASTER_CHANNELS_24_COUNT;
    const size_t controlSize = (count <= 8) ? sizeof(fbusMasterControl8_t) :
                               (count <= 16) ? sizeof(fbusMasterControl16_t) : sizeof(fbusMasterControl24_t);

    // Check TX Buff is free
    if (serialTxBytesFree(fbusMasterPort) <= controlSize + sizeof(fbusMasterDownlink_t)) {
        return;
    }

    // Servo N is channel N: the finished servo output, see flight/servos.c
    uint16_t channels[FBUS_MASTER_CHANNELS_24_COUNT];
    for (int ch = 0; ch < frameChannels; ch++) {
        const bool digital = (frameChannels == FBUS_MASTER_CHANNELS_16_COUNT) && (ch >= 16);
        const bool used = (ch < count) || (digital && count == 16);
        if (!used) {
            channels[ch] = digital ? 0 : fbusMasterConvertChannel(1500, false);
            continue;
        }
        channels[ch] = fbusMasterConvertChannel(sbusOutGetServoValue(ch), digital);
    }

    // Control frame followed by the downlink slot, sent as one write
    uint8_t frame[sizeof(fbusMasterControl24_t) + sizeof(fbusMasterDownlink_t)];
    if (count <= 8) {
        fbusMasterControl8_t control;
        fbusMasterPrepareControl8(&control, channels);
        memcpy(frame, &control, sizeof(control));
    } else if (count <= 16) {
        fbusMasterControl16_t control;
        fbusMasterPrepareControl16(&control, channels);
        memcpy(frame, &control, sizeof(control));
    } else {
        fbusMasterControl24_t control;
        fbusMasterPrepareControl24(&control, channels);
        memcpy(frame, &control, sizeof(control));
    }

    fbusMasterDownlink_t downlink;
    fbusMasterPrepareDownlink(&downlink, currentTimeUs);
    memcpy(frame + controlSize, &downlink, sizeof(downlink));

    const size_t frameSize = controlSize + sizeof(downlink);

    // Our own frame comes back on the half-duplex line. Skip it from before
    // the write: the first byte can echo before serialWriteBuf() returns.
    readBytes = 0;
    readIngoreBytes = frameSize;

    // serial output
    serialWriteBuf(fbusMasterPort, frame, frameSize);
}

bool fbusMasterIsEnabled(void) 
{ 
    return fbusMasterPort != NULL;
}

void fbusMasterInit(void)
{
    const serialPortConfig_t *portConfig =
        findSerialPortConfig(FUNCTION_FBUS_MASTER);

    if (!portConfig) {
        fbusMasterPort = NULL;
        return;
    }

    nextTelemetryPollTimeUs = 0;
    xactHadLastSlot = false;
    fbusMasterStartDiscovery();

    // Initialize XACT servo programming module
    fbusXactInit();

    serialReceiveCallbackPtr callback = dataReceive;
    fbusMasterPort = openSerialPort(
        portConfig->identifier, FUNCTION_FBUS_MASTER, callback, NULL,
        fbusMasterConfig()->baudFast ? FBUS_MASTER_BAUD_FAST : FBUS_MASTER_BAUD_SLOW, MODE_RXTX,
        SERIAL_STOPBITS_1 | SERIAL_PARITY_NO |
            (fbusMasterConfig()->inverted ? SERIAL_INVERTED : SERIAL_NOT_INVERTED) |
            SERIAL_BIDIR |
            (fbusMasterConfig()->pinSwap ? SERIAL_PINSWAP : SERIAL_NOSWAP));
}
