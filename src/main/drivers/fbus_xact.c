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
#include <string.h>

#include "platform.h"

#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "drivers/fbus_master.h"
#include "drivers/fbus_xact.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "rx/frsky_crc.h"
#include "rx/fbus.h"

// XACT read/write frames ride on the same downlink frame used for telemetry polling.
#define FBUS_FRAME_ID_DATA 0x10

// XACT module state
static bool xactInitialized = false;

// XACT servo programming queue. One save queues at most every writable field (13), the
// Holding Strength companion and the two-step flash save: 16 writes. One save at a time: the
// next is refused until this one is read back.
#define XACT_SAVE_MAX_WRITES 16
#define XACT_QUEUE_SIZE XACT_SAVE_MAX_WRITES
static xactServoParam_t xactQueue[XACT_QUEUE_SIZE];
static uint8_t xactQueueHead = 0;
static uint8_t xactQueueTail = 0;
static uint8_t xactQueueCount = 0;

// Each write is followed by data polls for the servo's answer (0x32 with the same field), as
// for a read. Without an answer in time it is sent once more, then the save goes on: a servo
// that does not answer writes is caught by the read-back at the end.
#define XACT_WRITE_ACK_TIMEOUT_US 100000   // 100ms
#define XACT_WRITE_ATTEMPTS 2
// After the flash save the servo is left alone this long before it is read back
#define XACT_FLASH_SETTLE_US 100000        // 100ms

typedef enum {
    XACT_WRITE_SEND = 0,    // send the write at the head of the queue
    XACT_WRITE_WAIT_ACK,    // poll for its answer
    XACT_WRITE_SETTLE,      // all sent: wait before the read-back
} xactWriteState_e;

static xactWriteState_e xactWriteState = XACT_WRITE_SEND;
static timeUs_t xactWriteStartUs = 0;
static uint8_t xactWriteAttempts = 0;
static volatile bool xactWriteAcked = false;   // set by the UART RX callback

// The save in progress, or the last one
static xactSaveState_e xactSaveState = XACT_SAVE_IDLE;
static uint8_t xactSaveServoIndex = 0;
static uint8_t xactSaveFailedField = 0;
static xactServoParams_t xactSaveParams;       // the values saved, to compare the read-back with
static uint16_t xactSaveAppId = 0;             // the App ID the servo has after the save
static uint16_t xactSaveOldAppId = 0;          // the App ID it had before
static uint8_t xactSaveOldPhyID = 0;           // the Physical ID it had before

// How far the address writes of the save have changed the servo's address. The App ID write goes
// first, and the Physical ID write is sent to the new App ID, so there is no other combination.
typedef enum {
    XACT_ADDRESS_OLD = 0,       // neither taken
    XACT_ADDRESS_NEW_APP_ID,    // the App ID write taken
    XACT_ADDRESS_NEW_BOTH,      // the Physical ID write taken too
} xactAddress_e;

static xactAddress_e xactAddressConfirmed = XACT_ADDRESS_OLD;   // answered by the servo
static xactAddress_e xactAddressSent = XACT_ADDRESS_OLD;        // sent, maybe not received
// A save was stopped and the servo not found since: it is looked for at the addresses from
// confirmed to sent
static bool xactSaveAborted = false;
static xactAddress_e xactAddressTried = XACT_ADDRESS_OLD;

// XACT servo tracking (separate from general sensor discovery)
static xactServo_t xactServos[XACT_MAX_SERVOS];
static uint8_t xactServoCount = 0;

// XACT servo parameter storage (indexed by physical ID)
static xactServoParams_t xactServoParams[XACT_MAX_SERVOS];

// Parameter reading state machine
typedef enum {
    XACT_READ_STATE_IDLE = 0,
    XACT_READ_STATE_READING,
    XACT_READ_STATE_WAIT_POLL,  // Wait to send 0x10 poll frame after 0x30 read
    XACT_READ_STATE_COMPLETE
} xactReadState_e;

static xactReadState_e xactReadState = XACT_READ_STATE_IDLE;
static uint8_t xactReadServoIndex = 0;
static uint8_t xactReadParamIndex = 0;
static uint8_t xactLastReadPhyID = 0;  // Track last read physical ID for polling
static uint8_t xactLastReadFieldId = 0;  // Track last read field ID for response matching

// Not every field is supported by every servo (e.g. older units may not answer a Firmware
// Version or Working Mode/Max Angle read at all). Give a field this long to answer before
// skipping it and moving on, rather than blocking the rest of the read forever -- mirrors
// FrSky's own "XAct" ETHOS tool giving up on an unresponsive field after a few tries.
#define XACT_FIELD_READ_TIMEOUT_US 200000  // 200ms
static timeUs_t xactFieldReadStartUs = 0;

// Field IDs every XACT servo supports, read in order. Firmware version is read early (matching
// FrSky's own tool) since it decides whether the "series 65" extended fields below get read too.
static const uint8_t xactReadFieldIdsBase[] = {
    XACT_FIELD_PHYSICAL_ID,
    XACT_FIELD_APP_ID_BASE,
    XACT_FIELD_FIRMWARE_VERSION,
    XACT_FIELD_DATA_RATE,
    XACT_FIELD_RANGE,
    XACT_FIELD_DIRECTION,
    XACT_FIELD_PULSE_TYPE,
    XACT_FIELD_CHANNEL,
    XACT_FIELD_CENTER,
    XACT_FIELD_HOLDING_STRENGTH,
    XACT_FIELD_OPERATION_SMOOTHING,
    XACT_FIELD_DEADBAND,
};
#define XACT_READ_PARAM_COUNT_BASE (sizeof(xactReadFieldIdsBase) / sizeof(xactReadFieldIdsBase[0]))

// Only read for "series 65"+ servos (firmwareVersion >= XACT_SERIES65_MIN_FIRMWARE)
static const uint8_t xactReadFieldIdsExtended[] = {
    XACT_FIELD_WORKING_MODE,
    XACT_FIELD_MAX_ANGLE,
};
#define XACT_READ_PARAM_COUNT_EXTENDED (sizeof(xactReadFieldIdsExtended) / sizeof(xactReadFieldIdsExtended[0]))

// Total number of fields to read for a servo, once its firmware version (read early in the
// base list) tells us whether the extended fields apply
static uint8_t xactReadTotalParamCount(uint8_t servoIndex)
{
    uint8_t count = XACT_READ_PARAM_COUNT_BASE;
    if (xactServoParams[servoIndex].hasExtendedParams) {
        count += XACT_READ_PARAM_COUNT_EXTENDED;
    }
    return count;
}

// Field ID for a given position across the base+extended read sequence
static uint8_t xactReadFieldIdAt(uint8_t index)
{
    if (index < XACT_READ_PARAM_COUNT_BASE) {
        return xactReadFieldIdsBase[index];
    }
    return xactReadFieldIdsExtended[index - XACT_READ_PARAM_COUNT_BASE];
}

// Start a full parameter read of one discovered servo
static void xactStartRead(uint8_t servoIndex)
{
    xactServos[servoIndex].paramsReady = false;
    xactServos[servoIndex].paramsReadFailed = false;
    xactServos[servoIndex].answeredFields = 0;
    xactReadServoIndex = servoIndex;
    xactReadParamIndex = 0;
    xactReadState = XACT_READ_STATE_READING;
}

// The first field read back with another value than saved, or -1 if every one matches.
// The extended fields only count on a servo that has them.
static int xactFirstDifferentField(const xactServoParams_t *saved, const xactServoParams_t *read)
{
    if (read->physicalId != saved->physicalId) {
        return XACT_FIELD_PHYSICAL_ID;
    }
    if (read->appIdOffset != saved->appIdOffset) {
        return XACT_FIELD_APP_ID_BASE;
    }
    if (read->dataRate != saved->dataRate) {
        return XACT_FIELD_DATA_RATE;
    }
    if (read->range != saved->range) {
        return XACT_FIELD_RANGE;
    }
    if (read->direction != saved->direction) {
        return XACT_FIELD_DIRECTION;
    }
    if (read->pulseType != saved->pulseType) {
        return XACT_FIELD_PULSE_TYPE;
    }
    if (read->channel != saved->channel) {
        return XACT_FIELD_CHANNEL;
    }
    if (read->center != saved->center) {
        return XACT_FIELD_CENTER;
    }
    if (read->holdingStrength != saved->holdingStrength) {
        return XACT_FIELD_HOLDING_STRENGTH;
    }
    if (read->operationSmoothing != saved->operationSmoothing) {
        return XACT_FIELD_OPERATION_SMOOTHING;
    }
    if (read->deadband != saved->deadband) {
        return XACT_FIELD_DEADBAND;
    }
    if (read->hasExtendedParams && saved->hasExtendedParams) {
        if (read->workingMode != saved->workingMode) {
            return XACT_FIELD_WORKING_MODE;
        }
        if (read->maxAngle != saved->maxAngle) {
            return XACT_FIELD_MAX_ANGLE;
        }
    }
    return -1;
}

// Track the servo of a stopped save at the address it has if its address writes got this far
static void xactSetAddress(xactAddress_e address)
{
    xactServo_t *servo = &xactServos[xactSaveServoIndex];
    xactAddressTried = address;
    servo->appId = (address >= XACT_ADDRESS_NEW_APP_ID) ? xactSaveAppId : xactSaveOldAppId;
    servo->phyID = (address == XACT_ADDRESS_NEW_BOTH) ? xactSaveParams.physicalId : xactSaveOldPhyID;
}

// After a stopped save, an address write that was sent but not answered may or may not have
// reached the servo. If nothing answered the read, go on with the next address it can have.
// Returns true if the servo is to be read again there.
static bool xactTryNextAddress(uint8_t servoIndex)
{
    if (!xactSaveAborted || servoIndex != xactSaveServoIndex) {
        return false;
    }

    if (xactServos[servoIndex].answeredFields) {
        // Found: this is its address
        xactSaveAborted = false;
        return false;
    }

    if (xactAddressTried < xactAddressSent) {
        // Left as not read yet, so xactAdvanceReadField() reads it again
        xactSetAddress(xactAddressTried + 1);
        return true;
    }

    // No answer anywhere: keep the last address it confirmed. A later read tries them all again.
    xactSetAddress(xactAddressConfirmed);
    return false;
}

// A read is only complete when every field it covered answered. A field that timed out keeps
// its old cached value (0 after discovery), which must not be shown or compared against as if it
// were the servo's setting. Firmware Version is the exception: older servos don't answer it, and
// then the extended fields are simply not read.
static void xactFinishRead(uint8_t servoIndex)
{
    if (xactTryNextAddress(servoIndex)) {
        return;
    }

    uint16_t required = 0;
    for (uint8_t i = 0; i < xactReadTotalParamCount(servoIndex); i++) {
        if (xactReadFieldIdAt(i) != XACT_FIELD_FIRMWARE_VERSION) {
            required |= (1U << i);
        }
    }

    const bool complete = (xactServos[servoIndex].answeredFields & required) == required;
    xactServos[servoIndex].paramsReady = complete;
    xactServos[servoIndex].paramsReadFailed = !complete;

    // The read-back after a save: did the servo take every value?
    if (xactSaveState == XACT_SAVE_VERIFYING && servoIndex == xactSaveServoIndex) {
        const int field = complete ?
            xactFirstDifferentField(&xactSaveParams, &xactServoParams[servoIndex]) : XACT_SAVE_NO_ANSWER;
        xactSaveState = (field < 0) ? XACT_SAVE_OK : XACT_SAVE_FAILED;
        xactSaveFailedField = (field < 0) ? 0 : field;
    }
}

// Move past the current field (whether it was actually answered or timed out) and either start
// reading the next one, jump to another discovered servo that hasn't been read yet, or mark
// idle. Shared by the success path (fbusXactNotifyResponse) and the per-field timeout path in
// fbusXactProcessQueue.
static void xactAdvanceReadField(void)
{
    xactReadParamIndex++;

    if (xactReadParamIndex < xactReadTotalParamCount(xactReadServoIndex)) {
        xactReadState = XACT_READ_STATE_READING;
        return;
    }

    xactFinishRead(xactReadServoIndex);

    // Keep going: read any other discovered servo that hasn't been read yet, so the servo
    // list can show identifying details (e.g. Channel) for every servo found, not just
    // whichever one happens to be selected. A servo whose read failed is left for an explicit
    // retry, so an unresponsive servo can't hold the downlink slot from telemetry polling.
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (!xactServos[i].paramsReady && !xactServos[i].paramsReadFailed) {
            xactStartRead(i);
            return;
        }
    }

    xactReadState = XACT_READ_STATE_COMPLETE;
}

// Helper function to fill physical ID check bits
static void xactPhyIDFillCheckBits(uint8_t *phyIDByte)
{
    *phyIDByte |= (fbusGetBit(*phyIDByte, 0) ^ fbusGetBit(*phyIDByte, 1) ^ fbusGetBit(*phyIDByte, 2)) << 5;
    *phyIDByte |= (fbusGetBit(*phyIDByte, 2) ^ fbusGetBit(*phyIDByte, 3) ^ fbusGetBit(*phyIDByte, 4)) << 6;
    *phyIDByte |= (fbusGetBit(*phyIDByte, 0) ^ fbusGetBit(*phyIDByte, 2) ^ fbusGetBit(*phyIDByte, 4)) << 7;
}

// Initialize XACT servo module
void fbusXactInit(void)
{
    xactInitialized = true;
    xactQueueHead = 0;
    xactQueueTail = 0;
    xactQueueCount = 0;
    memset(xactQueue, 0, sizeof(xactQueue));
    memset(xactServos, 0, sizeof(xactServos));
    memset(xactServoParams, 0, sizeof(xactServoParams));
    xactServoCount = 0;
    xactReadState = XACT_READ_STATE_IDLE;
    xactWriteState = XACT_WRITE_SEND;
    xactSaveState = XACT_SAVE_IDLE;
    xactSaveAborted = false;
}

// Clear all discovered XACT servos
void fbusXactClearDiscoveredServos(void)
{
    memset(xactServos, 0, sizeof(xactServos));
    memset(xactServoParams, 0, sizeof(xactServoParams));
    xactServoCount = 0;
    xactReadState = XACT_READ_STATE_IDLE;
    xactSaveAborted = false;
    // A save being written is not cut short: MSP_SET_XACT_SCAN waits for fbusXactIsSaving().
    // Any other save state refers to the servos just cleared.
    if (xactSaveState != XACT_SAVE_WRITING) {
        xactSaveState = XACT_SAVE_IDLE;
    }

    // Restart FBUS master sensor discovery so it re-scans physical IDs
    fbusMasterStartDiscovery();
}

// Track an XACT servo (called when servo data is received)
void fbusXactTrackServo(uint8_t phyID, uint16_t appId, timeUs_t currentTimeUs)
{
    // Check if this servo is already tracked
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            // A different App ID showing up for a Physical ID we already track means two
            // servos are answering the same bus address -- flag it rather than silently
            // overwriting one servo's identity with the other's.
            // While this servo's save is written, or it is looked for after a stopped one, it may
            // answer with its old or its new App ID; any other App ID is a second servo.
            const bool beingSaved = (xactSaveState == XACT_SAVE_WRITING || xactSaveAborted) &&
                xactSaveServoIndex == i;
            const bool expected = beingSaved && (appId == xactSaveOldAppId || appId == xactSaveAppId);
            if (xactServos[i].appId != appId && !expected) {
                xactServos[i].appIdConflict = true;
            }
            xactServos[i].appId = appId;
            xactServos[i].lastSeenUs = currentTimeUs;
            return;
        }
    }

    // The master keeps polling a renamed servo's old Physical ID until the next scan, and the
    // servo answers there until the rename reaches it. Those frames must not add a second entry
    // with the same App ID, which would block every later save as a duplicate.
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].renamed && xactServos[i].previousPhyID == phyID) {
            return;
        }
    }

    // Add new servo if space available
    if (xactServoCount < XACT_MAX_SERVOS) {
        xactServos[xactServoCount].phyID = phyID;
        xactServos[xactServoCount].appId = appId;
        xactServos[xactServoCount].lastSeenUs = currentTimeUs;
        xactServos[xactServoCount].paramsReady = false;
        xactServos[xactServoCount].paramsReadFailed = false;
        xactServos[xactServoCount].answeredFields = 0;
        xactServos[xactServoCount].appIdConflict = false;
        xactServos[xactServoCount].renamed = false;
        const uint8_t newServoIndex = xactServoCount;
        xactServoCount++;

        // Opportunistically read every discovered servo's parameters in the background (not
        // just whichever one gets selected) so the GUI's servo list can show identifying
        // details like Channel for all of them. Only start immediately if the read pipeline
        // is free -- if it's already busy reading a different servo, xactAdvanceReadField()
        // picks this one up as soon as that one finishes.
        if (xactReadState == XACT_READ_STATE_IDLE || xactReadState == XACT_READ_STATE_COMPLETE) {
            xactStartRead(newServoIndex);
        }
    }
}

// Start a new sensor discovery phase
void fbusXactStartSensorDiscovery(void)
{
    // Clear existing discovered XACT servos and restart FBUS master scanning
    fbusXactClearDiscoveredServos();
}

// Queue a write to phyID/appId; the servo answers on ackPhyID/ackAppId afterwards
static void xactQueueWrite(uint8_t phyID, uint16_t appId, uint8_t fieldId, uint16_t data,
                           uint8_t ackPhyID, uint16_t ackAppId)
{
    // A save fits by construction (XACT_SAVE_MAX_WRITES), and only one is queued at a time
    if (xactQueueCount >= XACT_QUEUE_SIZE) {
        return;
    }

    xactServoParam_t *item = &xactQueue[xactQueueTail];
    item->phyID = phyID;
    item->fieldId = fieldId;
    item->appId = appId;
    item->data = data;
    item->ackPhyID = ackPhyID;
    item->ackAppId = ackAppId;

    xactQueueTail = (xactQueueTail + 1) % XACT_QUEUE_SIZE;
    xactQueueCount++;
}

// A write to the servo's current address, which it keeps
static void xactQueueFieldWrite(uint8_t phyID, uint16_t appId, uint8_t fieldId, uint16_t data)
{
    xactQueueWrite(phyID, appId, fieldId, data, phyID, appId);
}

static void xactFillDownlink(fbusMasterDownlink_t *downlink, uint8_t phyID, uint8_t prim,
                             uint16_t appId, uint8_t fieldId, uint16_t data)
{
    downlink->length = FBUS_DOWNLINK_PAYLOAD_SIZE;
    downlink->phyID = phyID;
    downlink->prim = prim;
    downlink->appId = appId;
    downlink->data[0] = fieldId;
    downlink->data[1] = data & 0xFF;
    downlink->data[2] = (data >> 8) & 0xFF;
    downlink->data[3] = 0;

    xactPhyIDFillCheckBits(&downlink->phyID);
    downlink->crc = frskyCheckSum((uint8_t *)&downlink->phyID, FBUS_DOWNLINK_PAYLOAD_SIZE);
}

// Another discovered servo has the App ID the save moves the servo to
static bool xactSaveAppIdTaken(void)
{
    if (xactSaveAppId == xactSaveOldAppId) {
        return false;
    }
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (i != xactSaveServoIndex && xactServos[i].appId == xactSaveAppId) {
            return true;
        }
    }
    return false;
}

// Drops the rest of the save. The servo is read again, so the cached values are what it has: at
// the last address it confirmed, then at those that unanswered writes may have given it.
static void xactAbortSave(void)
{
    xactQueueHead = 0;
    xactQueueTail = 0;
    xactQueueCount = 0;
    xactWriteState = XACT_WRITE_SEND;
    xactSaveState = XACT_SAVE_FAILED;
    xactSaveFailedField = XACT_FIELD_APP_ID_BASE;
    if (xactSaveServoIndex < xactServoCount) {
        // If it took the App ID the other servo has, they share it now, which the duplicate
        // App ID check reports and every later save refuses
        xactSaveAborted = true;
        xactSetAddress(xactAddressConfirmed);
        xactStartRead(xactSaveServoIndex);
    }
}

// The address the servo has once it took this write
static xactAddress_e xactAddressAfter(const xactServoParam_t *item)
{
    switch (item->fieldId) {
        case XACT_FIELD_APP_ID_BASE:
            return XACT_ADDRESS_NEW_APP_ID;
        case XACT_FIELD_PHYSICAL_ID:
            return XACT_ADDRESS_NEW_BOTH;
        default:
            return XACT_ADDRESS_OLD;
    }
}

// The next frame of the save in progress: a write, a poll for its answer, or nothing while the
// servo settles after the flash save. Starts the read-back when it has settled.
static bool xactProcessWrites(fbusMasterDownlink_t *downlink)
{
    if (xactWriteState == XACT_WRITE_SETTLE) {
        if (cmpTimeUs(micros(), xactWriteStartUs) < XACT_FLASH_SETTLE_US) {
            return false;
        }
        xactWriteState = XACT_WRITE_SEND;
        // The servo list was cleared while the save was written: nothing to compare against
        if (xactSaveServoIndex >= xactServoCount) {
            xactSaveState = XACT_SAVE_IDLE;
            return false;
        }
        // Read the servo back at the address it has now
        xactSaveState = XACT_SAVE_VERIFYING;
        // A conflict seen during the save stays: only the old and new App ID were expected
        xactServos[xactSaveServoIndex].appId = xactSaveAppId;
        xactStartRead(xactSaveServoIndex);
        return false;
    }

    if (xactQueueCount == 0) {
        return false;
    }

    const xactServoParam_t *item = &xactQueue[xactQueueHead];

    if (xactWriteState == XACT_WRITE_WAIT_ACK) {
        const bool timedOut = cmpTimeUs(micros(), xactWriteStartUs) > XACT_WRITE_ACK_TIMEOUT_US;

        if (!xactWriteAcked && timedOut && xactWriteAttempts < XACT_WRITE_ATTEMPTS) {
            // No answer: send the write again
            xactWriteState = XACT_WRITE_SEND;
        } else if (xactWriteAcked || timedOut) {
            // Done with this write, answered or not; the read-back has the last word
            if (xactWriteAcked) {
                xactAddressConfirmed = MAX(xactAddressConfirmed, xactAddressAfter(item));
            }
            xactQueueHead = (xactQueueHead + 1) % XACT_QUEUE_SIZE;
            xactQueueCount--;
            xactWriteState = XACT_WRITE_SEND;

            if (xactQueueCount == 0) {
                xactWriteState = XACT_WRITE_SETTLE;
                xactWriteStartUs = micros();
                return false;
            }
            item = &xactQueue[xactQueueHead];
            xactWriteAttempts = 0;
        } else {
            xactFillDownlink(downlink, item->ackPhyID, FBUS_FRAME_ID_DATA, item->ackAppId, 0, 0);
            return true;
        }
    }

    // A servo found during the save that already has the new App ID would act on the writes
    // sent to it: stop before either reaches the bus
    if (xactSaveAppIdTaken() && (item->appId == xactSaveAppId || item->ackAppId == xactSaveAppId)) {
        xactAbortSave();
        return false;
    }

    // XACT_WRITE_SEND
    xactAddressSent = MAX(xactAddressSent, xactAddressAfter(item));
    xactFillDownlink(downlink, item->phyID, XACT_FRAME_TYPE_WRITE, item->appId, item->fieldId, item->data);
    xactWriteAcked = false;
    xactWriteAttempts++;
    xactWriteStartUs = micros();
    xactWriteState = XACT_WRITE_WAIT_ACK;
    return true;
}

// Get the number of discovered XACT servos
uint8_t fbusXactGetDiscoveredServoCount(void)
{
    return xactServoCount;
}

// Get a discovered XACT servo physical ID by index
uint8_t fbusXactGetDiscoveredServoPhyID(uint8_t index)
{
    if (index >= xactServoCount) {
        return 0;
    }
    return xactServos[index].phyID;
}

// Check if XACT module is initialized
bool fbusXactIsInitialized(void)
{
    return xactInitialized;
}

// Process XACT servo programming queue (called from FBUS master update)
// Frame format: Length PhysID PRIM FIELDID APPID2 APPID1 DATA1 CRC
bool fbusXactProcessQueue(fbusMasterDownlink_t *downlink)
{
    if (!xactInitialized) {
        return false;
    }

    // No XACT traffic while armed: writes queued just before arming and background reads wait
    // until disarm, and the downlink slot stays with telemetry polling. A read waiting for its
    // answer is sent again after disarm rather than timing out and being skipped.
    if (ARMING_FLAG(ARMED)) {
        if (xactReadState == XACT_READ_STATE_WAIT_POLL) {
            xactReadState = XACT_READ_STATE_READING;
        }
        if (xactWriteState == XACT_WRITE_WAIT_ACK) {
            xactWriteState = XACT_WRITE_SEND;
            xactWriteAttempts = 0;
        }
        return false;
    }

    // A save goes first: background reads are paused while it is written
    if (xactSaveState == XACT_SAVE_WRITING) {
        return xactProcessWrites(downlink);
    }

    // Get servo pointer for both read and poll operations
    xactServo_t *servo = (xactServoCount > 0) ? &xactServos[xactReadServoIndex] : NULL;

    // Priority 1: Check if we need to send 0x10 poll frame after 0x30 read
    if (xactReadState == XACT_READ_STATE_WAIT_POLL && servo != NULL) {
        // This field hasn't answered in time -- skip it (leaving its cached value at whatever
        // it already was, typically 0) and move on rather than blocking every later field. The
        // servo is then not marked ready at the end of the read, see xactFinishRead().
        if (cmpTimeUs(micros(), xactFieldReadStartUs) > XACT_FIELD_READ_TIMEOUT_US) {
            xactAdvanceReadField();
            return false;
        }

        // Send 0x10 DATA frame to poll for the response
        downlink->length = 0x08;
        downlink->phyID = xactLastReadPhyID;
        downlink->prim = FBUS_FRAME_ID_DATA;  // 0x10 to poll for response
        downlink->appId = servo->appId;       // Include servo App ID
        downlink->data[0] = 0;
        downlink->data[1] = 0;
        downlink->data[2] = 0;
        downlink->data[3] = 0;

        xactPhyIDFillCheckBits(&downlink->phyID);
        uint8_t crc = frskyCheckSum((uint8_t *)&downlink->phyID, 0x08);
        downlink->crc = crc;

        // Stay in WAIT_POLL state - will be advanced by fbusXactNotifyResponse()

        return true;
    }

    // Priority 2: Check if we need to read parameters
    if (xactReadState == XACT_READ_STATE_READING && servo != NULL) {
        if (xactReadParamIndex < xactReadTotalParamCount(xactReadServoIndex)) {
            // Send READ command for next parameter
            uint8_t fieldId = xactReadFieldIdAt(xactReadParamIndex);

            downlink->length = 0x08;
            downlink->phyID = servo->phyID;
            downlink->prim = XACT_FRAME_TYPE_READ;  // 0x30 for read
            downlink->appId = servo->appId;         // Use appId field for App ID
            downlink->data[0] = fieldId;            // Field ID in data[0]
            downlink->data[1] = 0;                  // Unused
            downlink->data[2] = 0;                  // Unused for read
            downlink->data[3] = 0;                  // Unused

            xactPhyIDFillCheckBits(&downlink->phyID);
            uint8_t crc = frskyCheckSum((uint8_t *)&downlink->phyID, 0x08);
            downlink->crc = crc;

            // Save the physical ID and field ID for the next poll frame
            xactLastReadPhyID = servo->phyID;
            xactLastReadFieldId = fieldId;
            xactFieldReadStartUs = micros();

            // Transition to wait for poll state (don't increment param index yet)
            xactReadState = XACT_READ_STATE_WAIT_POLL;

            return true;
        }
    }

    return false;
}

// Get queue count (for monitoring)
uint8_t fbusXactGetQueueCount(void)
{
    return xactQueueCount;
}

// Get servo parameters for a specific physical ID
bool fbusXactGetServoParams(uint8_t phyID, xactServoParams_t *params)
{
    if (!xactInitialized || params == NULL) {
        return false;
    }

    // Find the servo by physical ID
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            // Copy the stored parameters
            memcpy(params, &xactServoParams[i], sizeof(xactServoParams_t));
            return true;
        }
    }

    return false;
}

// Check whether a full parameter read has completed for a discovered servo
bool fbusXactIsServoParamsReady(uint8_t phyID)
{
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            return xactServos[i].paramsReady;
        }
    }

    return false;
}

// Check whether this Physical ID has reported more than one App ID (see fbus_xact.h)
bool fbusXactHasServoConflict(uint8_t phyID)
{
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            return xactServos[i].appIdConflict;
        }
    }

    return false;
}

// Check whether another discovered servo (different Physical ID) shares this one's App ID
// (see fbus_xact.h for why this matters)
bool fbusXactHasDuplicateAppId(uint8_t phyID)
{
    uint16_t appId = 0;
    bool found = false;

    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            appId = xactServos[i].appId;
            found = true;
            break;
        }
    }

    if (!found) {
        return false;
    }

    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID != phyID && xactServos[i].appId == appId) {
            return true;
        }
    }

    return false;
}

// (Re)start a full parameter read for an already-discovered servo
bool fbusXactRequestParamsRead(uint8_t phyID)
{
    if (!xactInitialized) {
        return false;
    }

    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            // The read-back of a save keeps the reader until it is done, so requests for other
            // servos can not hold the save in VERIFYING. That servo is read after it: the reads
            // that follow take every servo not read yet (xactAdvanceReadField()).
            if (xactSaveState == XACT_SAVE_VERIFYING && i != xactSaveServoIndex) {
                xactServos[i].paramsReadFailed = false;
                return true;
            }

            // Don't restart a read that's already in flight for this same servo
            const bool alreadyReadingThisServo = (xactReadServoIndex == i) &&
                (xactReadState == XACT_READ_STATE_READING || xactReadState == XACT_READ_STATE_WAIT_POLL);

            if (!alreadyReadingThisServo) {
                xactStartRead(i);
            }

            return true;
        }
    }

    return false;
}

// Set a specific servo parameter field (stores value from read response)
bool fbusXactSetServoParam(uint8_t phyID, uint8_t fieldId, uint16_t appId, uint16_t data)
{
    UNUSED(appId);
    if (!xactInitialized) {
        return false;
    }

    // Find the servo by physical ID
    int8_t servoIndex = -1;
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            servoIndex = i;
            break;
        }
    }

    if (servoIndex < 0) {
        return false;
    }

    // Update the parameter in storage based on field ID
    xactServoParams_t *params = &xactServoParams[servoIndex];
    switch (fieldId) {
        case XACT_FIELD_PHYSICAL_ID:
            params->physicalId = data;
            break;
        case XACT_FIELD_APP_ID_BASE:
            params->appIdOffset = (uint8_t)data;
            break;
        case XACT_FIELD_DATA_RATE:
            params->dataRate = (uint16_t)data;
            break;
        case XACT_FIELD_RANGE:
            params->range = (uint8_t)data;
            break;
        case XACT_FIELD_DIRECTION:
            params->direction = (uint8_t)data;
            break;
        case XACT_FIELD_PULSE_TYPE:
            params->pulseType = (uint8_t)data;
            break;
        case XACT_FIELD_CHANNEL:
            params->channel = (uint8_t)data;
            break;
        case XACT_FIELD_CENTER:
            params->center = (int8_t)data;
            break;
        case XACT_FIELD_HOLDING_STRENGTH:
            params->holdingStrength = (uint8_t)data;
            break;
        case XACT_FIELD_OPERATION_SMOOTHING:
            params->operationSmoothing = (uint8_t)data;
            break;
        case XACT_FIELD_DEADBAND:
            params->deadband = (uint8_t)data;
            break;
        case XACT_FIELD_FIRMWARE_VERSION:
            params->firmwareVersion = (uint8_t)data;
            params->hasExtendedParams = (params->firmwareVersion >= XACT_SERIES65_MIN_FIRMWARE);
            break;
        case XACT_FIELD_WORKING_MODE:
            params->workingMode = (uint8_t)data;
            break;
        case XACT_FIELD_MAX_ANGLE:
            params->maxAngle = (uint16_t)data;
            break;
        default:
            return false;
    }

    // Only store the value; writes are queued by fbusXactCompareAndWriteParams()
    return true;
}

// Compare and write all parameters if different from cache
bool fbusXactCompareAndWriteParams(uint8_t phyID, const xactServoParams_t *newParams)
{
    if (!xactInitialized || newParams == NULL) {
        return false;
    }

    // One save at a time: the next waits until this one is read back
    if (fbusXactIsSaving()) {
        return false;
    }

    // Refuse values outside the ranges the servo accepts. A Physical ID above 31 would overlap
    // the check bits of the address byte, and an App ID offset above 15 moves the servo out of
    // the XACT App ID range.
    if (newParams->physicalId > XACT_PHYSICAL_ID_MAX ||
        newParams->appIdOffset > FBUS_SERVO_DATA_END - FBUS_SERVO_DATA_BASE) {
        return false;
    }

    // Find the servo by physical ID
    int8_t servoIndex = -1;
    for (uint8_t i = 0; i < xactServoCount; i++) {
        if (xactServos[i].phyID == phyID) {
            servoIndex = i;
            break;
        }
    }

    // The cache is only compared against once a full read has completed. Before that it holds
    // zeros, so every field would count as changed.
    if (servoIndex < 0 || !xactServos[servoIndex].paramsReady) {
        return false;
    }

    // XACT write commands are addressed by App ID, not exclusively by Physical ID -- real
    // hardware testing confirmed that two servos sharing an App ID BOTH act on a write meant
    // for just one of them, regardless of their (different) Physical IDs. That includes a
    // write changing the App ID: every servo sharing it would take the new one, and the
    // duplicate would never clear. Refuse every write until only one servo has this App ID.
    if (fbusXactHasDuplicateAppId(phyID)) {
        return false;
    }

    xactServoParams_t *cachedParams = &xactServoParams[servoIndex];

    // Refuse to rename onto a Physical ID another discovered servo already has: the two would
    // collide on the bus
    const bool renaming = cachedParams->physicalId != newParams->physicalId;
    if (renaming) {
        for (uint8_t i = 0; i < xactServoCount; i++) {
            if (i != (uint8_t)servoIndex && xactServos[i].phyID == newParams->physicalId) {
                return false;
            }
        }
    }

    // Refuse to move onto an App ID another discovered servo has: the two would share it, and
    // the rename after it, sent to the new App ID, would readdress the other servo too
    if (cachedParams->appIdOffset != newParams->appIdOffset) {
        const uint16_t targetAppId = FBUS_SERVO_DATA_BASE + newParams->appIdOffset;
        for (uint8_t i = 0; i < xactServoCount; i++) {
            if (i != (uint8_t)servoIndex && xactServos[i].appId == targetAppId) {
                return false;
            }
        }
    }

    // Every field but the servo's own address goes to the address it answers on now, the
    // same one the duplicate check above tested
    const uint8_t oldPhyID = phyID;
    const uint16_t oldAppId = xactServos[servoIndex].appId;
    bool hasChanges = false;

    if (cachedParams->dataRate != newParams->dataRate) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_DATA_RATE, newParams->dataRate);
        cachedParams->dataRate = newParams->dataRate;
        hasChanges = true;
    }

    if (cachedParams->range != newParams->range) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_RANGE, newParams->range);
        cachedParams->range = newParams->range;
        hasChanges = true;
    }

    if (cachedParams->direction != newParams->direction) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_DIRECTION, newParams->direction);
        cachedParams->direction = newParams->direction;
        hasChanges = true;
    }

    if (cachedParams->pulseType != newParams->pulseType) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_PULSE_TYPE, newParams->pulseType);
        cachedParams->pulseType = newParams->pulseType;
        hasChanges = true;
    }

    if (cachedParams->channel != newParams->channel) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_CHANNEL, newParams->channel);
        cachedParams->channel = newParams->channel;
        hasChanges = true;
    }

    if (cachedParams->center != newParams->center) {
        // (uint16_t)(uint8_t) round-trips a negative int8_t through the wire's single data
        // byte correctly -- only the low byte is sent.
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_CENTER, (uint16_t)(uint8_t)newParams->center);
        cachedParams->center = newParams->center;
        hasChanges = true;
    }

    if (cachedParams->holdingStrength != newParams->holdingStrength) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_HOLDING_STRENGTH, newParams->holdingStrength);
        cachedParams->holdingStrength = newParams->holdingStrength;
        // FrSky's own tool always re-pins the paired 0x12 field to 10 whenever Holding
        // Strength changes; mirror that exactly rather than exposing 0x12 as its own field.
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_HOLDING_STRENGTH_COMPANION, 10);
        hasChanges = true;
    }

    if (cachedParams->operationSmoothing != newParams->operationSmoothing) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_OPERATION_SMOOTHING, newParams->operationSmoothing);
        cachedParams->operationSmoothing = newParams->operationSmoothing;
        hasChanges = true;
    }

    if (cachedParams->deadband != newParams->deadband) {
        xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_DEADBAND, newParams->deadband);
        cachedParams->deadband = newParams->deadband;
        hasChanges = true;
    }

    // Working Mode/Max Angle only exist on "series 65"+ servos -- never write them to a servo
    // that hasn't reported that it supports them.
    if (cachedParams->hasExtendedParams) {
        if (cachedParams->workingMode != newParams->workingMode) {
            xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_WORKING_MODE, newParams->workingMode);
            cachedParams->workingMode = newParams->workingMode;
            hasChanges = true;
        }

        if (cachedParams->maxAngle != newParams->maxAngle) {
            xactQueueFieldWrite(oldPhyID, oldAppId, XACT_FIELD_MAX_ANGLE, newParams->maxAngle);
            cachedParams->maxAngle = newParams->maxAngle;
            hasChanges = true;
        }
    }

    // The servo's own address last, so every write above reaches it at the address it answers
    // on now. App ID first, sent to the old address; the servo then answers with the new one.
    uint16_t newAppId = oldAppId;
    if (cachedParams->appIdOffset != newParams->appIdOffset) {
        newAppId = FBUS_SERVO_DATA_BASE + newParams->appIdOffset;
        // checked before anything is queued, see the App ID check above
        xactQueueWrite(oldPhyID, oldAppId, XACT_FIELD_APP_ID_BASE, newParams->appIdOffset, oldPhyID, newAppId);
        cachedParams->appIdOffset = newParams->appIdOffset;
        hasChanges = true;
    }

    uint8_t newPhyID = oldPhyID;
    if (renaming) {
        newPhyID = newParams->physicalId;
        xactQueueWrite(oldPhyID, newAppId, XACT_FIELD_PHYSICAL_ID, newPhyID, newPhyID, newAppId);
        cachedParams->physicalId = newPhyID;
        // Keep the tracking key (which the discovery list and every lookup by Physical ID use)
        // in step with the rename, so the servo shows under its new ID at once. Telemetry from
        // the old ID still belongs to it until the next scan, see fbusXactTrackServo().
        if (!xactServos[servoIndex].renamed) {
            xactServos[servoIndex].renamed = true;
            xactServos[servoIndex].previousPhyID = oldPhyID;
        }
        xactServos[servoIndex].phyID = newPhyID;
        hasChanges = true;
    }

    xactSaveServoIndex = servoIndex;
    xactSaveParams = *cachedParams;
    xactSaveAppId = newAppId;
    xactSaveOldAppId = oldAppId;
    xactSaveOldPhyID = oldPhyID;
    xactAddressConfirmed = XACT_ADDRESS_OLD;
    xactAddressSent = XACT_ADDRESS_OLD;
    xactSaveAborted = false;

    if (!hasChanges) {
        // Nothing to change is not an error: the servo already has these values
        xactSaveState = XACT_SAVE_OK;
        return true;
    }

    // Commit to flash using FrSky's own two-step sequence: prime with 0x15=7, then save
    xactQueueFieldWrite(newPhyID, newAppId, XACT_FIELD_SAVE_PRIME, 7);
    xactQueueFieldWrite(newPhyID, newAppId, XACT_FIELD_WRITE_FLASH, 0);

    // Pause a background read of any servo; it is picked up again after the read-back
    if (xactReadState == XACT_READ_STATE_READING || xactReadState == XACT_READ_STATE_WAIT_POLL) {
        xactServos[xactReadServoIndex].paramsReady = false;
        xactServos[xactReadServoIndex].paramsReadFailed = false;
        xactReadState = XACT_READ_STATE_IDLE;
    }

    xactWriteState = XACT_WRITE_SEND;
    xactWriteAttempts = 0;
    xactSaveState = XACT_SAVE_WRITING;

    return true;
}

bool fbusXactIsSaving(void)
{
    return xactSaveState == XACT_SAVE_WRITING || xactSaveState == XACT_SAVE_VERIFYING;
}

xactSaveState_e fbusXactGetSaveState(uint8_t phyID, uint8_t *failedField)
{
    if (failedField) {
        *failedField = 0;
    }

    if (xactSaveState == XACT_SAVE_IDLE || xactSaveServoIndex >= xactServoCount ||
        xactServos[xactSaveServoIndex].phyID != phyID) {
        return XACT_SAVE_IDLE;
    }

    if (failedField && xactSaveState == XACT_SAVE_FAILED) {
        *failedField = xactSaveFailedField;
    }
    return xactSaveState;
}

// Check if XACT is currently busy (reading or writing)
bool fbusXactIsBusy(void)
{
    if (!xactInitialized) {
        return false;
    }

    // XACT is busy while it reads parameters, waits for a read answer, or writes a save
    // (including the settle time before the read-back)
    return (xactReadState == XACT_READ_STATE_READING ||
            xactReadState == XACT_READ_STATE_WAIT_POLL ||
            xactSaveState == XACT_SAVE_WRITING);
}

// Notify that a response was received for the current read operation
void fbusXactNotifyResponse(uint8_t phyID, uint8_t fieldId)
{
    if (!xactInitialized) {
        return;
    }

    // The answer to the write at the head of the queue. A write that changes the servo's
    // address may be answered at the old or the new one.
    if (xactSaveState == XACT_SAVE_WRITING && xactWriteState == XACT_WRITE_WAIT_ACK && xactQueueCount > 0) {
        const xactServoParam_t *item = &xactQueue[xactQueueHead];
        if (fieldId == item->fieldId && (phyID == item->phyID || phyID == item->ackPhyID)) {
            xactWriteAcked = true;
        }
        return;
    }

    // Only process if we're waiting for a response
    if (xactReadState != XACT_READ_STATE_WAIT_POLL) {
        return;
    }

    // Verify this response matches what we're waiting for
    if (phyID != xactLastReadPhyID || fieldId != xactLastReadFieldId) {
        return;
    }

    xactServos[xactReadServoIndex].answeredFields |= (1U << xactReadParamIndex);
    xactAdvanceReadField();
}
