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
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "common/utils.h"
#include "pg/pg.h"
#include "pg/fbus_master.h"

#include "drivers/fbus_master.h"
#include "drivers/fbus_xact.h"
#include "fc/runtime_config.h"

uint8_t armingFlags;

static timeUs_t testTimeUs = 1000;
timeUs_t micros(void) { return testTimeUs; }

static int discoveryStarts;
void fbusMasterStartDiscovery(void) { discoveryStarts++; }
}

// One XACT servo on the line. It takes reads and writes at its own Physical ID and App ID, and
// answers the data poll that follows one with the field asked for.
struct SimServo {
    uint16_t values[256] = {};
    bool present = true;        // answers at all
    bool ackWrites = true;      // answers the poll after a write
    int loseWritesOf = -1;      // writes of this field do not reach it
    int ignoreField = -1;       // a field whose writes it does not take
    bool silentAfterFlash = false;
    int pendingField = -1;
    int writes[256] = {};

    uint8_t phy() const { return values[XACT_FIELD_PHYSICAL_ID]; }
    uint16_t appId() const { return FBUS_SERVO_DATA_BASE + values[XACT_FIELD_APP_ID_BASE]; }

    void receive(const fbusMasterDownlink_t &frame)
    {
        if (!present || (frame.phyID & 0x1F) != phy()) {
            return;
        }

        const uint8_t field = frame.data[0];
        switch (frame.prim) {
        case XACT_FRAME_TYPE_READ:
            if (frame.appId == appId()) {
                pendingField = field;
            }
            break;
        case XACT_FRAME_TYPE_WRITE:
            if (field == loseWritesOf) {
                break;
            }
            if (frame.appId == appId()) {
                writes[field]++;
                if (field != ignoreField) {
                    values[field] = frame.data[1] | (frame.data[2] << 8);
                }
                pendingField = ackWrites ? field : -1;
                if (field == XACT_FIELD_WRITE_FLASH && silentAfterFlash) {
                    present = false;
                }
            }
            break;
        case 0x10:
            if (pendingField >= 0) {
                // the answer, as fbus_master.c passes it on from the UART
                const uint8_t answerField = pendingField;
                pendingField = -1;
                fbusXactSetServoParam(phy(), answerField, appId(), values[answerField]);
                fbusXactNotifyResponse(phy(), answerField);
            }
            break;
        }
    }
};

class FbusXactTest : public ::testing::Test {
protected:
    std::vector<SimServo> servos;
    std::vector<fbusMasterDownlink_t> sent;

    void SetUp() override
    {
        testTimeUs = 1000;
        armingFlags = 0;
        discoveryStarts = 0;
        servos.reserve(8);   // the tests keep references to the servos
        fbusXactInit();
    }

    SimServo &addServo(uint8_t phy, uint8_t appOffset, uint8_t firmware = 30)
    {
        SimServo servo;
        servo.values[XACT_FIELD_PHYSICAL_ID] = phy;
        servo.values[XACT_FIELD_APP_ID_BASE] = appOffset;
        servo.values[XACT_FIELD_FIRMWARE_VERSION] = firmware;
        servo.values[XACT_FIELD_DATA_RATE] = 20;
        servo.values[XACT_FIELD_RANGE] = 0;
        servo.values[XACT_FIELD_DIRECTION] = 0;
        servo.values[XACT_FIELD_PULSE_TYPE] = 0;
        servo.values[XACT_FIELD_CHANNEL] = 2;
        servo.values[XACT_FIELD_CENTER] = 0;
        servo.values[XACT_FIELD_HOLDING_STRENGTH] = 10;
        servo.values[XACT_FIELD_OPERATION_SMOOTHING] = 5;
        servo.values[XACT_FIELD_DEADBAND] = 1;
        servo.values[XACT_FIELD_WORKING_MODE] = 0;
        servo.values[XACT_FIELD_MAX_ANGLE] = 180;
        servos.push_back(servo);
        return servos.back();
    }

    // One downlink slot, every 2 ms as at a 500 Hz frame rate
    bool step()
    {
        testTimeUs += 2000;
        fbusMasterDownlink_t frame = {};
        if (!fbusXactIsBusy() || !fbusXactProcessQueue(&frame)) {
            return false;
        }
        sent.push_back(frame);
        for (auto &servo : servos) {
            servo.receive(frame);
        }
        return true;
    }

    void run(int steps = 2000)
    {
        for (int i = 0; i < steps; i++) {
            step();
        }
    }

    // Discover a servo by its telemetry and let the background read finish
    void discover(uint8_t phy)
    {
        for (auto &servo : servos) {
            if (servo.phy() == phy) {
                fbusXactTrackServo(phy, servo.appId(), testTimeUs);
            }
        }
        run();
    }

    xactServoParams_t paramsOf(uint8_t phy)
    {
        xactServoParams_t params;
        EXPECT_TRUE(fbusXactGetServoParams(phy, &params));
        return params;
    }

    void runSave()
    {
        sent.clear();
        run();
    }

    int framesWith(uint8_t prim, uint8_t field)
    {
        int count = 0;
        for (const auto &frame : sent) {
            if (frame.prim == prim && frame.data[0] == field) {
                count++;
            }
        }
        return count;
    }
};

TEST_F(FbusXactTest, ReadsTheServoAfterDiscovery)
{
    addServo(5, 3);
    discover(5);

    EXPECT_TRUE(fbusXactIsServoParamsReady(5));
    const xactServoParams_t params = paramsOf(5);
    EXPECT_EQ(5, params.physicalId);
    EXPECT_EQ(3, params.appIdOffset);
    EXPECT_EQ(20, params.dataRate);
    EXPECT_EQ(2, params.channel);
    EXPECT_FALSE(params.hasExtendedParams);
    EXPECT_FALSE(fbusXactIsBusy());
}

TEST_F(FbusXactTest, SaveWritesOnlyTheChangedFieldsAndVerifies)
{
    SimServo &servo = addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.range = 2;
    params.center = -5;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    EXPECT_EQ(XACT_SAVE_WRITING, fbusXactGetSaveState(5, NULL));
    EXPECT_TRUE(fbusXactIsSaving());

    runSave();

    uint8_t failedField = 0x55;
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(5, &failedField));
    EXPECT_EQ(0, failedField);
    EXPECT_FALSE(fbusXactIsSaving());

    EXPECT_EQ(1, servo.writes[XACT_FIELD_RANGE]);
    EXPECT_EQ(1, servo.writes[XACT_FIELD_CENTER]);
    EXPECT_EQ(1, servo.writes[XACT_FIELD_SAVE_PRIME]);
    EXPECT_EQ(1, servo.writes[XACT_FIELD_WRITE_FLASH]);
    EXPECT_EQ(0, servo.writes[XACT_FIELD_DIRECTION]);
    EXPECT_EQ(0, servo.writes[XACT_FIELD_PHYSICAL_ID]);
    EXPECT_EQ(0, servo.writes[XACT_FIELD_APP_ID_BASE]);
    EXPECT_EQ(7, servo.values[XACT_FIELD_SAVE_PRIME]);

    EXPECT_EQ(2, servo.values[XACT_FIELD_RANGE]);
    EXPECT_EQ(-5, paramsOf(5).center);
}

TEST_F(FbusXactTest, EachWriteIsPolledForItsAnswerBeforeTheNext)
{
    addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    params.direction = 1;
    params.deadband = 4;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    runSave();

    // write, poll, write, poll, ... never two writes back to back (#623)
    int writes = 0;
    for (size_t i = 0; i < sent.size(); i++) {
        if (sent[i].prim == XACT_FRAME_TYPE_WRITE) {
            writes++;
            ASSERT_LT(i + 1, sent.size());
            EXPECT_EQ(0x10, sent[i + 1].prim);
        }
    }
    EXPECT_EQ(5, writes);   // three fields, prime, flash save
}

TEST_F(FbusXactTest, FlashSaveIsLastAndTheServoIsLeftToSettle)
{
    addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.dataRate = 40;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));

    timeUs_t flashUs = 0;
    timeUs_t readBackUs = 0;
    for (int i = 0; i < 2000 && !readBackUs; i++) {
        const size_t before = sent.size();
        if (step() && sent.size() > before) {
            const fbusMasterDownlink_t &frame = sent.back();
            if (frame.prim == XACT_FRAME_TYPE_WRITE && frame.data[0] == XACT_FIELD_WRITE_FLASH) {
                flashUs = testTimeUs;
            }
            if (frame.prim == XACT_FRAME_TYPE_READ && flashUs) {
                readBackUs = testTimeUs;
            }
        }
    }
    ASSERT_NE(0u, flashUs);
    ASSERT_NE(0u, readBackUs);
    EXPECT_GE(readBackUs - flashUs, 100000u);

    // The last two writes before the read-back: the prime, then the flash save
    std::vector<uint8_t> writes;
    for (const auto &frame : sent) {
        if (frame.prim == XACT_FRAME_TYPE_WRITE) {
            writes.push_back(frame.data[0]);
        }
    }
    ASSERT_GE(writes.size(), 2u);
    EXPECT_EQ(XACT_FIELD_SAVE_PRIME, writes[writes.size() - 2]);
    EXPECT_EQ(XACT_FIELD_WRITE_FLASH, writes.back());
}

TEST_F(FbusXactTest, UnansweredWriteIsSentOnceMore)
{
    SimServo &servo = addServo(5, 0);
    discover(5);
    servo.ackWrites = false;

    xactServoParams_t params = paramsOf(5);
    params.direction = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    runSave();

    EXPECT_EQ(2, servo.writes[XACT_FIELD_DIRECTION]);
    EXPECT_EQ(2, servo.writes[XACT_FIELD_WRITE_FLASH]);
    // the servo took the value all the same: the read-back is what counts
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(5, NULL));
}

TEST_F(FbusXactTest, ValueTheServoDidNotTakeFailsTheSave)
{
    SimServo &servo = addServo(5, 0);
    discover(5);
    servo.ignoreField = XACT_FIELD_DIRECTION;

    xactServoParams_t params = paramsOf(5);
    params.direction = 1;
    params.range = 2;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    runSave();

    uint8_t failedField = 0;
    EXPECT_EQ(XACT_SAVE_FAILED, fbusXactGetSaveState(5, &failedField));
    EXPECT_EQ(XACT_FIELD_DIRECTION, failedField);
    // the cache shows what the servo has, not what was sent (#623)
    EXPECT_EQ(0, paramsOf(5).direction);
    EXPECT_EQ(2, paramsOf(5).range);
}

TEST_F(FbusXactTest, ServoSilentAfterTheSaveFailsWithNoAnswer)
{
    SimServo &servo = addServo(5, 0);
    discover(5);
    servo.silentAfterFlash = true;

    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    runSave();

    uint8_t failedField = 0;
    EXPECT_EQ(XACT_SAVE_FAILED, fbusXactGetSaveState(5, &failedField));
    EXPECT_EQ(XACT_SAVE_NO_ANSWER, failedField);
    EXPECT_FALSE(fbusXactIsServoParamsReady(5));
}

TEST_F(FbusXactTest, NothingChangedIsOk)
{
    SimServo &servo = addServo(5, 0);
    discover(5);

    const xactServoParams_t params = paramsOf(5);
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(5, NULL));
    EXPECT_FALSE(fbusXactIsBusy());
    runSave();
    EXPECT_EQ(0, servo.writes[XACT_FIELD_WRITE_FLASH]);
}

TEST_F(FbusXactTest, AnotherSaveWaitsUntilTheFirstIsReadBack)
{
    addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    params.range = 2;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));

    runSave();
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(5, NULL));
    EXPECT_TRUE(fbusXactCompareAndWriteParams(5, &params));
}

TEST_F(FbusXactTest, SharedAppIdRefusesEveryWrite)
{
    // #550: both servos would take a write meant for one of them, App ID changes included
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 0);
    discover(5);
    discover(6);
    ASSERT_TRUE(fbusXactHasDuplicateAppId(5));

    xactServoParams_t params = paramsOf(5);
    params.appIdOffset = 4;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));
    params = paramsOf(5);
    params.range = 1;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));

    runSave();
    EXPECT_EQ(0, first.writes[XACT_FIELD_APP_ID_BASE]);
    EXPECT_EQ(0, second.writes[XACT_FIELD_APP_ID_BASE]);
    EXPECT_EQ(0, first.writes[XACT_FIELD_RANGE]);
}

TEST_F(FbusXactTest, RenameWritesTheAddressLastAndReadsBackAtTheNewOne)
{
    SimServo &servo = addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.physicalId = 7;
    params.appIdOffset = 3;
    params.range = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    // listed under the new ID at once
    EXPECT_EQ(7, fbusXactGetDiscoveredServoPhyID(0));

    runSave();

    EXPECT_EQ(7, servo.phy());
    EXPECT_EQ(FBUS_SERVO_DATA_BASE + 3, servo.appId());
    EXPECT_EQ(1, servo.writes[XACT_FIELD_RANGE]);
    EXPECT_EQ(1, servo.writes[XACT_FIELD_WRITE_FLASH]);

    // range at the old address before the address changes
    size_t rangeAt = 0, appIdAt = 0, phyAt = 0;
    for (size_t i = 0; i < sent.size(); i++) {
        if (sent[i].prim != XACT_FRAME_TYPE_WRITE) {
            continue;
        }
        if (sent[i].data[0] == XACT_FIELD_RANGE) rangeAt = i;
        if (sent[i].data[0] == XACT_FIELD_APP_ID_BASE) appIdAt = i;
        if (sent[i].data[0] == XACT_FIELD_PHYSICAL_ID) phyAt = i;
    }
    EXPECT_LT(rangeAt, appIdAt);
    EXPECT_LT(appIdAt, phyAt);

    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(7, NULL));
    EXPECT_EQ(XACT_SAVE_IDLE, fbusXactGetSaveState(5, NULL));
    EXPECT_TRUE(fbusXactIsServoParamsReady(7));
    EXPECT_EQ(3, paramsOf(7).appIdOffset);
}

TEST_F(FbusXactTest, RenameOntoAnotherServosIdIsRefused)
{
    addServo(5, 0);
    addServo(6, 1);
    discover(5);
    discover(6);

    xactServoParams_t params = paramsOf(5);
    params.physicalId = 6;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));
    EXPECT_FALSE(fbusXactIsSaving());
}

TEST_F(FbusXactTest, OutOfRangeValuesAreRefused)
{
    addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.physicalId = XACT_PHYSICAL_ID_MAX + 1;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));
    params = paramsOf(5);
    params.appIdOffset = 16;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));
}

TEST_F(FbusXactTest, NewAppIdInTelemetryDuringTheSaveIsNoConflict)
{
    addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.appIdOffset = 2;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    step();
    fbusXactTrackServo(5, FBUS_SERVO_DATA_BASE + 2, testTimeUs);
    fbusXactTrackServo(5, FBUS_SERVO_DATA_BASE, testTimeUs);
    EXPECT_FALSE(fbusXactHasServoConflict(5));

    runSave();
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(5, NULL));
    EXPECT_FALSE(fbusXactHasServoConflict(5));
}

TEST_F(FbusXactTest, ForeignAppIdDuringTheSaveIsAConflict)
{
    addServo(5, 0);
    discover(5);

    // A range-only save keeps the App ID: another one on this Physical ID is a second servo
    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    step();
    fbusXactTrackServo(5, FBUS_SERVO_DATA_BASE + 7, testTimeUs);
    EXPECT_TRUE(fbusXactHasServoConflict(5));

    // and the read-back does not clear it
    runSave();
    EXPECT_TRUE(fbusXactHasServoConflict(5));
}

TEST_F(FbusXactTest, MovingOntoAnotherServosAppIdIsRefused)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);
    discover(6);

    xactServoParams_t params = paramsOf(5);
    params.appIdOffset = 1;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));

    // with a rename the Physical ID write would go to the shared App ID and move the other servo
    params = paramsOf(5);
    params.appIdOffset = 1;
    params.physicalId = 7;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));
    EXPECT_FALSE(fbusXactIsSaving());

    runSave();
    EXPECT_EQ(0, first.writes[XACT_FIELD_APP_ID_BASE]);
    EXPECT_EQ(0, second.writes[XACT_FIELD_PHYSICAL_ID]);
    EXPECT_EQ(6, second.phy());
}

TEST_F(FbusXactTest, ServoWithTheNewAppIdFoundDuringTheSaveStopsIt)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    params.appIdOffset = 1;
    params.physicalId = 7;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));

    // the second servo shows up after the save was accepted, before the address writes
    sent.clear();
    step();
    fbusXactTrackServo(6, second.appId(), testTimeUs);
    run();

    for (const auto &frame : sent) {
        if (frame.prim == XACT_FRAME_TYPE_WRITE) {
            EXPECT_NE(FBUS_SERVO_DATA_BASE + 1, frame.appId);
        }
    }
    EXPECT_EQ(0, first.writes[XACT_FIELD_APP_ID_BASE]);
    EXPECT_EQ(0, first.writes[XACT_FIELD_PHYSICAL_ID]);
    EXPECT_EQ(0, first.writes[XACT_FIELD_WRITE_FLASH]);
    EXPECT_EQ(0, second.writes[XACT_FIELD_PHYSICAL_ID]);
    EXPECT_EQ(5, first.phy());
    EXPECT_FALSE(fbusXactIsSaving());

    // reported as failed on the App ID, under the Physical ID the servo kept
    uint8_t field = 0;
    EXPECT_EQ(XACT_SAVE_FAILED, fbusXactGetSaveState(5, &field));
    EXPECT_EQ(XACT_FIELD_APP_ID_BASE, field);
    EXPECT_TRUE(fbusXactIsServoParamsReady(5));
    EXPECT_EQ(0, paramsOf(5).appIdOffset);
}

TEST_F(FbusXactTest, ServoFoundAfterTheAppIdWriteIsReadAtTheNewAppId)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.appIdOffset = 1;
    params.physicalId = 7;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));

    // the App ID write goes out and is answered, then the second servo shows up
    sent.clear();
    while (first.writes[XACT_FIELD_APP_ID_BASE] == 0 && sent.size() < 100) {
        step();
    }
    step();
    ASSERT_EQ(1, first.writes[XACT_FIELD_APP_ID_BASE]);
    fbusXactTrackServo(6, second.appId(), testTimeUs);
    run();

    // stopped before the rename; read back at Physical ID 5 with the App ID it took
    EXPECT_EQ(0, first.writes[XACT_FIELD_PHYSICAL_ID]);
    EXPECT_EQ(0, first.writes[XACT_FIELD_WRITE_FLASH]);
    EXPECT_EQ(5, first.phy());
    uint8_t field = 0;
    EXPECT_EQ(XACT_SAVE_FAILED, fbusXactGetSaveState(5, &field));
    EXPECT_EQ(XACT_FIELD_APP_ID_BASE, field);
    EXPECT_TRUE(fbusXactIsServoParamsReady(5));
    EXPECT_EQ(1, paramsOf(5).appIdOffset);
    EXPECT_TRUE(fbusXactHasDuplicateAppId(5));
}

// A save to a new App ID and Physical ID that is stopped by a second servo with the new App ID
// while the address writes go out unanswered
class FbusXactStoppedSaveTest : public FbusXactTest {
protected:
    void saveAndStopAfter(uint8_t field, SimServo &first, const SimServo &second)
    {
        xactServoParams_t params = paramsOf(5);
        params.appIdOffset = 1;
        params.physicalId = 7;
        ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));

        sent.clear();
        while (framesWith(XACT_FRAME_TYPE_WRITE, field) == 0 && sent.size() < 500) {
            step();
        }
        ASSERT_EQ(1, framesWith(XACT_FRAME_TYPE_WRITE, field));
        first.ackWrites = true;
        fbusXactTrackServo(6, second.appId(), testTimeUs);
        run(5000);
        EXPECT_FALSE(fbusXactIsSaving());
        EXPECT_FALSE(fbusXactIsBusy());
    }
};

TEST_F(FbusXactStoppedSaveTest, LostAppIdWriteKeepsTheOldAddress)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);

    first.loseWritesOf = XACT_FIELD_APP_ID_BASE;
    saveAndStopAfter(XACT_FIELD_APP_ID_BASE, first, second);

    ASSERT_EQ(FBUS_SERVO_DATA_BASE + 0, first.appId());
    EXPECT_EQ(XACT_SAVE_FAILED, fbusXactGetSaveState(5, NULL));
    EXPECT_TRUE(fbusXactIsServoParamsReady(5));
    EXPECT_EQ(0, paramsOf(5).appIdOffset);
    EXPECT_FALSE(fbusXactHasDuplicateAppId(5));
}

TEST_F(FbusXactStoppedSaveTest, UnansweredAppIdWriteIsFoundAtTheNewAppId)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);

    // the servo takes the write, its answer is lost
    first.ackWrites = false;
    saveAndStopAfter(XACT_FIELD_APP_ID_BASE, first, second);

    ASSERT_EQ(FBUS_SERVO_DATA_BASE + 1, first.appId());
    EXPECT_EQ(5, first.phy());
    EXPECT_TRUE(fbusXactIsServoParamsReady(5));
    EXPECT_EQ(1, paramsOf(5).appIdOffset);
    EXPECT_TRUE(fbusXactHasDuplicateAppId(5));

    // its telemetry with the new App ID is no second servo
    fbusXactTrackServo(5, first.appId(), testTimeUs);
    EXPECT_FALSE(fbusXactHasServoConflict(5));
}

TEST_F(FbusXactStoppedSaveTest, UnansweredRenameIsFoundAtTheNewPhysicalId)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);

    first.ackWrites = false;
    saveAndStopAfter(XACT_FIELD_PHYSICAL_ID, first, second);

    ASSERT_EQ(7, first.phy());
    EXPECT_EQ(XACT_SAVE_FAILED, fbusXactGetSaveState(7, NULL));
    EXPECT_TRUE(fbusXactIsServoParamsReady(7));
    EXPECT_EQ(7, paramsOf(7).physicalId);
    EXPECT_EQ(1, paramsOf(7).appIdOffset);
}

TEST_F(FbusXactStoppedSaveTest, LostRenameIsFoundAtTheOldPhysicalId)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);

    first.loseWritesOf = XACT_FIELD_PHYSICAL_ID;
    saveAndStopAfter(XACT_FIELD_PHYSICAL_ID, first, second);

    ASSERT_EQ(5, first.phy());
    EXPECT_EQ(XACT_SAVE_FAILED, fbusXactGetSaveState(5, NULL));
    EXPECT_TRUE(fbusXactIsServoParamsReady(5));
    EXPECT_EQ(1, paramsOf(5).appIdOffset);
}

TEST_F(FbusXactStoppedSaveTest, SilentServoIsFoundByALaterRead)
{
    SimServo &first = addServo(5, 0);
    SimServo &second = addServo(6, 1);
    discover(5);

    // takes the App ID, then does not answer at either address
    first.ackWrites = false;
    xactServoParams_t params = paramsOf(5);
    params.appIdOffset = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    sent.clear();
    while (framesWith(XACT_FRAME_TYPE_WRITE, XACT_FIELD_APP_ID_BASE) == 0 && sent.size() < 500) {
        step();
    }
    first.present = false;
    fbusXactTrackServo(6, second.appId(), testTimeUs);
    run(5000);
    EXPECT_FALSE(fbusXactIsBusy());
    EXPECT_FALSE(fbusXactIsServoParamsReady(5));
    // listed at the last address it confirmed
    EXPECT_FALSE(fbusXactHasDuplicateAppId(5));

    first.present = true;
    EXPECT_TRUE(fbusXactRequestParamsRead(5));
    run(5000);
    EXPECT_TRUE(fbusXactIsServoParamsReady(5));
    EXPECT_EQ(1, paramsOf(5).appIdOffset);
}

TEST_F(FbusXactTest, ReadRequestsForAnotherServoDoNotHoldTheReadBack)
{
    addServo(5, 0);
    SimServo &other = addServo(6, 1);
    discover(5);
    other.present = false;      // its first read fails: not ready, as a client keeps asking for it
    discover(6);
    other.present = true;
    ASSERT_FALSE(fbusXactIsServoParamsReady(6));

    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));

    // A client polling both servos' parameters while the save is read back
    bool verifying = false;
    for (int i = 0; i < 3000 && fbusXactIsSaving(); i++) {
        step();
        if (fbusXactGetSaveState(5, NULL) == XACT_SAVE_VERIFYING) {
            verifying = true;
            fbusXactRequestParamsRead(6);
            fbusXactRequestParamsRead(5);
        }
    }
    EXPECT_TRUE(verifying);
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(5, NULL));

    // and the other servo is read after it
    run();
    EXPECT_TRUE(fbusXactIsServoParamsReady(6));
}

TEST_F(FbusXactTest, ArmingPausesTheSave)
{
    SimServo &servo = addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));

    ENABLE_ARMING_FLAG(ARMED);
    sent.clear();
    run(200);
    EXPECT_TRUE(sent.empty());
    EXPECT_EQ(XACT_SAVE_WRITING, fbusXactGetSaveState(5, NULL));

    DISABLE_ARMING_FLAG(ARMED);
    runSave();
    EXPECT_EQ(1, servo.writes[XACT_FIELD_RANGE]);
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(5, NULL));
}

TEST_F(FbusXactTest, ClearingTheServosKeepsASaveBeingWritten)
{
    SimServo &servo = addServo(5, 0);
    discover(5);

    xactServoParams_t params = paramsOf(5);
    params.range = 1;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    step();

    fbusXactClearDiscoveredServos();
    EXPECT_TRUE(fbusXactIsSaving());
    run();
    EXPECT_EQ(1, servo.writes[XACT_FIELD_WRITE_FLASH]);
    // with the servo list gone there is nothing to read back against
    EXPECT_FALSE(fbusXactIsSaving());
    EXPECT_FALSE(fbusXactIsBusy());
}

TEST_F(FbusXactTest, SaveBeforeTheReadIsCompleteIsRefused)
{
    addServo(5, 0);
    fbusXactTrackServo(5, FBUS_SERVO_DATA_BASE, testTimeUs);

    xactServoParams_t params = {};
    params.physicalId = 5;
    EXPECT_FALSE(fbusXactCompareAndWriteParams(5, &params));
}

TEST_F(FbusXactTest, ExtendedFieldsOnlyOnServosThatHaveThem)
{
    SimServo &older = addServo(5, 0, 30);
    SimServo &series65 = addServo(6, 1, XACT_SERIES65_MIN_FIRMWARE);
    discover(5);
    discover(6);

    EXPECT_FALSE(paramsOf(5).hasExtendedParams);
    ASSERT_TRUE(paramsOf(6).hasExtendedParams);
    EXPECT_EQ(180, paramsOf(6).maxAngle);

    xactServoParams_t params = paramsOf(5);
    params.maxAngle = 90;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(5, &params));
    runSave();
    EXPECT_EQ(0, older.writes[XACT_FIELD_MAX_ANGLE]);

    params = paramsOf(6);
    params.maxAngle = 270;
    ASSERT_TRUE(fbusXactCompareAndWriteParams(6, &params));
    runSave();
    EXPECT_EQ(1, series65.writes[XACT_FIELD_MAX_ANGLE]);
    EXPECT_EQ(270, series65.values[XACT_FIELD_MAX_ANGLE]);
    EXPECT_EQ(XACT_SAVE_OK, fbusXactGetSaveState(6, NULL));
}
