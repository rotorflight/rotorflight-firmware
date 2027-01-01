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
#include "pg/fbus_master.h"
#include "pg/gps.h"

#include "drivers/fbus_sensor.h"
#include "io/gps.h"

// the storage PG_REGISTER would define (its designated initializer is not C++)
fbusMasterConfig_t fbusMasterConfig_System;
fbusMasterConfig_t fbusMasterConfig_Copy;

static timeUs_t testTimeUs = 1000;

timeUs_t micros(void) { return testTimeUs; }
timeMs_t millis(void) { return testTimeUs / 1000; }
void fbusXactTrackServo(uint8_t, uint16_t, timeUs_t) {}

// GPS (an FBUS GPS feeds it)
uint8_t atomic_BASEPRI;
gpsConfig_t gpsConfig_System;
gpsData_t gpsData;
gpsSolutionData_t gpsSol;
uint8_t GPS_update;
static bool gpsFbusTransport = false;
bool gpsUsesFbusTransport(void) { return gpsFbusTransport; }
void gpsSetFixState(bool) {}
void sensorsClear(uint32_t) {}
}

// An RB on 0x19: battery 0x0F00 now and then, acceleration Z 0x0F60 all the time
static const uint8_t RB = 0x19;
static const uint16_t RB_BATT = 0x0F00;
static const uint16_t RB_ACCZ = 0x0F60;

class FbusSensorForwardTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        testTimeUs = 1000;
        memset(fbusMasterConfigMutable(), 0, sizeof(fbusMasterConfig_t));
        for (int i = 0; i < FBUS_MASTER_MAX_FORWARDED_SENSORS; i++) {
            fbusMasterConfigMutable()->forwardedSensors[i] = FBUS_INVALID_PHYSICAL_ID;
        }
        fbusMasterConfigMutable()->forwardedSensors[0] = RB;
        fbusSensorInit();
    }

    static fbusSensorFrame_t next(uint8_t physicalId)
    {
        fbusSensorFrame_t frame = {};
        EXPECT_TRUE(fbusSensorGetForwardedFrame(physicalId, &frame));
        return frame;
    }
};

TEST_F(FbusSensorForwardTest, NotForwardedIsNotAnswered)
{
    fbusSensorProcessData(0x05, 0x0210, 123);

    fbusSensorFrame_t frame;
    EXPECT_FALSE(fbusSensorGetForwardedFrame(0x05, &frame));
    EXPECT_FALSE(fbusSensorPeekForwardedFrame(0x05, &frame));
}

TEST_F(FbusSensorForwardTest, NothingReceivedIsNotAnswered)
{
    fbusSensorFrame_t frame;
    EXPECT_FALSE(fbusSensorGetForwardedFrame(RB, &frame));
}

TEST_F(FbusSensorForwardTest, FrequentValueDoesNotCrowdOutOthers)
{
    fbusSensorProcessData(RB, RB_BATT, 74);
    for (int i = 0; i < 20; i++) {
        fbusSensorProcessData(RB, RB_ACCZ, 1000 + i);
    }

    const fbusSensorFrame_t first = next(RB);
    const fbusSensorFrame_t second = next(RB);
    EXPECT_TRUE(first.valid);
    EXPECT_TRUE(second.valid);
    EXPECT_NE(first.appId, second.appId);
    EXPECT_TRUE(first.appId == RB_BATT || second.appId == RB_BATT);

    // only the latest acceleration value is kept
    const fbusSensorFrame_t accz = first.appId == RB_ACCZ ? first : second;
    EXPECT_EQ(1019u, accz.data);
}

TEST_F(FbusSensorForwardTest, EmptyFrameWhenNothingNew)
{
    fbusSensorProcessData(RB, RB_BATT, 74);
    EXPECT_TRUE(next(RB).valid);

    // still sending, nothing new: an empty answer keeps the sensor on the radio
    fbusSensorProcessData(RB, 0, 0);
    const fbusSensorFrame_t frame = next(RB);
    EXPECT_FALSE(frame.valid);
}

TEST_F(FbusSensorForwardTest, QuietValueIsRepeated)
{
    // an RB sends its battery value only now and then: the radio must not lose it
    fbusSensorProcessData(RB, RB_BATT, 74);
    EXPECT_TRUE(next(RB).valid);

    testTimeUs += FBUS_FORWARDED_REPEAT_US / 2;
    fbusSensorProcessData(RB, 0, 0);
    EXPECT_FALSE(next(RB).valid);

    testTimeUs += FBUS_FORWARDED_REPEAT_US / 2 + 1;
    fbusSensorProcessData(RB, 0, 0);
    const fbusSensorFrame_t frame = next(RB);
    EXPECT_TRUE(frame.valid);
    EXPECT_EQ(RB_BATT, frame.appId);
    EXPECT_EQ(74u, frame.data);

    // and not again straight away
    EXPECT_FALSE(next(RB).valid);
}

TEST_F(FbusSensorForwardTest, NewValuesBeforeRepeats)
{
    fbusSensorProcessData(RB, RB_BATT, 74);
    EXPECT_TRUE(next(RB).valid);

    testTimeUs += FBUS_FORWARDED_REPEAT_US + 1;
    fbusSensorProcessData(RB, RB_ACCZ, 1000);
    EXPECT_EQ(RB_ACCZ, next(RB).appId);
    EXPECT_EQ(RB_BATT, next(RB).appId);
}

TEST_F(FbusSensorForwardTest, ValuesTakeTurns)
{
    for (uint16_t i = 0; i < 9; i++) {
        fbusSensorProcessData(RB, 0x0F00 + 0x10 * i, i);
    }

    // a new acceleration value after each send must not starve the rest
    uint16_t seen = 0;
    for (int i = 0; i < 9; i++) {
        const fbusSensorFrame_t frame = next(RB);
        ASSERT_TRUE(frame.valid);
        seen |= 1 << ((frame.appId - 0x0F00) / 0x10);
        fbusSensorProcessData(RB, RB_ACCZ, 2000 + i);
    }
    EXPECT_EQ(0x1FF, seen);
}

TEST_F(FbusSensorForwardTest, SilentSensorStopsBeingAnswered)
{
    fbusSensorProcessData(RB, RB_BATT, 74);
    testTimeUs += FBUS_FORWARDED_STALE_US + 1;

    fbusSensorFrame_t frame;
    EXPECT_FALSE(fbusSensorGetForwardedFrame(RB, &frame));
}

TEST_F(FbusSensorForwardTest, PeekShowsLatestWithoutTakingIt)
{
    fbusSensorProcessData(RB, RB_BATT, 74);
    fbusSensorProcessData(RB, RB_ACCZ, 1000);

    fbusSensorFrame_t frame;
    ASSERT_TRUE(fbusSensorPeekForwardedFrame(RB, &frame));
    EXPECT_TRUE(frame.valid);
    EXPECT_EQ(RB_ACCZ, frame.appId);
    EXPECT_EQ(1000u, frame.data);

    // both values are still to be sent
    EXPECT_TRUE(next(RB).valid);
    EXPECT_TRUE(next(RB).valid);
    EXPECT_FALSE(next(RB).valid);
}

TEST_F(FbusSensorForwardTest, PeekStopsWithASilentSensor)
{
    fbusSensorProcessData(RB, RB_BATT, 74);

    fbusSensorFrame_t frame;
    ASSERT_TRUE(fbusSensorPeekForwardedFrame(RB, &frame));
    EXPECT_TRUE(frame.valid);

    // the sensor is gone: its last value is not reported as current
    testTimeUs += FBUS_FORWARDED_STALE_US + 1;
    ASSERT_TRUE(fbusSensorPeekForwardedFrame(RB, &frame));
    EXPECT_FALSE(frame.valid);

    // back again, with an empty frame: the kept value is current again
    fbusSensorProcessData(RB, 0, 0);
    ASSERT_TRUE(fbusSensorPeekForwardedFrame(RB, &frame));
    EXPECT_TRUE(frame.valid);
    EXPECT_EQ(74u, frame.data);
}

TEST_F(FbusSensorForwardTest, FrameAtTimeZeroCounts)
{
    testTimeUs = 0;
    fbusSensorProcessData(RB, RB_BATT, 74);

    const fbusSensorFrame_t frame = next(RB);
    EXPECT_TRUE(frame.valid);
    EXPECT_EQ(RB_BATT, frame.appId);
}

TEST_F(FbusSensorForwardTest, FullTableReusesSentValues)
{
    for (uint16_t i = 0; i < FBUS_FORWARDED_VALUES; i++) {
        fbusSensorProcessData(RB, 0x6800 + i, i);
    }

    // all unsent: a new App ID is dropped
    fbusSensorProcessData(RB, 0x7000, 1);
    for (int i = 0; i < FBUS_FORWARDED_VALUES; i++) {
        const fbusSensorFrame_t frame = next(RB);
        ASSERT_TRUE(frame.valid);
        EXPECT_NE(0x7000, frame.appId);
    }

    // once sent, a slot is reused
    fbusSensorProcessData(RB, 0x7000, 1);
    const fbusSensorFrame_t frame = next(RB);
    EXPECT_TRUE(frame.valid);
    EXPECT_EQ(0x7000, frame.appId);
}

TEST_F(FbusSensorForwardTest, FindsDeviceForDeviceConfig)
{
    fbusSensorProcessData(RB, RB_BATT, 74);
    fbusSensorProcessData(0x0C, 0x6806, 1);

    EXPECT_TRUE(fbusSensorIsObservedOnFbus(RB));
    EXPECT_TRUE(fbusSensorIsObservedOnFbus(0x0C));
    EXPECT_FALSE(fbusSensorIsObservedOnFbus(0x0D));

    EXPECT_EQ(RB, fbusSensorFindFbusPhysicalId(RB_BATT));
    EXPECT_EQ(0x0C, fbusSensorFindFbusPhysicalId(0x6806));
    EXPECT_EQ(-1, fbusSensorFindFbusPhysicalId(0x6807));
    EXPECT_EQ(-1, fbusSensorFindFbusPhysicalId(0));
}

TEST_F(FbusSensorForwardTest, SportSensorIsNotOnTheFbusLine)
{
    fbusSensorProcessDataWithSource(0x05, 0x0210, 123, FBUS_SENSOR_SOURCE_SPORT);

    EXPECT_FALSE(fbusSensorIsObservedOnFbus(0x05));
    EXPECT_EQ(-1, fbusSensorFindFbusPhysicalId(0x0210));
}

TEST_F(FbusSensorForwardTest, DeviceWithManyAppIdsStaysRoutable)
{
    // a device sending more App IDs than remembered: each is found within one round
    const int count = FBUS_OBSERVED_APP_IDS + 3;
    for (int round = 0; round < 2; round++) {
        for (int i = 0; i < count; i++) {
            fbusSensorProcessData(0x0C, 0x0F00 + i, i);
            EXPECT_EQ(0x0C, fbusSensorFindFbusPhysicalId(0x0F00 + i));
        }
    }
    // the ones sent last are all known
    for (int i = count - FBUS_OBSERVED_APP_IDS; i < count; i++) {
        EXPECT_EQ(0x0C, fbusSensorFindFbusPhysicalId(0x0F00 + i));
    }
}

TEST_F(FbusSensorForwardTest, CountsDevicesSendingAnAppId)
{
    // two servos on their default App ID, a third on its own
    fbusSensorProcessData(0x0C, 0x6800, 1);
    fbusSensorProcessData(0x0E, 0x6800, 2);
    fbusSensorProcessData(0x0F, 0x6803, 3);
    fbusSensorProcessDataWithSource(0x05, 0x6800, 4, FBUS_SENSOR_SOURCE_SPORT);

    EXPECT_EQ(2, fbusSensorCountFbusAppId(0x6800));
    EXPECT_EQ(1, fbusSensorCountFbusAppId(0x6803));
    EXPECT_EQ(0, fbusSensorCountFbusAppId(0x6807));
    EXPECT_EQ(0, fbusSensorCountFbusAppId(0));
}

TEST(FbusForwardableIdTest, FcOwnIdsAreNotForwardable)
{
    EXPECT_TRUE(fbusSensorIsForwardablePhysicalId(0x00));
    EXPECT_TRUE(fbusSensorIsForwardablePhysicalId(0x0C));
    EXPECT_TRUE(fbusSensorIsForwardablePhysicalId(0x0E));
    EXPECT_TRUE(fbusSensorIsForwardablePhysicalId(0x1A));

    EXPECT_FALSE(fbusSensorIsForwardablePhysicalId(FBUS_FC_MSP_PHYSICAL_ID));
    EXPECT_FALSE(fbusSensorIsForwardablePhysicalId(FBUS_FC_COMMON_PHYSICAL_ID));
    EXPECT_FALSE(fbusSensorIsForwardablePhysicalId(0x1C));
    EXPECT_FALSE(fbusSensorIsForwardablePhysicalId(FBUS_INVALID_PHYSICAL_ID));
}

TEST(FbusForwardableIdTest, FixClearsOnlyReservedIds)
{
    uint8_t ids[] = { 0x0C, 0x0D, FBUS_INVALID_PHYSICAL_ID, 0x1B, 0x19, 0x40 };
    EXPECT_TRUE(fbusSensorFixForwardedIds(ids, ARRAYLEN(ids)));

    EXPECT_EQ(0x0C, ids[0]);
    EXPECT_EQ(FBUS_INVALID_PHYSICAL_ID, ids[1]);
    EXPECT_EQ(FBUS_INVALID_PHYSICAL_ID, ids[2]);
    EXPECT_EQ(FBUS_INVALID_PHYSICAL_ID, ids[3]);
    EXPECT_EQ(0x19, ids[4]);
    EXPECT_EQ(FBUS_INVALID_PHYSICAL_ID, ids[5]);

    // nothing left to fix
    EXPECT_FALSE(fbusSensorFixForwardedIds(ids, ARRAYLEN(ids)));
}

TEST_F(FbusSensorForwardTest, ReservedIdIsNeitherForwardedNorShownAsForwarded)
{
    // a sensor on 0x0D: the FC answers 0x0D for its own MSP, so it is never forwarded
    fbusMasterConfigMutable()->forwardedSensors[1] = FBUS_FC_MSP_PHYSICAL_ID;
    fbusMasterConfigMutable()->forwardedSensors[2] = FBUS_FC_COMMON_PHYSICAL_ID;
    fbusSensorInitForwarding();

    EXPECT_TRUE(fbusSensorIsForwarded(RB));
    EXPECT_FALSE(fbusSensorIsForwarded(FBUS_FC_MSP_PHYSICAL_ID));
    EXPECT_FALSE(fbusSensorIsForwarded(FBUS_FC_COMMON_PHYSICAL_ID));

    fbusSensorProcessData(FBUS_FC_MSP_PHYSICAL_ID, 0x0210, 123);
    fbusSensorFrame_t frame;
    EXPECT_FALSE(fbusSensorGetForwardedFrame(FBUS_FC_MSP_PHYSICAL_ID, &frame));
    EXPECT_FALSE(fbusSensorPeekForwardedFrame(FBUS_FC_MSP_PHYSICAL_ID, &frame));
}

TEST(FbusGpsConvertTest, SpeedInCmPerSecond)
{
    // FrSky GPS speed is knots * 1000; gpsSol.groundSpeed is cm/s
    EXPECT_EQ(0, fbusGpsConvertSpeed(0));
    EXPECT_EQ(51, fbusGpsConvertSpeed(1000));          // 1 kn = 0.514 m/s
    EXPECT_EQ(1000, fbusGpsConvertSpeed(19438));       // 10 m/s
    EXPECT_EQ(2572, fbusGpsConvertSpeed(50000));       // 50 kn
    EXPECT_EQ(UINT16_MAX, fbusGpsConvertSpeed(0xFFFFFFFF));
}

// A FrSky GPS on 0x03: latitude and longitude share App ID 0x0800, bit 31 set for longitude
static const uint8_t GPS_ID = 0x03;
static const uint16_t GPS_LAT_LON = 0x0800;
static const uint32_t GPS_LON_BIT = 1U << 31;
static const uint16_t GPS_ALTITUDE = 0x0820;

class FbusGpsFeedTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        testTimeUs = 1000;
        memset(fbusMasterConfigMutable(), 0, sizeof(fbusMasterConfig_t));
        for (int i = 0; i < FBUS_MASTER_MAX_FORWARDED_SENSORS; i++) {
            fbusMasterConfigMutable()->forwardedSensors[i] = FBUS_INVALID_PHYSICAL_ID;
        }
        fbusSensorInit();
        memset(&gpsSol, 0, sizeof(gpsSol));
        GPS_update = 0;
        gpsFbusTransport = true;
    }

    void TearDown() override
    {
        gpsFbusTransport = false;
    }

    // one task pass; true if it fed a GPS sample
    static bool update(void)
    {
        GPS_update = 0;
        fbusSensorUpdate(testTimeUs);
        return (GPS_update & GPS_MSP_UPDATE) != 0;
    }
};

TEST_F(FbusGpsFeedTest, PositionIsFedOnce)
{
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, 600000);
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, GPS_LON_BIT | 300000);

    EXPECT_TRUE(update());
    EXPECT_EQ(fbusGpsConvertLatLon(600000), gpsSol.llh.lat);
    EXPECT_EQ(fbusGpsConvertLatLon(300000), gpsSol.llh.lon);

    // later passes without a new value do not feed the same position again
    testTimeUs += 7000;
    EXPECT_FALSE(update());
    testTimeUs += 7000;
    EXPECT_FALSE(update());
}

TEST_F(FbusGpsFeedTest, WaitsForLatitudeAndLongitude)
{
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, 600000);
    EXPECT_FALSE(update());

    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, GPS_LON_BIT | 300000);
    EXPECT_TRUE(update());

    // the next sample is fed once its latitude and longitude are both new
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, 600010);
    EXPECT_FALSE(update());
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, GPS_LON_BIT | 300010);
    EXPECT_TRUE(update());
    EXPECT_EQ(fbusGpsConvertLatLon(600010), gpsSol.llh.lat);
    EXPECT_EQ(fbusGpsConvertLatLon(300010), gpsSol.llh.lon);
}

TEST_F(FbusGpsFeedTest, HalfPositionDoesNotOutliveTheTimeout)
{
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, 600000);
    testTimeUs += 1500000;
    EXPECT_FALSE(update());

    // a longitude after the GPS went stale does not pair with the old latitude
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, GPS_LON_BIT | 300000);
    EXPECT_FALSE(update());
}

TEST_F(FbusGpsFeedTest, HalfPositionExpiresWhileOtherValuesArrive)
{
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, 600000);

    // altitude keeps the GPS data fresh, but not the pending latitude
    for (int i = 0; i < 10; i++) {
        testTimeUs += 200000;
        fbusSensorProcessData(GPS_ID, GPS_ALTITUDE, 1000);
        EXPECT_FALSE(update());
    }
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, GPS_LON_BIT | 300000);
    EXPECT_FALSE(update());

    // the longitude is new: the next latitude completes the position
    testTimeUs += 200000;
    fbusSensorProcessData(GPS_ID, GPS_LAT_LON, 600010);
    EXPECT_TRUE(update());
    EXPECT_EQ(fbusGpsConvertLatLon(600010), gpsSol.llh.lat);
    EXPECT_EQ(fbusGpsConvertLatLon(300000), gpsSol.llh.lon);
}
