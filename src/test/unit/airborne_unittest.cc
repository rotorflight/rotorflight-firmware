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

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "common/axis.h"
#include "drivers/time.h"
#include "fc/rc.h"
#include "fc/runtime_config.h"
#include "flight/airborne.h"
#include "flight/governor.h"
#include "flight/pid.h"
#include "pg/rx.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"
}

namespace {
struct {
    float rc[4];
    float cosTilt;
    rotorPower_e power;
    timeMs_t now;
} input;

int resets[3];
}

extern "C" {
uint8_t armingFlags;
uint16_t flightModeFlags;
gyro_t gyro;
acc_t acc;

PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

timeMs_t millis(void) { return input.now; }
float pidGetPidFrequency(void) { return 1000; }
float getCosTiltAngle(void) { return input.cosTilt; }
rotorPower_e getRotorPower(void) { return input.power; }
bool sensors(uint32_t mask) { return mask & SENSOR_ACC; }
void pidResetAxisError(int axis) { resets[axis]++; }
}

class AirborneTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        input = {};
        input.cosTilt = 1.0f;
        input.power = ROTOR_POWER_OFF;
        input.now = 5000;
        gyro = {};
        acc = {};
        acc.isAccelUpdatedAtLeastOnce = true;
        acc.dev.acc_1G_rec = 1.0f;
        acc.accADC[Z] = 1.0f;
        flightModeFlags = 0;
        armingFlags = 0;
        resets[0] = resets[1] = resets[2] = 0;

        rcControlsConfig_t *config = rcControlsConfigMutable();
        *config = {};
        config->rc_threshold[FD_ROLL] = 25;
        config->rc_threshold[FD_PITCH] = 25;
        config->rc_threshold[FD_YAW] = 25;
        config->rc_threshold[FD_COLL] = 100;
        config->airborne_gyro_threshold = 10;
        config->airborne_acc_threshold = 15;
        Init(0);
    }

    void Init(uint8_t mode)
    {
        rcControlsConfigMutable()->airborne_mode = mode;
        airborneInit();
    }

    // Returns the time until the state changes, or -1 if it does not
    int Run(int ms)
    {
        const bool before = isAirborne();
        int changed = -1;
        for (int i = 1; i <= ms; i++) {
            input.now++;
            airborneUpdate(input.rc);
            if (changed < 0 && isAirborne() != before)
                changed = i;
        }
        return changed;
    }

    void Arm()
    {
        armingFlags = ARMED;
        input.power = ROTOR_POWER_ON;
    }

    void Hover()
    {
        Arm();
        input.rc[FD_COLL] = 0.5f;
        Run(3000);
        ASSERT_TRUE(isAirborne());
    }
};

TEST_F(AirborneTest, ConservativeTakesOffOnAnyStick)
{
    Arm();
    EXPECT_EQ(Run(2000), -1);
    input.rc[FD_PITCH] = 0.1f;
    const int t = Run(1000);
    EXPECT_GE(t, 150);
    EXPECT_LT(t, 300);
}

TEST_F(AirborneTest, NoTakeoffWithoutRotorPower)
{
    Init(1);
    Arm();
    input.rc[FD_PITCH] = 0.5f;
    input.rc[FD_COLL] = 0.8f;
    input.power = ROTOR_POWER_LOW;
    EXPECT_EQ(Run(5000), -1);
    input.power = ROTOR_POWER_OFF;
    EXPECT_EQ(Run(5000), -1);
}

TEST_F(AirborneTest, FastDescentIsNotALanding)
{
    Hover();
    // The peak detector needs about 0.6 s to forget the collective
    input.rc[FD_COLL] = -0.3f;
    EXPECT_EQ(Run(2300), -1);
    input.rc[FD_COLL] = 0.5f;
    EXPECT_EQ(Run(5000), -1);
}

TEST_F(AirborneTest, QuietSticksLandAfterTheHoldTime)
{
    Hover();
    input.rc[FD_COLL] = 0;
    const int t = Run(5000);
    EXPECT_GE(t, 2000);
    EXPECT_LT(t, 3000);
}

TEST_F(AirborneTest, TouchdownHoldRestartsOnActivity)
{
    Hover();
    input.rc[FD_COLL] = 0;
    EXPECT_EQ(Run(2300), -1);
    input.cosTilt = 0.85f;
    EXPECT_EQ(Run(10), -1);
    input.cosTilt = 1.0f;
    EXPECT_EQ(Run(5000), 2000);
}

TEST_F(AirborneTest, CuttingThePowerLandsAtOnce)
{
    Hover();
    input.power = ROTOR_POWER_OFF;
    EXPECT_EQ(Run(10), 1);
}

TEST_F(AirborneTest, ThrottleDipInFlightIsNotALanding)
{
    Hover();
    input.power = ROTOR_POWER_LOW;
    EXPECT_EQ(Run(10000), -1);
    // Quiet sticks at low power still land
    input.rc[FD_COLL] = 0;
    EXPECT_GE(Run(5000), 2000);
}

TEST_F(AirborneTest, CyclicErrorsAreResetOnceAfterArming)
{
    Hover();
    EXPECT_EQ(resets[FD_ROLL], 1);
    EXPECT_EQ(resets[FD_PITCH], 1);

    // Land and take off again without disarming, like after a bailout
    input.power = ROTOR_POWER_OFF;
    EXPECT_EQ(Run(100), 1);
    Hover();
    EXPECT_EQ(resets[FD_ROLL], 1);
    EXPECT_EQ(resets[FD_PITCH], 1);

    armingFlags = 0;
    input.power = ROTOR_POWER_OFF;
    Run(100);
    Hover();
    EXPECT_EQ(resets[FD_ROLL], 2);
    EXPECT_EQ(resets[FD_PITCH], 2);
    EXPECT_EQ(resets[FD_YAW], 0);
}

TEST_F(AirborneTest, RescueTakesOffAndPreventsLanding)
{
    for (uint8_t mode = 0; mode < 2; mode++) {
        Init(mode);
        Arm();
        flightModeFlags = RESCUE_MODE;
        EXPECT_GE(Run(500), 149);
        EXPECT_EQ(Run(10000), -1);
        flightModeFlags = 0;
        input.power = ROTOR_POWER_OFF;
        Run(100);
    }
}

class StickResponseTest : public AirborneTest {
protected:
    void SetUp() override
    {
        AirborneTest::SetUp();
        Init(1);
        Arm();
    }
};

TEST_F(StickResponseTest, StickAloneDoesNotTakeOff)
{
    input.rc[FD_ROLL] = 0.5f;
    input.rc[FD_PITCH] = -0.5f;
    input.rc[FD_YAW] = 1.0f;
    input.rc[FD_COLL] = 0.2f;
    EXPECT_EQ(Run(10000), -1);
}

TEST_F(StickResponseTest, FollowingTheStickTakesOff)
{
    for (int axis = FD_ROLL; axis <= FD_PITCH; axis++) {
        for (float sign : {-1.0f, 1.0f}) {
            SCOPED_TRACE(axis);
            SetUp();
            input.rc[FD_COLL] = 0.2f;
            Run(500);
            input.rc[axis] = 0.2f * sign;
            gyro.gyroADCf[axis] = 30 * sign;
            const int t = Run(1000);
            EXPECT_GE(t, 150);
            EXPECT_LT(t, 250);
        }
    }
}

TEST_F(StickResponseTest, TippingOnTheSkidsAtLowCollectiveDoesNotTakeOff)
{
    // Uneven ground: the cyclic tips the heli over to the other skid
    for (float collective : {-0.8f, 0.0f, 0.08f}) {
        SCOPED_TRACE(collective);
        SetUp();
        input.rc[FD_COLL] = collective;
        for (int i = 0; i < 5; i++) {
            input.rc[FD_ROLL] = 0.3f;
            gyro.gyroADCf[FD_ROLL] = 20;
            EXPECT_EQ(Run(600), -1);
            input.rc[FD_ROLL] = -0.3f;
            gyro.gyroADCf[FD_ROLL] = -20;
            EXPECT_EQ(Run(600), -1);
        }
    }
}

TEST_F(StickResponseTest, LongTurnAtLowCollectiveTakesOff)
{
    // A setup that hovers near zero collective must not stay on the ground forever
    input.rc[FD_PITCH] = 0.2f;
    gyro.gyroADCf[FD_PITCH] = 20;
    const int t = Run(3000);
    EXPECT_GE(t, 1000);
    EXPECT_LT(t, 1200);
}

TEST_F(StickResponseTest, TakeoffFromASlope)
{
    // 12 degrees of slope, cyclic held into it: nothing happens until the heli gets light
    input.cosTilt = 0.978f;
    input.rc[FD_ROLL] = 0.1f;
    input.rc[FD_COLL] = 0.2f;
    EXPECT_EQ(Run(5000), -1);
    // It levels out on the uphill skid
    gyro.gyroADCf[FD_ROLL] = 15;
    const int t = Run(1000);
    EXPECT_GE(t, 150);
    EXPECT_LT(t, 250);
}

TEST_F(StickResponseTest, SittingOnASlopeLands)
{
    Hover();
    input.cosTilt = 0.966f;
    input.rc[FD_COLL] = -0.1f;
    const int t = Run(6000);
    EXPECT_GE(t, 2000);
    EXPECT_LT(t, 4000);
    // and stays landed
    EXPECT_EQ(Run(20000), -1);
}

TEST_F(StickResponseTest, TurningAgainstTheStickOrOnTheOtherAxisDoesNot)
{
    input.rc[FD_COLL] = 0.2f;
    input.rc[FD_ROLL] = 0.2f;
    gyro.gyroADCf[FD_ROLL] = -30;
    gyro.gyroADCf[FD_PITCH] = 30;
    EXPECT_EQ(Run(5000), -1);
}

TEST_F(StickResponseTest, RockingOnTheSkidsDoesNotTakeOff)
{
    input.rc[FD_COLL] = 0.2f;
    input.rc[FD_ROLL] = 0.2f;
    for (int i = 0; i < 20; i++) {
        gyro.gyroADCf[FD_ROLL] = 30;
        EXPECT_EQ(Run(100), -1);
        gyro.gyroADCf[FD_ROLL] = -30;
        EXPECT_EQ(Run(100), -1);
    }
}

TEST_F(StickResponseTest, EarlierStickInputDoesNotMatchALaterWobble)
{
    input.rc[FD_ROLL] = 0.5f;
    EXPECT_EQ(Run(300), -1);
    input.rc[FD_ROLL] = 0;
    EXPECT_EQ(Run(150), -1);
    gyro.gyroADCf[FD_ROLL] = 30;
    EXPECT_EQ(Run(2000), -1);
}

TEST_F(StickResponseTest, CollectiveTakesOffAfterASecond)
{
    input.rc[FD_COLL] = 0.4f;
    const int t = Run(3000);
    EXPECT_GE(t, 1000);
    EXPECT_LT(t, 1200);
}

TEST_F(StickResponseTest, NegativeCollectiveDoesNotTakeOff)
{
    input.rc[FD_COLL] = -1.0f;
    EXPECT_EQ(Run(10000), -1);
}

TEST_F(StickResponseTest, TiltAndAccelerationTakeOff)
{
    input.cosTilt = 0.75f;
    EXPECT_GE(Run(500), 149);
    SetUp();
    acc.accADC[Z] = 1.3f;
    const int t = Run(1000);
    EXPECT_GE(t, 150);
    EXPECT_LT(t, 300);
}

TEST_F(StickResponseTest, SpoolupResetsTheTimers)
{
    // Collective already up while the rotor gets its power
    input.power = ROTOR_POWER_LOW;
    input.rc[FD_COLL] = 0.6f;
    EXPECT_EQ(Run(5000), -1);
    input.power = ROTOR_POWER_ON;
    EXPECT_GE(Run(3000), 1000);
}

TEST_F(StickResponseTest, CalmHoverStaysAirborne)
{
    Hover();
    input.rc[FD_COLL] = 0.15f;
    EXPECT_EQ(Run(60000), -1);
}
