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

#include <math.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "common/utils.h"
#include "pg/pg.h"

#include "drivers/io.h"
#include "drivers/pwm_output.h"
#include "drivers/time.h"
#include "drivers/timer.h"
#include "fc/runtime_config.h"
#include "pg/servos.h"

#include "flight/mixer.h"
#include "flight/servos.h"
#include "pg/bus_servo.h"
#include "rx/rx.h"

// servo N on a bus needs the bus servo list
STATIC_ASSERT(MAX_SUPPORTED_SERVOS == BUS_SERVO_CHANNELS, servo_list_is_not_the_bus_list);

// the storage PG_REGISTER would define (its designated initializer is not C++)
servoConfig_t servoConfig_System;
servoParam_t servoParams_SystemArray[MAX_SUPPORTED_SERVOS];

uint8_t armingFlags;

void IOInit(IO_t, resourceOwner_e, uint8_t) {}
IO_t IOGetByTag(ioTag_t) { return NULL; }
void IOConfigGPIO(IO_t, ioConfig_t) {}

// Every pin set in servoConfig gets a timer
static timerHardware_t testTimer;
const timerHardware_t *timerAllocate(ioTag_t tag, resourceOwner_e, uint8_t) { return tag ? &testTimer : NULL; }
uint32_t timerClock(TIM_TypeDef *) { return 0; }
void pwmOutConfig(timerChannel_t *, const timerHardware_t *, uint32_t, uint16_t, uint16_t, uint8_t) {}
void delay(timeMs_t) {}
timeMs_t millis(void) { return 0; }

// Servos the bus outputs send
static uint8_t busServoCount;
uint8_t getBusServoCount(void) { return busServoCount; }

// Mixer servo outputs (-1..1) by servo, the first three are the swash servos
static float mixerServo[MAX_SUPPORTED_SERVOS];
static int saturated[MAX_SUPPORTED_SERVOS];
float mixerGetOutput(uint8_t index) { return mixerServo[index - MIXER_SERVO_OFFSET]; }
void mixerSaturateOutput(uint8_t index) { saturated[index - MIXER_SERVO_OFFSET]++; }
bool mixerIsCyclicServo(uint8_t servo) { return servo < 3; }
float pidGetDT(void) { return 0.002f; }
}

// 50° in rad: the mixer's 1.0
static const float K = 50.0f * M_PI / 180.0f;

TEST(ServoGeometryCorrectionTest, CentreIsUnchanged)
{
    EXPECT_NEAR(0.0f, geometryCorrection(0.0f), 1e-4f);
}

TEST(ServoGeometryCorrectionTest, KeepsTheGainAtTheCentre)
{
    // unit slope: a small move is not cut (the old formula had 0.878). The tolerance is
    // asin_approx(), whose own slope is about 0.5 % off near 0.
    const float dx = 0.01f;
    const float slope = (geometryCorrection(dx) - geometryCorrection(-dx)) / (2 * dx);
    EXPECT_NEAR(1.0f, slope, 0.01f);
}

TEST(ServoGeometryCorrectionTest, OnlyAddsTravel)
{
    for (float x = 0.05f; x <= 1.0f; x += 0.05f) {
        EXPECT_GE(geometryCorrection(x), x - 1e-4f) << "x = " << x;
        EXPECT_LE(geometryCorrection(-x), -x + 1e-4f) << "x = " << -x;
    }
}

TEST(ServoGeometryCorrectionTest, IsTheArmAngleForALinearLink)
{
    // the arm angle that lifts the link by sin(K·x)... the inverse of sin
    for (float x = -1.0f; x <= 1.0f; x += 0.125f) {
        EXPECT_NEAR(asinf(K * x) / K, geometryCorrection(x), 1e-3f) << "x = " << x;
    }
}

TEST(ServoGeometryCorrectionTest, ReportedCollectiveCase)
{
    // fbus_debug: 15° collective, servo at x = 0.292 (scale 500: 1646 us uncorrected). The old
    // formula gave 1629 us, a 12 % cut; now it is about 1 % more than uncorrected.
    const float x = 0.292f;
    const float us = 1500 + 500 * geometryCorrection(x);
    EXPECT_NEAR(1647.6f, us, 0.5f);
    EXPECT_GT(us, 1500 + 500 * x);
}

TEST(ServoGeometryCorrectionTest, StopsAtTheArmLimit)
{
    // |K·x| >= 1: the arm is at 90°
    const float limit = (M_PI / 2) / K;
    EXPECT_NEAR(limit, geometryCorrection(1.0f / K), 1e-3f);
    EXPECT_NEAR(limit, geometryCorrection(2.0f), 1e-3f);
    EXPECT_NEAR(-limit, geometryCorrection(-2.0f), 1e-3f);
}

// A heli on a board with pins for S1-S4 (swash and tail), defaults everywhere
class ServoTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&servoConfig_System, 0, sizeof(servoConfig_System));
        for (int i = 0; i < 4; i++) {
            servoConfig_System.ioTags[i] = i + 1;
        }
        for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
            servoParam_t *param = &servoParams_SystemArray[i];
            param->mid = DEFAULT_SERVO_CENTER;
            param->min = DEFAULT_SERVO_MIN;
            param->max = DEFAULT_SERVO_MAX;
            param->rneg = DEFAULT_SERVO_SCALE;
            param->rpos = DEFAULT_SERVO_SCALE;
            param->rate = DEFAULT_SERVO_RATE;
            param->speed = DEFAULT_SERVO_SPEED;
            param->flags = DEFAULT_SERVO_FLAGS;
            mixerServo[i] = 0;
            saturated[i] = 0;
        }
        busServoCount = 0;
        armingFlags = 0;
    }

    void init()
    {
        servoInit();
        // the speed limits start from the current position: settle at the center
        servoUpdate();
    }

    static float out(int servo) { return getServoOutputFloat(servo); }
};

TEST_F(ServoTest, CountIsTheLargerOfPwmAndBus)
{
    init();
    EXPECT_EQ(4, getServoCount());
    EXPECT_EQ(4, getPwmServoCount());

    // SBUS at 16 channels sends 18 servos (two digital)
    busServoCount = 18;
    servoUpdateCount();
    EXPECT_EQ(18, getServoCount());
    EXPECT_EQ(4, getPwmServoCount());
    EXPECT_TRUE(isBusServo(0));
    EXPECT_TRUE(isBusServo(17));
    EXPECT_FALSE(isBusServo(18));

    // the bus goes away again
    busServoCount = 0;
    servoUpdateCount();
    EXPECT_EQ(4, getServoCount());
}

TEST_F(ServoTest, BusCountIsPickedUpWhileRunning)
{
    init();
    busServoCount = 8;
    for (int i = 0; i < 257; i++) {
        servoUpdate();
    }
    EXPECT_EQ(8, getServoCount());
}

TEST_F(ServoTest, TailPinOnTheMotorLeavesAGap)
{
    // SERVO 4 moved to the tail motor, a pin for SERVO 5
    servoConfig_System.ioTags[3] = 0;
    servoConfig_System.ioTags[4] = 5;
    init();

    EXPECT_EQ(5, getPwmServoCount());
    EXPECT_TRUE(hasServoPwmOutput(2));
    EXPECT_FALSE(hasServoPwmOutput(3));
    EXPECT_TRUE(hasServoPwmOutput(4));

    // S5 still works
    mixerServo[4] = 0.5f;
    servoUpdate();
    EXPECT_NEAR(1750, out(4), 0.01f);
}

TEST_F(ServoTest, ScaleTravelAndReverse)
{
    servoParams_SystemArray[0].max = 400;
    servoParams_SystemArray[1].flags = SERVO_FLAG_REVERSED;
    init();

    mixerServo[0] = 0.5f;
    mixerServo[1] = 0.5f;
    servoUpdate();
    EXPECT_NEAR(1750, out(0), 0.01f);
    EXPECT_NEAR(1250, out(1), 0.01f);
    EXPECT_EQ(0, saturated[0]);

    // limited to max, and the mixer is told
    mixerServo[0] = 1.0f;
    servoUpdate();
    EXPECT_NEAR(1900, out(0), 0.01f);
    EXPECT_GT(saturated[0], 0);
}

TEST_F(ServoTest, BusOnlyServoStaysInTheBusRange)
{
    busServoCount = 18;
    servoParams_SystemArray[10].max = 1000;
    servoParams_SystemArray[10].rpos = 1000;
    servoParams_SystemArray[10].min = -1000;
    servoParams_SystemArray[10].rneg = 1000;
    init();

    EXPECT_EQ(BUS_SERVO_MIN_SIGNAL, servoSignalMin(10));
    EXPECT_EQ(BUS_SERVO_MAX_SIGNAL, servoSignalMax(10));
    EXPECT_EQ(BUS_SERVO_MAX_SIGNAL - 1500, servoTravelMax(10));
    EXPECT_EQ(BUS_SERVO_MIN_SIGNAL - 1500, servoTravelMin(10));
    // the stored travel is not changed
    EXPECT_EQ(1000, servoParams_SystemArray[10].max);

    mixerServo[10] = 1.0f;
    servoUpdate();
    EXPECT_NEAR(BUS_SERVO_MAX_SIGNAL, out(10), 0.01f);
    EXPECT_GT(saturated[10], 0);

    mixerServo[10] = -1.0f;
    servoUpdate();
    EXPECT_NEAR(BUS_SERVO_MIN_SIGNAL, out(10), 0.01f);
}

TEST_F(ServoTest, NarrowBandServoOnAPinKeepsItsRangeWithABus)
{
    // 760us tail servo on S4, and an SBUS output sending S1-S18 too
    busServoCount = 18;
    servoParams_SystemArray[3].mid = 760;
    servoParams_SystemArray[3].min = -300;
    servoParams_SystemArray[3].max = 300;
    servoParams_SystemArray[3].rneg = 300;
    servoParams_SystemArray[3].rpos = 300;
    init();

    EXPECT_TRUE(isBusServo(3));
    EXPECT_EQ(PWM_SERVO_PULSE_MIN, servoSignalMin(3));
    EXPECT_NEAR(760, out(3), 0.01f);

    mixerServo[3] = -1.0f;
    servoUpdate();
    EXPECT_NEAR(460, out(3), 0.01f);
    EXPECT_EQ(0, saturated[3]);
}

TEST_F(ServoTest, RateIsNotCutForTravelTheOutputDoesNotReach)
{
    // 2000 + 1000 us would allow 316 Hz only, but the pulse stops at 2500 us
    servoParams_SystemArray[1].mid = 2000;
    servoParams_SystemArray[1].max = 1000;
    init();
    EXPECT_EQ(DEFAULT_SERVO_RATE, servoParams_SystemArray[0].rate);
    EXPECT_EQ(DEFAULT_SERVO_RATE, servoParams_SystemArray[1].rate);

    // a pulse that is sent still limits the rate of every servo on the timer: 950000 / 2500
    servoParams_SystemArray[0].rate = 400;
    servoParams_SystemArray[1].rate = 400;
    servoParams_SystemArray[2].rate = 400;
    servoParams_SystemArray[3].rate = 400;
    init();
    EXPECT_EQ(380, servoParams_SystemArray[0].rate);
}

TEST_F(ServoTest, CenterOutsideTheBusRangeIsHeldAtTheEdge)
{
    // a 760us center on a servo that is only on the bus has no travel left
    busServoCount = 18;
    servoParams_SystemArray[8].mid = 760;
    init();

    mixerServo[8] = 0.2f;
    servoUpdate();
    EXPECT_NEAR(BUS_SERVO_MIN_SIGNAL, out(8), 0.01f);
}

TEST_F(ServoTest, CyclicServosSlowDownTogether)
{
    // 0.1 per update at 2 ms: 1200 * 0.002 / 24
    for (int i = 0; i < 3; i++) {
        servoParams_SystemArray[i].speed = 24;
    }
    init();

    mixerServo[0] = 0.5f;
    mixerServo[1] = 0.25f;
    mixerServo[2] = -0.5f;
    servoUpdate();

    // the fastest is held to the limit, the others by the same ratio: the swash keeps its tilt
    EXPECT_NEAR(1500 + 500 * 0.1f, out(0), 0.01f);
    EXPECT_NEAR(1500 + 500 * 0.05f, out(1), 0.01f);
    EXPECT_NEAR(1500 - 500 * 0.1f, out(2), 0.01f);
}

TEST_F(ServoTest, TailServoHasItsOwnSpeedLimit)
{
    servoParams_SystemArray[3].speed = 24;
    init();

    mixerServo[0] = 0.5f;
    mixerServo[3] = 1.0f;
    servoUpdate();

    EXPECT_NEAR(1750, out(0), 0.01f);
    EXPECT_NEAR(1500 + 500 * 0.1f, out(3), 0.01f);
}

TEST_F(ServoTest, OverrideOnlyWhileDisarmed)
{
    init();
    mixerServo[0] = 0.2f;

    setServoOverride(0, 500);
    servoUpdate();
    EXPECT_NEAR(1750, out(0), 0.01f);

    armingFlags = ARMED;
    servoUpdate();
    EXPECT_NEAR(1600, out(0), 0.01f);

    armingFlags = 0;
    setServoOverride(0, SERVO_OVERRIDE_OFF);
    servoUpdate();
    EXPECT_NEAR(1600, out(0), 0.01f);
}

TEST_F(ServoTest, BusServoOverride)
{
    busServoCount = 18;
    init();
    setServoOverride(15, -200);
    servoUpdate();
    EXPECT_NEAR(1400, out(15), 0.01f);
    setServoOverride(15, SERVO_OVERRIDE_OFF);
}
