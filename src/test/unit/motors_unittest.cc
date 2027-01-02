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

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "config/feature.h"
#include "drivers/motor.h"
#include "fc/runtime_config.h"
#include "flight/mixer.h"
#include "flight/motors.h"
#include "flight/pid.h"
#include "pg/motor.h"
#include "sensors/gyro.h"
}

namespace {
constexpr int LOOP_US = 1000;
constexpr float LOOP_DT = LOOP_US * 1e-6f;
constexpr float STEP = MOTOR_OVERRIDE_RATE * LOOP_DT;
constexpr int TAIL = 1;

timeUs_t now;
float mixerOutput[MAX_SUPPORTED_MOTORS];
float written[MAX_SUPPORTED_MOTORS];
}

extern "C" {
uint8_t armingFlags;
gyro_t gyro;

uint32_t micros(void) { return now; }
void delay(uint32_t) {}
float pidGetDT(void) { return LOOP_DT; }
float mixerGetOutput(uint8_t index) { return mixerOutput[index - MIXER_MOTOR_OFFSET]; }
bool featureIsEnabled(const uint32_t) { return false; }
void motorDevInit(const motorDevConfig_t *, uint8_t) {}
void motorWriteAll(float *values) { memcpy(written, values, sizeof(written)); }
}

class MotorOverrideTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        now = 1000000;
        armingFlags = 0;
        memset(mixerOutput, 0, sizeof(mixerOutput));
        pgResetAll();
        motorConfigMutable()->dev.ioTags[0] = 1;
        motorConfigMutable()->dev.ioTags[1] = 2;
        motorConfigMutable()->dev.ioTags[2] = IO_TAG_NONE;
        motorInit();
        resetMotorOverride();
        motorStop();
    }

    float Update()
    {
        now += LOOP_US;
        motorUpdate(now);
        return written[TAIL];
    }

    void Set(int value) { setMotorOverride(TAIL, value, 0); }

    // Loops until the output reaches the override
    int LoopsTo(int value)
    {
        for (int i = 1; i <= 10000; i++)
            if (fabsf(Update() - value / 1000.0f) < 1e-6f)
                return i;
        return -1;
    }
};

// Every case for both directions of rotation
class MotorOverrideDirTest : public MotorOverrideTest, public ::testing::WithParamInterface<int> {};

INSTANTIATE_TEST_SUITE_P(BothDirections, MotorOverrideDirTest, ::testing::Values(1, -1));

TEST_P(MotorOverrideDirTest, RampsUp)
{
    const int dir = GetParam();
    Set(dir * 500);
    EXPECT_NEAR(Update(), dir * STEP, 1e-6f);
    EXPECT_NEAR(LoopsTo(dir * 500), 2000, 5);
}

TEST_P(MotorOverrideDirTest, StopsAtOnce)
{
    const int dir = GetParam();
    Set(dir * 500);
    ASSERT_GT(LoopsTo(dir * 500), 0);
    Set(MOTOR_OVERRIDE_OFF);
    EXPECT_EQ(Update(), 0);
    EXPECT_FALSE(areMotorsRunning());
}

TEST_P(MotorOverrideDirTest, StopsAtOnceAfterTimeout)
{
    const int dir = GetParam();
    Set(dir * 500);
    ASSERT_GT(LoopsTo(dir * 500), 0);

    setMotorOverride(TAIL, dir * 500, MOTOR_OVERRIDE_TIMEOUT);
    for (int i = 0; i < MOTOR_OVERRIDE_TIMEOUT / LOOP_US; i++)
        ASSERT_NEAR(Update(), dir * 0.5f, 1e-6f);
    EXPECT_EQ(Update(), 0);
    EXPECT_EQ(Update(), 0);
}

TEST_P(MotorOverrideDirTest, SlowsDownAtOnceAndRampsUpFromThere)
{
    const int dir = GetParam();
    Set(dir * 500);
    ASSERT_GT(LoopsTo(dir * 500), 0);
    Set(dir * 200);
    EXPECT_NEAR(Update(), dir * 0.2f, 1e-6f);
    Set(dir * 300);
    EXPECT_NEAR(Update(), dir * (0.2f + STEP), 1e-6f);
    EXPECT_NEAR(LoopsTo(dir * 300), 400, 5);
}

TEST_P(MotorOverrideDirTest, ReversalRampsUpFromZero)
{
    const int dir = GetParam();
    Set(dir * 500);
    ASSERT_GT(LoopsTo(dir * 500), 0);
    Set(dir * -500);
    EXPECT_NEAR(Update(), dir * -STEP, 1e-6f);
    EXPECT_NEAR(LoopsTo(dir * -500), 2000, 5);
}

TEST_P(MotorOverrideDirTest, StopsAtOnceOnDisarm)
{
    const int dir = GetParam();
    ENABLE_ARMING_FLAG(ARMED);
    mixerOutput[TAIL] = dir * 0.5f;
    EXPECT_EQ(Update(), dir * 0.5f);    // no ramp while armed
    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_EQ(Update(), 0);
}

TEST_F(MotorOverrideTest, LimitedToFullOutput)
{
    Set(-1500);
    EXPECT_GT(LoopsTo(-1000), 0);
    EXPECT_NEAR(Update(), -1, 1e-6f);
}
