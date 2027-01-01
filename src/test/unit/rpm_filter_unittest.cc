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
#include "fc/runtime_config.h"
#include "flight/mixer.h"
#include "flight/motors.h"
#include "flight/rpm_filter.h"
#include "pg/mixer.h"
#include "scheduler/scheduler.h"
#include "sensors/gyro.h"
}

namespace {
constexpr float FILTER_RATE = 1000;
constexpr float MOTOR_RPM = 20000;
constexpr float MAIN_RATIO = 0.1f;
constexpr float TAIL_RATIO = 0.45f;
constexpr float MAIN_HZ = MOTOR_RPM * MAIN_RATIO / 60;

enum { PRESET_CUSTOM, PRESET_LOW, PRESET_TYPICAL, PRESET_HIGH };

bool featureEnabled;
uint32_t armingDisabled;
}

// Filters and configuration are the production code, only the inputs are stubbed.
extern "C" {
gyro_t gyro;

bool featureIsEnabled(const uint32_t mask) { return featureEnabled && mask == FEATURE_RPM_FILTER; }
void setArmingDisabled(armingDisableFlags_e flag) { armingDisabled |= flag; }
float getMainGearRatio(void) { return MAIN_RATIO; }
float getTailGearRatio(void) { return TAIL_RATIO; }
float getMotorRPMf(uint8_t) { return MOTOR_RPM; }
bool isMotorFastRpmSourceActive(uint8_t motor) { return motor == 0; }
float schedulerGetCycleTimeMultiplier(void) { return 1; }
}

class RpmFilterTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        gyro = {};
        gyro.filterRateHz = FILTER_RATE;
        featureEnabled = true;
        armingDisabled = 0;
        pgResetAll();
        mixerConfigMutable()->tail_rotor_mode = TAIL_MODE_VARIABLE;
    }

    // The same calls as in MSP_SET_FILTER_CONFIG
    void SetPreset(int preset)
    {
        rpmFilterConfigMutable()->preset = preset;
        validateAndFixRPMFilterConfig();
        rpmFilterInit();
    }

    void SetCustom(int axis, int bank, int source, int q)
    {
        rpmFilterConfigMutable()->custom.notch_source[axis][bank] = source;
        rpmFilterConfigMutable()->custom.notch_q[axis][bank] = q;
    }

    // Steady state gain for a sine on one axis
    float Gain(int axis, float hz)
    {
        const int settle = 3000, measure = 3000;
        double in = 0, out = 0;
        for (int i = 0; i < settle + measure; i++) {
            rpmFilterUpdate();
            const float x = sinf(fmodf(i * hz / FILTER_RATE, 1) * 2 * M_PIf);
            const float y = rpmFilterGyro(axis, x);
            if (i >= settle) {
                in += x * x;
                out += y * y;
            }
        }
        return sqrt(out / in);
    }

    void ExpectNotch(int axis, int harmonic)
    {
        EXPECT_LT(Gain(axis, harmonic * MAIN_HZ), 0.1f) << "axis " << axis << " harmonic " << harmonic;
    }

    void ExpectNoNotch(int axis, int harmonic)
    {
        EXPECT_GT(Gain(axis, harmonic * MAIN_HZ), 0.7f) << "axis " << axis << " harmonic " << harmonic;
    }

    void ExpectOff()
    {
        for (int axis = 0; axis < RPM_FILTER_AXIS_COUNT; axis++) {
            for (int harmonic = 1; harmonic <= 6; harmonic++) {
                EXPECT_FLOAT_EQ(1, Gain(axis, harmonic * MAIN_HZ));
            }
        }
    }
};

TEST_F(RpmFilterTest, HighPresetFiltersUpToSixthHarmonic)
{
    SetPreset(PRESET_HIGH);

    for (int harmonic = 1; harmonic <= 6; harmonic++) {
        ExpectNotch(FD_ROLL, harmonic);
        ExpectNotch(FD_PITCH, harmonic);
    }
    EXPECT_EQ(0u, armingDisabled);
}

// Issue #671
TEST_F(RpmFilterTest, LowerPresetDropsFormerNotches)
{
    SetPreset(PRESET_HIGH);
    ExpectNotch(FD_ROLL, 5);

    SetPreset(PRESET_LOW);

    for (int axis : { FD_ROLL, FD_PITCH }) {
        ExpectNotch(axis, 1);
        ExpectNotch(axis, 2);
        ExpectNotch(axis, 4);
        ExpectNoNotch(axis, 3);
        ExpectNoNotch(axis, 5);
        ExpectNoNotch(axis, 6);
    }
    ExpectNoNotch(FD_YAW, 3);
    ExpectNoNotch(FD_YAW, 4);
}

TEST_F(RpmFilterTest, RemovedCustomNotchStopsFiltering)
{
    SetCustom(FD_ROLL, 0, 11, 50);
    SetCustom(FD_ROLL, 1, 13, 50);
    SetPreset(PRESET_CUSTOM);
    ExpectNotch(FD_ROLL, 1);
    ExpectNotch(FD_ROLL, 3);

    SetCustom(FD_ROLL, 1, 0, 0);
    SetPreset(PRESET_CUSTOM);
    ExpectNotch(FD_ROLL, 1);
    ExpectNoNotch(FD_ROLL, 3);
}

// rpmFilterUpdate() loops until it has updated a number of banks, so it must
// not expect any when there are none left.
TEST_F(RpmFilterTest, NoNotchesLeftTurnsFilterOff)
{
    SetPreset(PRESET_HIGH);

    rpmFilterConfigMutable()->custom = {};
    SetPreset(PRESET_CUSTOM);

    ExpectOff();
}

// The bank count is 8 bits wide and wrapped to zero, which turned the filter off
TEST_F(RpmFilterTest, RepeatedInitKeepsFiltering)
{
    SetCustom(FD_ROLL, 0, 11, 50);
    for (int i = 0; i < 256; i++) {
        SetPreset(PRESET_CUSTOM);
        rpmFilterUpdate();
        ASSERT_NE(1, rpmFilterGyro(FD_ROLL, 1)) << "init " << i;
    }

    ExpectNotch(FD_ROLL, 1);
}

TEST_F(RpmFilterTest, InvalidSourceTurnsFilterOff)
{
    SetPreset(PRESET_HIGH);

    SetCustom(FD_ROLL, 1, 99, 50);
    SetPreset(PRESET_CUSTOM);

    EXPECT_TRUE(armingDisabled & ARMING_DISABLED_RPMFILTER);
    ExpectOff();
}

TEST_F(RpmFilterTest, DisabledFeatureTurnsFilterOff)
{
    SetPreset(PRESET_HIGH);

    featureEnabled = false;
    rpmFilterInit();

    ExpectOff();
}
