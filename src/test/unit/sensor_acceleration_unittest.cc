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

/*
 * Accelerometer calibration and the board alignment it was taken with
 * (sensors/acceleration.c, acceleration_init.c, boardalignment.c).
 */

#include <stdint.h>
#include <stdbool.h>

extern "C" {
#include "platform.h"

#include "build/debug.h"

#include "common/axis.h"
#include "common/filter.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_fake.h"

#include "pg/accel.h"
#include "pg/boardalignment.h"
#include "pg/pg.h"

#include "sensors/acceleration.h"
#include "sensors/acceleration_init.h"
#include "sensors/boardalignment.h"
#include "sensors/sensors.h"
}

#include "gtest/gtest.h"

static gyroDev_t gyroDevice;
static mpuDetectionResult_t mpuDetection;

struct Alignment { int roll; int pitch; int yaw; };

static void setAlignment(const Alignment &a)
{
    // Negative angles are stored as uint16_t, like MSP and the CLI do
    boardAlignmentMutable()->rollDegrees = (uint16_t)a.roll;
    boardAlignmentMutable()->pitchDegrees = (uint16_t)a.pitch;
    boardAlignmentMutable()->yawDegrees = (uint16_t)a.yaw;
}

// Alignment found by the auto-align with the next sample
static const Alignment *autoAlignResult;

extern "C" {
uint8_t debugMode;
int32_t debug[DEBUG_VALUE_COUNT];
uint8_t detectedSensors[SENSOR_INDEX_COUNT];

gyroDev_t *gyroActiveDev(void) { return &gyroDevice; }
const mpuDetectionResult_t *gyroMpuDetectionResult(void) { return &mpuDetection; }
void sensorsSet(uint32_t) {}
void saveConfigAndNotify(void) {}

void boardAutoAlignProcessSample(const float *)
{
    if (autoAlignResult) {
        setAlignment(*autoAlignResult);
        initBoardAlignment(boardAlignment());
        autoAlignResult = nullptr;
    }
}
}

class AccelerationTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        autoAlignResult = nullptr;
        boot();
    }

    void boot(void)
    {
        setAccelerationTrims(&accelerometerConfigMutable()->accZero);
        initBoardAlignment(boardAlignment());
        ASSERT_TRUE(accInit(0));
    }

    void align(const Alignment &a)
    {
        setAlignment(a);
        initBoardAlignment(boardAlignment());
    }

    void sample(int x, int y, int z)
    {
        rollAndPitchTrims_t trims = {};
        fakeAccSet(&acc.dev, x, y, z);
        accUpdate(0, &trims);
    }

    void calibrate(int x, int y, int z)
    {
        accStartCalibration();
        EXPECT_EQ(400, finishCalibration(x, y, z));
    }

    // Returns the number of samples it took
    int finishCalibration(int x, int y, int z)
    {
        int count = 0;
        while (!accIsCalibrationComplete() && count < 1000) {
            sample(x, y, z);
            count++;
        }
        return count;
    }

    // 1G up in the frame in use, the trims are rounded to integers
    void expectLevel(int x, int y, int z)
    {
        sample(x, y, z);
        EXPECT_NEAR(0, acc.accADC[X], 1.1f);
        EXPECT_NEAR(0, acc.accADC[Y], 1.1f);
        EXPECT_NEAR(256, acc.accADC[Z], 1.1f);
    }
};

TEST_F(AccelerationTest, UncalibratedAtAnyAlignment)
{
    for (int roll = -180; roll <= 360; roll += 90) {
        for (int pitch = -180; pitch <= 360; pitch += 90) {
            for (int yaw = -180; yaw <= 360; yaw += 90) {
                align({ roll, pitch, yaw });
                boot();
                EXPECT_FALSE(accHasBeenCalibrated()) << roll << " " << pitch << " " << yaw;
            }
        }
    }
}

TEST_F(AccelerationTest, CalibratedInTheAlignedFrame)
{
    // Upside down, with a small bias on each axis
    align({ 180, 0, 0 });
    calibrate(10, -20, -250);
    EXPECT_TRUE(accHasBeenCalibrated());

    sample(10, -20, -250);
    EXPECT_NEAR(0, acc.accADC[X], 0.6f);
    EXPECT_NEAR(0, acc.accADC[Y], 0.6f);
    EXPECT_NEAR(256, acc.accADC[Z], 0.6f);
}

class AlignmentChangeTest : public AccelerationTest, public ::testing::WithParamInterface<Alignment> {};

TEST_P(AlignmentChangeTest, NeedsCalibrationAgain)
{
    calibrate(10, -20, 250);
    ASSERT_TRUE(accHasBeenCalibrated());

    align(GetParam());
    EXPECT_FALSE(accHasBeenCalibrated());

    // Also after a restart
    boot();
    EXPECT_FALSE(accHasBeenCalibrated());

    // Back to the alignment of the calibration
    align({ 0, 0, 0 });
    EXPECT_TRUE(accHasBeenCalibrated());

    align(GetParam());
    calibrate(10, -20, 250);
    EXPECT_TRUE(accHasBeenCalibrated());
    align({ 0, 0, 0 });
    EXPECT_FALSE(accHasBeenCalibrated());
}

INSTANTIATE_TEST_SUITE_P(Alignments, AlignmentChangeTest, ::testing::Values(
    Alignment{ 180,   0,   0 },
    Alignment{   0, 180,   0 },
    Alignment{   0,   0,  90 },
    Alignment{ 180, 180,   0 },
    Alignment{ -90,   0,   0 },
    Alignment{   0, -90, 270 },
    Alignment{   1,   0,   0 },
    Alignment{ -15,   0,   0 },
    Alignment{   0,  -1,   0 }
));

TEST_F(AccelerationTest, YawMovesTheTrimsToTheOtherAxis)
{
    // Why yaw counts as well: a level heli reads level until the board is turned
    calibrate(20, 0, 256);
    sample(20, 0, 256);
    EXPECT_NEAR(0, acc.accADC[X], 0.6f);
    EXPECT_NEAR(0, acc.accADC[Y], 0.6f);

    align({ 0, 0, 90 });
    sample(20, 0, 256);
    EXPECT_NEAR(-20, acc.accADC[X], 0.6f);
    EXPECT_NEAR(20, fabsf(acc.accADC[Y]), 0.6f);
}

TEST_F(AccelerationTest, StoredCalibrationStaysValid)
{
    // Stored before the alignment was part of the key
    align({ 180, 0, 90 });
    accelerometerConfigMutable()->accZero.values.calibrationCompleted = accelerationRuntime.calibrationKey;
    boot();
    EXPECT_TRUE(accHasBeenCalibrated());

    align({ 0, 0, 90 });
    EXPECT_FALSE(accHasBeenCalibrated());
    boot();
    EXPECT_FALSE(accHasBeenCalibrated());
}

TEST_F(AccelerationTest, NeverTheKeyWithoutTheAlignment)
{
    // The raw key of these is the one stored before the alignment was part of it
    for (const Alignment &a : { Alignment{ 20, -20, -32 }, Alignment{ 19, 20, 9 } }) {
        align(a);
        calibrate(10, -20, 250);
        EXPECT_NE(accelerationRuntime.calibrationKey, accelerometerConfig()->accZero.values.calibrationCompleted);
        boot();
        EXPECT_TRUE(accHasBeenCalibrated());

        align({ 0, 0, 0 });
        EXPECT_FALSE(accHasBeenCalibrated());
        boot();
        EXPECT_FALSE(accHasBeenCalibrated());
    }
}

TEST_F(AccelerationTest, RestoredBackupStaysValid)
{
    align({ 180, 0, 90 });
    calibrate(10, -20, -250);
    const flightDynamicsTrims_t backup = accelerometerConfig()->accZero;

    pgResetAll();
    boot();
    ASSERT_FALSE(accHasBeenCalibrated());

    // The calibration comes before the alignment in a CLI dump
    accelerometerConfigMutable()->accZero = backup;
    align({ 180, 0, 90 });
    boot();
    EXPECT_TRUE(accHasBeenCalibrated());
}

TEST_F(AccelerationTest, AlignmentStoredButNotAppliedYet)
{
    // CLI "set" without "save", or MSP while armed: the samples are still in the old frame
    setAlignment({ 180, 0, 0 });
    calibrate(10, -20, 250);
    expectLevel(10, -20, 250);

    // The calibration has saved the new alignment, the restart applies it
    boot();
    EXPECT_FALSE(accHasBeenCalibrated());

    calibrate(10, -20, -250);
    boot();
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, -250);
}

TEST_F(AccelerationTest, UnappliedAlignmentKeepsTheCalibrationInUse)
{
    calibrate(10, -20, 250);
    setAlignment({ 180, 0, 0 });
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, 250);

    boot();
    EXPECT_FALSE(accHasBeenCalibrated());
}

class ChangeWhileCalibratingTest : public AccelerationTest, public ::testing::WithParamInterface<int>
{
  protected:
    void startAndSample(int count)
    {
        accStartCalibration();
        for (int i = 0; i < count; i++) {
            sample(10, -20, -250);
        }
        ASSERT_FALSE(accIsCalibrationComplete());
    }
};

TEST_P(ChangeWhileCalibratingTest, ToAnotherAlignment)
{
    startAndSample(GetParam());
    align({ 180, 0, 0 });
    EXPECT_EQ(400, finishCalibration(10, -20, -250));
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, -250);
}

TEST_P(ChangeWhileCalibratingTest, ToNoAlignment)
{
    align({ 0, 180, 0 });
    startAndSample(GetParam());
    align({ 0, 0, 0 });
    EXPECT_EQ(400, finishCalibration(10, -20, 250));
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, 250);
}

TEST_P(ChangeWhileCalibratingTest, ThereAndBack)
{
    align({ 180, 0, 0 });
    startAndSample(GetParam());
    align({ 0, 0, 0 });
    sample(10, -20, -250);
    align({ 180, 0, 0 });
    EXPECT_EQ(400, finishCalibration(10, -20, -250));
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, -250);
}

TEST_P(ChangeWhileCalibratingTest, ByAutoAlign)
{
    static const Alignment result = { 180, 0, 0 };

    startAndSample(GetParam());
    autoAlignResult = &result;
    EXPECT_EQ(400, finishCalibration(10, -20, -250));
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, -250);
    // One sample from the old frame would show
    EXPECT_NEAR(256, acc.accADC[Z], 0.6f);
}

TEST_P(ChangeWhileCalibratingTest, SameAlignmentSentAgain)
{
    align({ 180, 0, 0 });
    startAndSample(GetParam());
    align({ 180, 0, 0 });
    for (int i = GetParam(); i < 400; i++) {
        EXPECT_FALSE(accIsCalibrationComplete());
        sample(10, -20, -250);
    }
    EXPECT_TRUE(accIsCalibrationComplete());
    EXPECT_TRUE(accHasBeenCalibrated());
}

TEST_P(ChangeWhileCalibratingTest, SaveAndRestart)
{
    calibrate(10, -20, 250);
    startAndSample(GetParam());

    // The trims are zero by now, they must not come back as a valid calibration
    const accelerometerConfig_t saved = *accelerometerConfig();
    finishCalibration(10, -20, 250);
    *accelerometerConfigMutable() = saved;
    boot();
    EXPECT_FALSE(accHasBeenCalibrated());

    calibrate(10, -20, 250);
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, 250);
}

TEST_P(ChangeWhileCalibratingTest, ConfigReloaded)
{
    calibrate(10, -20, 250);
    const accelerometerConfig_t saved = *accelerometerConfig();
    startAndSample(GetParam());

    // Brings back the old calibration, the next sample sets its trims to zero again
    *accelerometerConfigMutable() = saved;
    if (GetParam() < 399) {
        sample(10, -20, 250);
        EXPECT_FALSE(accHasBeenCalibrated());
    }

    finishCalibration(10, -20, 250);
    EXPECT_TRUE(accHasBeenCalibrated());
}

TEST_F(AccelerationTest, SaveBeforeTheFirstSampleKeepsTheCalibration)
{
    calibrate(10, -20, 250);
    accStartCalibration();

    const accelerometerConfig_t saved = *accelerometerConfig();
    finishCalibration(0, 0, 256);
    *accelerometerConfigMutable() = saved;
    boot();
    EXPECT_TRUE(accHasBeenCalibrated());
    expectLevel(10, -20, 250);
}

INSTANTIATE_TEST_SUITE_P(Samples, ChangeWhileCalibratingTest, ::testing::Values(1, 200, 398, 399));
