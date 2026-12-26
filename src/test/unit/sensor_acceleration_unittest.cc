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

extern "C" {
uint8_t debugMode;
int32_t debug[DEBUG_VALUE_COUNT];
uint8_t detectedSensors[SENSOR_INDEX_COUNT];

gyroDev_t *gyroActiveDev(void) { return &gyroDevice; }
const mpuDetectionResult_t *gyroMpuDetectionResult(void) { return &mpuDetection; }
void sensorsSet(uint32_t) {}
void saveConfigAndNotify(void) {}
void boardAutoAlignProcessSample(const float *) {}
}

struct Alignment { int roll; int pitch; int yaw; };

class AccelerationTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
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
        // Negative angles are stored as uint16_t, like MSP and the CLI do
        boardAlignmentMutable()->rollDegrees = (uint16_t)a.roll;
        boardAlignmentMutable()->pitchDegrees = (uint16_t)a.pitch;
        boardAlignmentMutable()->yawDegrees = (uint16_t)a.yaw;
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
        while (!accIsCalibrationComplete()) {
            sample(x, y, z);
        }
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
