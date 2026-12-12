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

#include "common/utils.h"
#include "pg/pg.h"

#include "drivers/io.h"
#include "drivers/pwm_output.h"
#include "drivers/time.h"
#include "drivers/timer.h"
#include "fc/runtime_config.h"
#include "pg/servos.h"

#include "flight/servos.h"

// the storage PG_REGISTER would define (its designated initializer is not C++)
servoConfig_t servoConfig_System;
servoParam_t servoParams_SystemArray[MAX_SUPPORTED_SERVOS];

uint8_t armingFlags;

void IOInit(IO_t, resourceOwner_e, uint8_t) {}
IO_t IOGetByTag(ioTag_t) { return NULL; }
void IOConfigGPIO(IO_t, ioConfig_t) {}
const timerHardware_t *timerAllocate(ioTag_t, resourceOwner_e, uint8_t) { return NULL; }
uint32_t timerClock(TIM_TypeDef *) { return 0; }
void pwmOutConfig(timerChannel_t *, const timerHardware_t *, uint32_t, uint16_t, uint16_t, uint8_t) {}
void delay(timeMs_t) {}
timeMs_t millis(void) { return 0; }

float mixerGetOutput(uint8_t) { return 0; }
void mixerSaturateOutput(uint8_t) {}
bool mixerIsCyclicServo(uint8_t) { return false; }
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
