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

#pragma once

#include "config/config.h"

#include "pg/servos.h"

#define DEFAULT_SERVO_FLAGS      0
#define DEFAULT_SERVO_CENTER  1500
#define DEFAULT_SERVO_MIN     -700
#define DEFAULT_SERVO_MAX      700
#define DEFAULT_SERVO_SCALE    500
#define DEFAULT_SERVO_RATE     333
#define DEFAULT_SERVO_SPEED      0

#define SERVO_LIMIT_MIN      -1000
#define SERVO_LIMIT_MAX       1000
#define SERVO_SCALE_MIN         50
#define SERVO_SCALE_MAX       1000
#define SERVO_RATE_MIN          25
#define SERVO_RATE_MAX        5000
#define SERVO_SPEED_MIN          0
#define SERVO_SPEED_MAX      60000
#define SERVO_OVERRIDE_MIN   -2000
#define SERVO_OVERRIDE_MAX    2000
#define SERVO_OVERRIDE_OFF   (SERVO_OVERRIDE_MAX + 1)

enum {
    SERVO_FLAG_REVERSED     = BIT(0),
    SERVO_FLAG_GEO_CORR     = BIT(1),
    SERVO_FLAGS_ALL         = BIT(2) - 1,
};

void servoInit(void);
void servoUpdate(void);
void servoShutdown(void);

void validateAndFixServoConfig(void);

// Servos in use, S1 up to this: the larger of the PWM outputs this board has a
// pin for and the servos a configured bus output (SBUS, F.Bus) sends
uint8_t getServoCount(void);

// Servos with a PWM output, S1 up to this (an output in between may have no pin)
uint8_t getPwmServoCount(void);

// Work the servo count out again, after a bus channel count change. It is also
// done every 256 updates.
void servoUpdateCount(void);

// Whether servo N is sent on a bus output (SBUS, F.Bus)
bool isBusServo(uint8_t servo);

// Whether servo N has a PWM output pin
bool hasServoPwmOutput(uint8_t servo);

// Signal range of a servo's output in us: BUS_SERVO_MIN/MAX_SIGNAL for a servo
// only on a bus, the PWM range for one with a pin (760us servos), also when a
// bus sends it too: the bus output then limits its own channel.
int servoSignalMin(uint8_t servo);
int servoSignalMax(uint8_t servo);

// Travel either side of center actually used: min/max limited so the output
// stays in the servo's signal range at the current center. The stored min/max
// are not changed.
int servoTravelMin(uint8_t servo);
int servoTravelMax(uint8_t servo);

uint16_t getServoOutput(uint8_t servo);
// The same without rounding, for bus outputs with a finer resolution than 1us
float getServoOutputFloat(uint8_t servo);

int16_t getServoOverride(uint8_t servo);
int16_t setServoOverride(uint8_t servo, int16_t val);
void    setServoOverrideTimed(uint8_t servo, int16_t val, uint16_t timeoutMs);
bool    hasServoOverride(uint8_t servo);
bool    isServoOverrideActive(void);

// The tail pin (SERVO 4) drives either the tail servo or a tail motor as
// MOTOR 2. Read and set through MSP2_TAIL_MOTOR_OUTPUT.
typedef enum {
    TAIL_OUTPUT_SERVO = 0,      // the pin is SERVO 4, MOTOR 2 has none
    TAIL_OUTPUT_MOTOR = 1,      // the pin is MOTOR 2, SERVO 4 has none
    TAIL_OUTPUT_BOTH = 2,       // MOTOR 2 has a pin of its own
    TAIL_OUTPUT_NONE = 3,       // neither has a pin
} tailOutput_e;

typedef enum {
    TAIL_OUTPUT_OK = 0,
    TAIL_OUTPUT_ERR_CUSTOM = 1,         // BOTH or NONE: left alone
    TAIL_OUTPUT_ERR_NO_MAIN_MOTOR = 2,  // MOTOR 1 has no pin, so MOTOR 2 would be unused
    TAIL_OUTPUT_ERR_NO_TIMER = 3,       // the pin has no timer to drive an output
    TAIL_OUTPUT_ERR_TIMER_SHARED = 4,   // its timer also drives another servo (or motor)
    TAIL_OUTPUT_ERR_INVALID = 5,
    TAIL_OUTPUT_ERR_NO_DMA = 6,         // DShot without bitbang, and the pin has no DMA
    TAIL_OUTPUT_ERR_DMA_IN_USE = 7,     // DShot without bitbang, and the pin's DMA stream is taken
    TAIL_OUTPUT_ERR_ARMED = 8,          // armed: only reading is allowed
} tailOutputResult_e;

#ifdef USE_MOTOR
tailOutput_e getTailOutput(void);
tailOutputResult_e setTailOutput(tailOutput_e output);
#endif

#ifdef USE_SERVO_GEOMETRY_CORRECTION
float geometryCorrection(float pos);
#endif

