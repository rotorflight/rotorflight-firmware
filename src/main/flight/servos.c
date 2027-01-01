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

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#ifdef USE_SERVOS

#include "build/build_config.h"

#include "common/maths.h"

#include "config/config.h"
#include "config/config_reset.h"

#include "drivers/time.h"
#include "drivers/dma_reqmap.h"
#include "drivers/motor.h"
#include "drivers/pwm_output.h"
#include "drivers/timer.h"

#include "sensors/gyro.h"

#include "fc/runtime_config.h"

#include "flight/servos.h"
#include "flight/mixer.h"

#include "pg/servos.h"
#include "pg/bus_servo.h"
#include "pg/motor.h"

#include "rx/rx.h"


// Servo N is PWM output N if the board has a pin for it, and bus channel N if
// a bus output sends it. servoCount covers both, so every servo in use goes
// through servoUpdate().
static FAST_DATA_ZERO_INIT uint8_t      servoCount;         // the larger of the two below
static FAST_DATA_ZERO_INIT uint8_t      servoPwmCount;      // up to the last PWM output with a pin
static FAST_DATA_ZERO_INIT uint8_t      servoBusCount;      // servos the bus outputs send
static FAST_DATA_ZERO_INIT uint8_t      servoCountRefresh;  // updates left until the count is worked out again
static FAST_DATA_ZERO_INIT uint32_t     servoPwmMask;       // servos with a PWM pin

static FAST_DATA_ZERO_INIT float        servoInput[MAX_SUPPORTED_SERVOS];
static FAST_DATA_ZERO_INIT float        servoOutput[MAX_SUPPORTED_SERVOS];
static FAST_DATA_ZERO_INIT float        servoResolution[MAX_SUPPORTED_SERVOS];

static FAST_DATA_ZERO_INIT int16_t      servoOverride[MAX_SUPPORTED_SERVOS];

static FAST_DATA_ZERO_INIT timerChannel_t servoChannel[MAX_SUPPORTED_PWM_SERVOS];

static FAST_DATA_ZERO_INIT bool         servoInputSet[MAX_SUPPORTED_SERVOS];


// Every servo has one list whether it is on a PWM output, a bus or both
STATIC_ASSERT(MAX_SUPPORTED_SERVOS >= MAX_SUPPORTED_PWM_SERVOS, servo_list_shorter_than_pwm_outputs);
STATIC_ASSERT(MAX_SUPPORTED_PWM_SERVOS <= 32, servo_pwm_mask_too_small);

uint8_t getServoCount(void)
{
    return servoCount;
}

uint8_t getPwmServoCount(void)
{
    return servoPwmCount;
}

/*
 * The bus channel counts can change while running (MSP), so the count is
 * worked out again every 256 updates rather than on every one (it searches the
 * serial port configuration), and at once when MSP changes them.
 */
void servoUpdateCount(void)
{
    servoBusCount = getBusServoCount();
    servoCount = MAX(servoPwmCount, servoBusCount);
}

bool isBusServo(uint8_t servo)
{
    return servo < servoBusCount;
}

bool hasServoPwmOutput(uint8_t servo)
{
    return servo < MAX_SUPPORTED_PWM_SERVOS && (servoPwmMask & BIT(servo));
}

// A servo with a pin keeps the PWM range when a bus sends it too, so a 760us
// servo on a pin is not cut off at 880us by an SBUS output on the side.
static bool servoHasBusRange(uint8_t servo)
{
    return isBusServo(servo) && !hasServoPwmOutput(servo);
}

int servoSignalMin(uint8_t servo)
{
    return servoHasBusRange(servo) ? BUS_SERVO_MIN_SIGNAL : PWM_SERVO_PULSE_MIN;
}

int servoSignalMax(uint8_t servo)
{
    return servoHasBusRange(servo) ? BUS_SERVO_MAX_SIGNAL : PWM_SERVO_PULSE_MAX;
}

int servoTravelMin(uint8_t servo)
{
    const servoParam_t *param = servoParams(servo);
    return MAX(param->min, servoSignalMin(servo) - param->mid);
}

int servoTravelMax(uint8_t servo)
{
    const servoParam_t *param = servoParams(servo);
    return MIN(param->max, servoSignalMax(servo) - param->mid);
}

uint16_t getServoOutput(uint8_t servo)
{
    if (servo >= MAX_SUPPORTED_SERVOS) {
        return 0;
    }
    return lrintf(servoOutput[servo]);
}

float getServoOutputFloat(uint8_t servo)
{
    if (servo >= MAX_SUPPORTED_SERVOS) {
        return 0;
    }
    return servoOutput[servo];
}

// Lapse time of an override set with a timeout (MSP_SET_SERVO_OVERRIDE with the
// optional timeout field). An override set without one stays until cleared.
static timeMs_t servoOverrideExpiryMs[MAX_SUPPORTED_SERVOS];
static bool     servoOverrideTimed[MAX_SUPPORTED_SERVOS];

static int16_t servoCurrentOverride(uint8_t servo)
{
    if (servoOverrideTimed[servo] && OVERRIDE_EXPIRED(millis(), servoOverrideExpiryMs[servo])) {
        servoOverride[servo] = SERVO_OVERRIDE_OFF;
        servoOverrideTimed[servo] = false;
    }
    return servoOverride[servo];
}

bool hasServoOverride(uint8_t servo)
{
    const int16_t ovr = servoCurrentOverride(servo);
    return (ovr >= SERVO_OVERRIDE_MIN && ovr <= SERVO_OVERRIDE_MAX);
}

int16_t getServoOverride(uint8_t servo)
{
    return servoCurrentOverride(servo);
}

int16_t setServoOverride(uint8_t servo, int16_t val)
{
    servoOverrideTimed[servo] = false;
    return servoOverride[servo] = val;
}

void setServoOverrideTimed(uint8_t servo, int16_t val, uint16_t timeoutMs)
{
    servoOverride[servo] = val;
    servoOverrideExpiryMs[servo] = OVERRIDE_EXPIRY_MS(millis(), timeoutMs);
    servoOverrideTimed[servo] = true;
}

bool isServoOverrideActive(void)
{
    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        if (hasServoOverride(i))
            return true;
    }
    return false;
}

#ifdef USE_MOTOR

#define TAIL_SERVO_INDEX  3
#define TAIL_MOTOR_INDEX  1

tailOutput_e getTailOutput(void)
{
    const bool servoPin = servoConfig()->ioTags[TAIL_SERVO_INDEX] != IO_TAG_NONE;
    const bool motorPin = motorConfig()->dev.ioTags[TAIL_MOTOR_INDEX] != IO_TAG_NONE;

    if (servoPin)
        return motorPin ? TAIL_OUTPUT_BOTH : TAIL_OUTPUT_SERVO;
    else
        return motorPin ? TAIL_OUTPUT_MOTOR : TAIL_OUTPUT_NONE;
}

// Whether `timer` also drives one of `tags` other than `skip`. A timer runs
// at one rate, so a servo and a motor can't share it.
static bool timerSharedWith(const timerHardware_t *timer, const ioTag_t *tags, int count, int skip)
{
    if (!timer)
        return false;

    for (int i = 0; i < count; i++) {
        if (i != skip && tags[i] != IO_TAG_NONE) {
            const timerHardware_t *other = timerGetConfiguredByTag(tags[i]);
            if (other && other->tim == timer->tim)
                return true;
        }
    }
    return false;
}

// DShot without bitbang needs a free DMA stream for the pin's timer, found
// and claimed the way pwm_output_dshot.c does. Advice only: the protocol can
// change after the pin moved, and a motor that fails to set up blocks
// arming (isMotorInitFailed()).
static tailOutputResult_e checkTailPinDshotDma(const timerHardware_t *timer)
{
#if defined(USE_DSHOT) && defined(USE_TIMER_DMA)
    const motorDevConfig_t *dev = &motorConfig()->dev;

    if (!checkMotorProtocolDshot(dev))
        return TAIL_OUTPUT_OK;
#ifdef USE_DSHOT_BITBANG
    if (isDshotBitbangActive(dev))
        return TAIL_OUTPUT_OK;
#endif

    const dmaResource_t *dmaRef = NULL;
    bool burst = false;
#ifdef USE_DSHOT_DMAR
    if (dev->useBurstDshot == DSHOT_DMAR_ON ||
        (dev->useBurstDshot == DSHOT_DMAR_AUTO && !dev->useDshotTelemetry)) {
        dmaRef = timer->dmaTimUPRef;
        burst = true;
    } else
#endif
    {
#if defined(USE_DMA_SPEC)
        const dmaChannelSpec_t *spec = dmaGetChannelSpecByTimer(timer);
        dmaRef = spec ? spec->ref : NULL;
#else
        dmaRef = timer->dmaRef;
#endif
    }
    if (!dmaRef)
        return TAIL_OUTPUT_ERR_NO_DMA;

    // Taken by something else now, it would be taken at boot too and the
    // motors would not start. Burst DShot shares the timer's update stream,
    // so one already held for this timer is fine.
    const resourceOwner_t *owner = dmaGetOwner(dmaGetIdentifier(dmaRef));
    if (owner->owner == OWNER_FREE)
        return TAIL_OUTPUT_OK;
    if (burst && owner->owner == OWNER_TIMUP &&
        owner->resourceIndex == timerGetTIMNumber(timer->tim))
        return TAIL_OUTPUT_OK;

    return TAIL_OUTPUT_ERR_DMA_IN_USE;
#else
    UNUSED(timer);
    return TAIL_OUTPUT_OK;
#endif
}

// Moves the tail pin between SERVO 4 and MOTOR 2 in the config, like
// `resource SERVO 4 NONE` + `resource MOTOR 2 <pin>` would. Not saved, and
// only used after a reboot. Refused while armed, so a later save can't
// write a change made in flight.
tailOutputResult_e setTailOutput(tailOutput_e output)
{
    const tailOutput_e current = getTailOutput();

    if (output != TAIL_OUTPUT_SERVO && output != TAIL_OUTPUT_MOTOR)
        return TAIL_OUTPUT_ERR_INVALID;

    if (ARMING_FLAG(ARMED))
        return TAIL_OUTPUT_ERR_ARMED;

    if (output == current)
        return TAIL_OUTPUT_OK;

    if (current != TAIL_OUTPUT_SERVO && current != TAIL_OUTPUT_MOTOR)
        return TAIL_OUTPUT_ERR_CUSTOM;

    if (output == TAIL_OUTPUT_MOTOR) {
        const ioTag_t tag = servoConfig()->ioTags[TAIL_SERVO_INDEX];

        const timerHardware_t *timer = timerGetConfiguredByTag(tag);

        if (motorConfig()->dev.ioTags[0] == IO_TAG_NONE)
            return TAIL_OUTPUT_ERR_NO_MAIN_MOTOR;
        if (!timer)
            return TAIL_OUTPUT_ERR_NO_TIMER;
        if (timerSharedWith(timer, servoConfig()->ioTags, MAX_SUPPORTED_PWM_SERVOS, TAIL_SERVO_INDEX))
            return TAIL_OUTPUT_ERR_TIMER_SHARED;

        const tailOutputResult_e dma = checkTailPinDshotDma(timer);
        if (dma != TAIL_OUTPUT_OK)
            return dma;

        servoConfigMutable()->ioTags[TAIL_SERVO_INDEX] = IO_TAG_NONE;
        motorConfigMutable()->dev.ioTags[TAIL_MOTOR_INDEX] = tag;
    }
    else {
        const ioTag_t tag = motorConfig()->dev.ioTags[TAIL_MOTOR_INDEX];
        const timerHardware_t *timer = timerGetConfiguredByTag(tag);

        if (!timer)
            return TAIL_OUTPUT_ERR_NO_TIMER;
        if (timerSharedWith(timer, motorConfig()->dev.ioTags, MAX_SUPPORTED_MOTORS, TAIL_MOTOR_INDEX))
            return TAIL_OUTPUT_ERR_TIMER_SHARED;

        // Motors are counted up to the first one without a pin, so MOTOR 3
        // and on would stop with MOTOR 2 empty: leave such a setup alone.
        for (int i = TAIL_MOTOR_INDEX + 1; i < MAX_SUPPORTED_MOTORS; i++) {
            if (motorConfig()->dev.ioTags[i] != IO_TAG_NONE)
                return TAIL_OUTPUT_ERR_CUSTOM;
        }

        motorConfigMutable()->dev.ioTags[TAIL_MOTOR_INDEX] = IO_TAG_NONE;
        servoConfigMutable()->ioTags[TAIL_SERVO_INDEX] = tag;
    }

    return TAIL_OUTPUT_OK;
}

#endif // USE_MOTOR

void validateAndFixServoConfig(void)
{
    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        volatile servoParam_t *servo = servoParamsMutable(i);

#ifndef USE_SERVO_GEOMETRY_CORRECTION
        servo->flags &= ~SERVO_FLAG_GEO_CORR;
#endif

        // The center may be anywhere a PWM output can go (760us servos too).
        // On a bus the output is kept in the bus range when it is worked out.
        servo->mid = constrain(servo->mid, PWM_SERVO_PULSE_MIN, PWM_SERVO_PULSE_MAX);

        // Constrain travel to valid offset limits. The signal range is not
        // applied here: min/max keep what was set, and servoTravelMin/Max()
        // limit them against the center and the servo's output when the
        // output is worked out, so a servo moved to another output or a
        // center moved back gets the full travel again.
        servo->min = constrain(servo->min, SERVO_LIMIT_MIN, 0);
        servo->max = constrain(servo->max, 0, SERVO_LIMIT_MAX);
    }
}

void servoInit(void)
{
    const ioTag_t *ioTags = servoConfig()->ioTags;
    const timerHardware_t *timer[MAX_SUPPORTED_SERVOS];
    uint32_t rates[MAX_SUPPORTED_SERVOS];
    uint8_t index, jndex;

    for (index = 0; index < MAX_SUPPORTED_SERVOS; index++)
    {
        servoOutput[index] = servoParams(index)->mid;
        servoOverride[index] = SERVO_OVERRIDE_OFF;
        servoOverrideTimed[index] = false;
        // The speed limits start from the first mixer output
        servoInput[index] = 0;
        servoInputSet[index] = false;
    }

    // An output without a pin is skipped, not the end of the list: SERVO 4
    // is empty when its pin drives the tail motor, and servos 5 on must
    // still work. Its channel stays unset, so servoSetOutput() skips it.
    servoPwmCount = 0;
    servoPwmMask = 0;

    for (index = 0; index < MAX_SUPPORTED_PWM_SERVOS; index++)
    {
        const ioTag_t tag = ioTags[index];

        timer[index] = tag ? timerAllocate(tag, OWNER_SERVO, RESOURCE_INDEX(index)) : NULL;

        if (!timer[index])
            continue;

        const IO_t io = IOGetByTag(tag);

        IOInit(io, OWNER_SERVO, RESOURCE_INDEX(index));
#if defined(STM32F4) || defined(STM32F7) || defined(STM32H7) || defined(STM32G4)
        IOConfigGPIOAF(io, IOCFG_AF_PP, timer[index]->alternateFunction);
#else
        IOConfigGPIO(io, IOCFG_AF_PP);
#endif

        servoPwmCount = index + 1;
        servoPwmMask |= BIT(index);
    }

    servoUpdateCount();

    for (index = 0; index < servoPwmCount; index++)
    {
        if (!timer[index])
            continue;

        uint32_t update_rate = servoParams(index)->rate;

        for (jndex = 0; jndex < servoPwmCount; jndex++) {
            if (timer[jndex] && timer[index]->tim == timer[jndex]->tim) {
                // the longest pulse sent, which a max beyond the signal range does not reach
                uint32_t maxpulse = servoParams(jndex)->mid + servoTravelMax(jndex);
                uint32_t maxrate = MIN(servoParams(jndex)->rate, 950000 / maxpulse);  // 1000000 / (maxpulse +5%)
                if (maxrate < update_rate)
                    update_rate = maxrate;
            }
        }

        rates[index] = constrain(update_rate, SERVO_RATE_MIN, SERVO_RATE_MAX);
    }

    for (index = 0; index < servoPwmCount; index++)
    {
        if (!timer[index])
            continue;

        const uint32_t timer_clock = timerClock(timer[index]->tim);
        const uint32_t update_rate = rates[index];
        uint32_t timebase;

        servoParamsMutable(index)->rate = update_rate;

        if (update_rate > 500) {
            const uint32_t timer_rate = update_rate * 64000;
            const uint32_t timer_div = (timer_clock + timer_rate - 1) / timer_rate;
            timebase = timer_clock / timer_div;
        }
        else if (update_rate > 154 && timer_clock % 10000000 == 0) {
            timebase = 10000000;
        }
        else if (update_rate > 124 && timer_clock % 8000000 == 0) {
            timebase = 8000000;
        }
        else if (update_rate > 77 && timer_clock % 5000000 == 0) {
            timebase = 5000000;
        }
        else if (update_rate > 62 && timer_clock % 4000000 == 0) {
            timebase = 4000000;
        }
        else if (update_rate > 31 && timer_clock % 2000000 == 0) {
            timebase = 2000000;
        }
        else {
            timebase = 1000000;
        }

        servoResolution[index] = timebase * 1e-6f;

        pwmOutConfig(&servoChannel[index], timer[index], timebase, timebase / update_rate, 0, 0);
    }
}

void servoShutdown(void)
{
    for (int index = 0; index < MAX_SUPPORTED_PWM_SERVOS; index++)
    {
        if (servoChannel[index].ccr) {
            *servoChannel[index].ccr = 0;
            servoChannel[index].ccr = NULL;
        }
    }

    delay(100);
}

static inline void servoSetOutput(uint8_t index, float pos)
{
    servoOutput[index] = pos;

    if (index < MAX_SUPPORTED_PWM_SERVOS && servoChannel[index].ccr)
        *servoChannel[index].ccr = lrintf(pos * servoResolution[index]);
}

static inline float limitTravel(uint8_t servo, float pos, float min, float max)
{
    if (pos > max) {
        mixerSaturateServoOutput(servo);
        return max;
    } else if (pos < min) {
        mixerSaturateServoOutput(servo);
        return min;
    }
    return pos;
}

static inline float limitSpeed(float old, float new, float speed)
{
    float rate = 1200 * pidGetDT() / speed;
    float diff = new - old;

    if (diff > rate)
        new = old + rate;
    else if (diff < -rate)
        new = old - rate;

    return new;
 }

 static inline float limitRatio(float old, float new, float ratio)
 {
    return old + (new - old) * ratio;
 }

#ifdef USE_SERVO_GEOMETRY_CORRECTION
// The servo arm lifts its link by sin(angle). For the link to follow the mixer linearly, the
// arm turns asin(k·x)/k, where k is 50° in rad (1.0 == 50° of arm rotation). The slope at the
// centre is 1: small and medium moves keep the calibrated gain, the correction only adds
// rotation towards the ends. Beyond |k·x| = 1 the output stays at 90°.
#define SERVO_GEOMETRY_K 0.8726646260f   // 50° in rad

float geometryCorrection(float pos)
{
    const float height = constrainf(pos * SERVO_GEOMETRY_K, -1, 1);

    return asin_approx(height) / SERVO_GEOMETRY_K;
}
#endif

void servoUpdate(void)
{
    float input[MAX_SUPPORTED_SERVOS];
    float cyclic_ratio = 1;

    if (!servoCountRefresh--)
        servoUpdateCount();

    for (int i = 0; i < servoCount; i++)
    {
        const servoParam_t *servo = servoParams(i);

        if (!ARMING_FLAG(ARMED) && hasServoOverride(i))
            input[i] = servoOverride[i] / 1000.0f;
        else
            input[i] = mixerGetServoOutput(i);

#ifdef USE_SERVO_GEOMETRY_CORRECTION
        if (servo->flags & SERVO_FLAG_GEO_CORR)
            input[i] = geometryCorrection(input[i]);
#endif

        if (servo->speed && mixerIsCyclicServo(i)) {
            const float limit = 1200 * pidGetDT() / servo->speed;
            const float speed = fabsf(input[i] - servoInput[i]);
            if (speed > limit)
                cyclic_ratio = fminf(cyclic_ratio, limit / speed);
        }
    }

    for (int i = 0; i < servoCount; i++)
    {
        const servoParam_t *servo = servoParams(i);
        float pos = input[i];

        if (servo->speed > 0 && servoInputSet[i]) {
            if (mixerIsCyclicServo(i))
                pos = limitRatio(servoInput[i], pos, cyclic_ratio);
            else
                pos = limitSpeed(servoInput[i], pos, servo->speed);
        }

        servoInput[i] = pos;
        servoInputSet[i] = true;

        if (servo->flags & SERVO_FLAG_REVERSED)
            pos = -pos;

        float scale = (pos > 0) ? servo->rpos : servo->rneg;

        pos = limitTravel(i, scale * pos, servoTravelMin(i), servoTravelMax(i));

        // A center outside the signal range leaves no travel to limit with
        pos = constrainf(servo->mid + pos, servoSignalMin(i), servoSignalMax(i));

        servoSetOutput(i, pos);
    }
}

#endif
