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
#include <string.h>
#include <math.h>

#include "platform.h"

#include "build/build_config.h"
#include "build/debug.h"

#include "common/filter.h"
#include "common/maths.h"

#include "config/feature.h"
#include "config/config.h"

#include "drivers/time.h"

#include "fc/runtime_config.h"
#include "fc/rc_controls.h"
#include "fc/rc.h"

#include "sensors/battery.h"
#include "sensors/gyro.h"

#include "rx/rx.h"

#include "flight/governor.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/setpoint.h"


// Headspeed quality levels
#define GOV_HS_DETECT_DELAY             200
#define GOV_HS_DETECT_RATIO             0.05f

// RPM glitch ratio
#define GOV_HS_GLITCH_DELTA             0.25f
#define GOV_HS_GLITCH_LIMIT             2.0f

// Lost headspeed levels
#define GOV_HS_INVALID_RATIO            0.01f
#define GOV_HS_INVALID_THROTTLE         0.10f

// Nominal battery cell voltage
#define GOV_NOMINAL_CELL_VOLTAGE        3.70f

// Motor constant K filter
#define GOV_RPM_K_CUTOFF                0.05f


//// Internal Data

typedef struct {

    // Governor type
    govMode_e       govMode;

    // Throttle channel type
    govThrottle_e   throttleType;

    // Governor features
    bool            useFallbackPrecomp;
    bool            useHsAdjustment;
    bool            usePidSpoolup;
    bool            useVoltageComp;
    bool            useDynMinThrottle;
    bool            useElectricMotor;
    bool            useTorqueAssist;
    bool            useTTABanking;
    bool            useTTAAfterPLimit;
    bool            useAutorotation;

    // State machine
    govState_e      state;
    timeMs_t        stateEntryTime;

    // State reset requested
    bool            stateResetReq;

    // Headspeed PID spoolup active
    bool            pidSpoolupActive;

    // Bypass throttle level reached
    bool            bypassActive;

    // Output throttle
    float           throttleOutput;

    // Slew control memory
    float           throttleSlew;

    // Input throttle
    float           throttleInput;
    bool            throttleInputOff;

    // Fallback throttle reduction
    float           fallbackRatio;

    // Collective-to-throttle curve points
    float           throttleCurve[GOV_THROTTLE_CURVE_POINTS];

    // Absolute maximum throttle output
    float           maxThrottle;

    // Idle throttle level
    float           idleThrottle;

    // Autorotation throttle level
    float           autoThrottle;

    // Handover level
    float           handoverThrottle;

    // Startup/spoolup throttle levels
    float           minSpoolupThrottle;
    float           maxSpoolupThrottle;

    // Governor active throttle limits
    float           minActiveThrottle;

    // Current headspeed
    float           currentHeadSpeed;

    // Headspeed config
    float           fullHeadSpeed;
    float           targetHeadSpeed;
    float           requestedHeadSpeed;

    // Proportial headspeeds
    float           requestRatio;
    float           fullHeadSpeedRatio;

    // Main gear ratio (motor/head)
    float           mainGearRatio;

    // RPM Signal Flags
    bool            motorRPMGood;

    // RPM filter & detection
    filter_t        motorRPMFilter;
    float           motorRPMGlitchDelta;
    float           motorRPMGlitchLimit;
    uint32_t        motorRPMDetectTime;

    // RPM constant (approx HS at full throttle)
    float           motorRPMK;
    ewma1Filter_t   motorRPMKFilter;

    // Battery voltage
    float           motorVoltage;
    filter_t        motorVoltageFilter;

    // Nominal battery voltage
    float           nominalVoltage;

    // Voltage compensation gain
    float           voltageCompGain;

    // Dynamic min throttle limit
    float           dynMinThrottle;

    // PID terms
    float           P;
    float           I;
    float           C;
    float           D;
    float           F;
    float           pidSum;

    // Differentiator with bandwidth limiter
    difFilter_t     differentiator;

    // PID Gains
    float           K;
    float           Kp;
    float           Ki;
    float           Kd;
    float           Kf;

    // PID Limits
    float           maxP;
    float           minP;
    float           maxI;
    float           minI;
    float           maxD;
    float           minD;
    float           minF;
    float           maxF;

    // Feedforward
    float           yawWeight;
    float           cyclicWeight;
    float           collectiveWeight;
    uint            collectiveCurve;
    filter_t        precompFilter;

    // Tail Torque Assist
    float           ttaAdd;
    float           ttaGain;
    float           ttaLimit;
    float           ttaThreshold;
    filter_t        ttaFilter;
    float           ttaP;

    // TTA momentum banking
    float           bankHeadSpeed;
    float           bankRelease;
    float           bankLimit;
    float           bankRate;
    float           bankReleasePoint;

    // Timeouts
    long            throttleHoldTimeout;
    long            autorotationTimeout;

    // Throttle change rates
    float           throttleStartupRate;
    float           throttleSpoolupRate;
    float           throttleRecoveryRate;
    float           throttleTrackingRate;
    float           throttleSpooldownRate;

} govData_t;

static FAST_DATA_ZERO_INIT govData_t gov;


//// Prototypes

static void govInitTTA(const pidProfile_t *pidProfile);
static void govThrottleBypass(const float *throttleCurve, float minThrottle, float maxThrottle, float maxRate);


//// Access functions

int getGovernorState(void)
{
    return gov.state;
}

float getGovernorOutput(void)
{
    return gov.throttleOutput;
}

float getTTAIncrease(void)
{
    return gov.ttaAdd;
}

void getGovernorLogData(govLogData_t *data)
{
    if (data) {
        data->targetHS = gov.targetHeadSpeed;
        data->requestHS = gov.requestedHeadSpeed;
        data->pidTerms[0] = gov.P * 1000;
        data->pidTerms[1] = gov.I * 1000;
        data->pidTerms[2] = gov.D * 1000;
        data->pidTerms[3] = gov.F * 1000;
        data->pidSum = gov.pidSum * 1000;
    }
}

float getFullHeadSpeedRatio(void)
{
    if (gov.govMode > GOV_MODE_DIRECT) {
        switch (gov.state)
        {
            case GOV_STATE_ACTIVE:
            case GOV_STATE_RECOVERY:
            case GOV_STATE_SPOOLUP:
            case GOV_STATE_THROTTLE_HOLD:
            case GOV_STATE_FALLBACK:
            case GOV_STATE_AUTOROTATION:
            case GOV_STATE_BAILOUT:
                return gov.fullHeadSpeedRatio;

            default:
                return 1.0f;
        }
    }

    return 1.0f;
}

float getSpoolUpRatio(void)
{
    if (!ARMING_FLAG(ARMED))
        return 0;

    if (gov.govMode > GOV_MODE_LIMIT) {
        switch (gov.state)
        {
            case GOV_STATE_THROTTLE_OFF:
            case GOV_STATE_THROTTLE_HOLD:
            case GOV_STATE_THROTTLE_IDLE:
            case GOV_STATE_AUTOROTATION:
                return 0;

            case GOV_STATE_ACTIVE:
            case GOV_STATE_FALLBACK:
            case GOV_STATE_BYPASS:
                return 1.0f;

            case GOV_STATE_SPOOLUP:
            case GOV_STATE_BAILOUT:
            case GOV_STATE_RECOVERY:
                return gov.requestRatio;
        }
        return 0;
    }
    else {
        return 1.0f;
    }

    return 0;
}

bool isSpooledUp(void)
{
    if (!ARMING_FLAG(ARMED))
        return false;

    if (gov.govMode > GOV_MODE_LIMIT) {
        switch (gov.state)
        {
            case GOV_STATE_ACTIVE:
            case GOV_STATE_AUTOROTATION:
            case GOV_STATE_BAILOUT:
            case GOV_STATE_BYPASS:
                return true;

            case GOV_STATE_SPOOLUP:
            case GOV_STATE_RECOVERY:
            case GOV_STATE_FALLBACK:
                return (gov.throttleOutput > 0.333f);

            case GOV_STATE_THROTTLE_OFF:
            case GOV_STATE_THROTTLE_HOLD:
            case GOV_STATE_THROTTLE_IDLE:
                return false;
        }
        return false;
    }
    else {
        return (gov.throttleOutput > 0.333f);
    }

    return false;
}

float getGovernorHeadSpeed(void)
{
    return gov.currentHeadSpeed;
}

float getGovernorRequestedHeadSpeed(void)
{
    return gov.requestedHeadSpeed;
}

bool isGovernorTrackingHeadSpeed(void)
{
    // Only our own headspeed governor knows the headspeed it is heading for.
    // An external (ESC) governor or a throttle curve gives no target.
    if (gov.govMode <= GOV_MODE_DIRECT)
        return false;

    if (!ARMING_FLAG(ARMED) || !gov.motorRPMGood || IS_RC_MODE_ACTIVE(BOXGOVSUSPEND))
        return false;

    switch (gov.state)
    {
        case GOV_STATE_ACTIVE:
        case GOV_STATE_SPOOLUP:
        case GOV_STATE_RECOVERY:
        case GOV_STATE_BAILOUT:
            return true;

        // No headspeed control: lost RPM signal, throttle hold,
        // autorotation, bypass, idle or off.
        default:
            return false;
    }
}


//// Internal functions

static void govDebugUpdate(void)
{
    DEBUG(GOVERNOR, 0, gov.requestedHeadSpeed);
    DEBUG(GOVERNOR, 1, gov.targetHeadSpeed);
    DEBUG(GOVERNOR, 2, gov.currentHeadSpeed);
    DEBUG(GOVERNOR, 3, gov.pidSum * 1000);
    DEBUG(GOVERNOR, 4, gov.P * 1000);
    DEBUG(GOVERNOR, 5, gov.I * 1000);
    DEBUG(GOVERNOR, 6, gov.D * 1000);
    DEBUG(GOVERNOR, 7, gov.F * 1000);
}

static inline bool isGovBypass(void)
{
    return IS_RC_MODE_ACTIVE(BOXGOVBYPASS) && gov.throttleInput > gov.handoverThrottle;
}

static inline bool isGovSuspend(void)
{
    return IS_RC_MODE_ACTIVE(BOXGOVSUSPEND);
}

static inline bool isForcedFallback(void)
{
    return IS_RC_MODE_ACTIVE(BOXGOVFALLBACK);
}

static inline bool isAutorotation(void)
{
    return gov.useAutorotation && gov.throttleInput >= gov.autoThrottle;
}

static void govChangeState(govState_e newState)
{
    if (gov.state != newState) {
        gov.state = newState;
        gov.stateEntryTime = millis();
        gov.stateResetReq = true;
        gov.pidSpoolupActive = false;
        gov.bypassActive = false;
    }
}

static long govStateTime(void)
{
    return cmp32(millis(),gov.stateEntryTime);
}


#define CURVE_BINS          (GOV_THROTTLE_CURVE_POINTS - 1)
#define CURVE_SCALE         (CURVE_BINS / 2)
#define CURVE_INDEX         (CURVE_BINS - 1)

static float govGetMappedThrottle(const float * throttleCurve, float minThrottle, float maxThrottle)
{
    const float x = (getRcDeflection(COLLECTIVE) + 1.0f) * CURVE_SCALE;

    const int index = constrain(x, 0, CURVE_INDEX);

    const float a = throttleCurve[index + 0];
    const float b = throttleCurve[index + 1];

    const float y = a + (x - index) * (b - a);

    return constrainf(y, minThrottle, maxThrottle);
}

static void govGetInputThrottle(void)
{
    gov.throttleInput = getThrottle();
    gov.throttleInputOff = isThrottleOff();

    switch (gov.throttleType)
    {
        case GOV_THROTTLE_NORMAL:
            // Throttle used as-is
            break;

        case GOV_THROTTLE_SWITCH:
            if (!gov.throttleInputOff) {
                if (gov.throttleInput > gov.handoverThrottle) {
                    gov.requestedHeadSpeed = fmaxf(gov.throttleInput * gov.fullHeadSpeed, 100);
                    gov.throttleInput = 1;
                }
            }
            break;

        case GOV_THROTTLE_FUNCTION:
            if (!gov.throttleInputOff) {
                if (gov.throttleInput < 0.333f) {
                    gov.throttleInput = gov.idleThrottle;
                }
                else if (gov.throttleInput < 0.666f) {
                    gov.throttleInput = gov.autoThrottle;
                }
                else {
                    gov.throttleInput = gov.maxThrottle;
                }
            }
            break;
    }
}

static inline float precompCurve(float angle, uint8_t curve)
{
    return pow_approx(fabsf(angle), curve / 10.0f);
}

static float govCalcFeedforward(void)
{
    // Collective deflection
    const float collectiveFF = gov.collectiveWeight * precompCurve(getCollectiveDeflectionAbs(), gov.collectiveCurve);

    // Cyclic deflection
    const float cyclicFF = gov.cyclicWeight * getCyclicDeflection();

    // Yaw deflection
    const float yawFF = gov.yawWeight * getYawDeflectionAbs();

    // Total feedforward
    float totalFF = gov.K * gov.Kf * (collectiveFF + cyclicFF + yawFF);

    // Filtered value
    totalFF = filterApply(&gov.precompFilter, totalFF);

    return totalFF;
}

static float govCalcVoltCompGain(void)
{
    float gain = 1;

    if (gov.useVoltageComp) {
        const float Vnom = getBatteryCellCount() * GOV_NOMINAL_CELL_VOLTAGE;
        const float Vbat = getBatteryVoltageMeter()->sample * 0.001f;

        if (Vnom > 2.0f && Vbat > 2.0f) {
            gov.motorVoltage = filterApply(&gov.motorVoltageFilter, Vbat);
            gov.nominalVoltage = Vnom;
            if (gov.motorVoltage > 1.0f)
                gain = constrainf(gov.nominalVoltage / gov.motorVoltage, 0.80f, 1.2f);
        }

        DEBUG(GOV_MOTOR, 5, gain * 1000);
    }

    return gain;
}

static float govCalcTTA(void)
{
    float ttaAdd = 0;

    if (gov.useTorqueAssist) {
        // Positive when the tail cannot give the requested yaw torque on its own
        const float demand = getTailTorqueAssistDemand(gov.ttaThreshold);

        // Motorised tail: the demand is negative while the tail is above the start point.
        // Clamp it before the filter, so the filter doesn't have to climb back through zero first.
        const float input = mixerIsTailMode(TAIL_MODE_MOTORIZED) ? fmaxf(demand, 0) : demand;

        float TTA = filterApply(&gov.ttaFilter, input) * getSpoolUpRatio() * gov.ttaGain;
        float headroom = 0;

        // Electric motorised tail: TTA is added after the P limit, so it needs its own fixed bound.
        // A bound from the measured headspeed would raise the governor gain whenever it is reached.
        if (gov.govMode == GOV_MODE_DIRECT || gov.useTTAAfterPLimit)
            headroom = gov.ttaLimit;
        else // GOV_MODE_ELECTRIC
            headroom = 2 * fmaxf(1.0f + gov.ttaLimit - gov.fullHeadSpeedRatio, 0);

        ttaAdd = constrainf(TTA, 0, headroom);

        DEBUG(TTA, 0, demand * 1000);
        DEBUG(TTA, 1, TTA * 1000);
        DEBUG(TTA, 2, headroom * 1000);
        DEBUG(TTA, 3, ttaAdd * 1000);
    }

    return ttaAdd;
}

/*
 * TTA momentum banking (motorised tail, electric governor)
 *
 * TTA speeds the main rotor up to help the tail in the torque direction.
 * Instead of letting the governor pull that speed straight back (which
 * pushes the heli in the torque direction again), the extra headspeed is
 * held as a bank on top of the governor target:
 *
 *  - Bank: while TTA is adding throttle, the bank follows the headspeed up,
 *    capped at gov_tta_bank_limit above the target.
 *  - Wind-down: the bank is given back at a rate set by the yaw setpoint.
 *    At full yaw rate in the TTA direction it is held. At zero or in the
 *    tail direction it winds down at gov_tta_bank_rate.
 *  - Release: when the tail motor is asked for more than gov_tta_bank_release
 *    (never below the TTA start point), the bank is dropped and main throttle is cut (negative TTA), so the
 *    rotor slows and its reaction torque helps the tail. The cut is limited
 *    to the speed above the target, so the headspeed is not pulled below it.
 */
#define GOV_BANK_RELEASE_GAIN   1.0f    // throttle cut per unit of tail demand above the release point
#define GOV_BANK_TTA_ACTIVE     0.005f  // TTA above which the bank follows the headspeed up

static void govCalcTTABanking(void)
{
    gov.bankRelease = 0;

    if (!gov.useTTABanking || gov.state != GOV_STATE_ACTIVE) {
        gov.bankHeadSpeed = 0;
        return;
    }

    // Headspeed above the governor target
    const float excess = fmaxf(gov.currentHeadSpeed - gov.targetHeadSpeed, 0);

    // Tail motor demand from the yaw PID
    const float tailDemand = getTailMotorDemand();

    // Yaw setpoint as a fraction of the max yaw rate, positive in the TTA (torque) direction
    const float maxRate = getMaxSetpoint(FD_YAW);
    const float ttaRate = -getSetpoint(FD_YAW) * mixerRotationSign();
    const float rateRatio = (maxRate > 1) ? constrainf(ttaRate / maxRate, 0, 1) : 0;

    // Release point, never below the TTA start point, so TTA and the release can't act together
    const float releasePoint = fmaxf(gov.bankReleasePoint, getTailTorqueAssistStart(gov.ttaThreshold));

    if (tailDemand > releasePoint) {
        // Tail running out of authority - give back the bank as a throttle cut
        gov.bankHeadSpeed = 0;
        gov.bankRelease = fminf((tailDemand - releasePoint) * GOV_BANK_RELEASE_GAIN, excess / gov.fullHeadSpeed);
        // Drop any TTA still held in the filter after a fast reversal, so it doesn't reduce the cut
        gov.ttaAdd = 0;
    }
    else if (gov.ttaAdd > GOV_BANK_TTA_ACTIVE && excess > gov.bankHeadSpeed) {
        // TTA is speeding the rotor up - bank it
        gov.bankHeadSpeed = fminf(excess, gov.targetHeadSpeed * gov.bankLimit);
    }
    else {
        // Wind down, slower the closer the setpoint is to max rate in the TTA direction
        const float rate = gov.targetHeadSpeed * gov.bankRate * (1.0f - rateRatio);
        gov.bankHeadSpeed = fmaxf(gov.bankHeadSpeed - rate * pidGetDT(), 0);
    }

    DEBUG(TTA, 4, gov.bankHeadSpeed);
    DEBUG(TTA, 5, rateRatio * 1000);
    DEBUG(TTA, 6, gov.bankRelease * 1000);
    DEBUG(TTA, 7, tailDemand * 1000);
}

static float govCalcDynMinThrottle(float minThrottle)
{
    if (gov.useDynMinThrottle) {
        if (gov.motorRPMGood && gov.motorRPMK > gov.fullHeadSpeed) {
            const float throttleEst = gov.targetHeadSpeed / gov.motorRPMK;
            minThrottle = fmaxf(minThrottle, throttleEst * gov.dynMinThrottle);
            DEBUG(GOV_MOTOR, 2, throttleEst);
            DEBUG(GOV_MOTOR, 3, minThrottle);
        }
    }

    return minThrottle;
}

static void govMotorConstantUpdate(void)
{
    if (gov.useElectricMotor) {
        if (gov.motorRPMGood && gov.throttleOutput > 0.20f && gov.fullHeadSpeedRatio > 0.20f) {
            const float RPMK = gov.currentHeadSpeed / gov.throttleOutput;
            gov.motorRPMK = ewma1FilterApply(&gov.motorRPMKFilter, RPMK);
            DEBUG(GOV_MOTOR, 0, RPMK);
            DEBUG(GOV_MOTOR, 1, gov.motorRPMK);
        }
    }
}

static float govCalcHeadspeedRate(float maxRate)
{
    return fmaxf(gov.fullHeadSpeed, gov.motorRPMK) * maxRate;
}

static void govDataUpdate(void)
{
    // Calculate effective throttle
    govGetInputThrottle();

    // Assume motor[0]
    const float motorRPM = getMotorRawRPMf(0);

    // RPM signal is noisy - filtering is required
    const float filteredRPM = filterApply(&gov.motorRPMFilter, motorRPM);

    // Calculate headspeed from filtered motor speed
    gov.currentHeadSpeed = filteredRPM * gov.mainGearRatio;

    // Calculate current HS vs FullHS ratio
    gov.fullHeadSpeedRatio = gov.currentHeadSpeed / gov.fullHeadSpeed;

    // Detect stuck motor / startup problem
    const bool rpmError = ((gov.fullHeadSpeedRatio < GOV_HS_INVALID_RATIO || motorRPM < 10) && gov.throttleOutput > GOV_HS_INVALID_THROTTLE);

    // Detect RPM glitches
    const bool rpmGlitch = (fabsf(motorRPM - filteredRPM) > gov.motorRPMGlitchDelta || motorRPM > gov.motorRPMGlitchLimit);

    // Error cases
    const bool noErrors = !rpmError && !rpmGlitch && !isForcedFallback();

    // Evaluate RPM signal quality
    if (noErrors && motorRPM > 0 && gov.fullHeadSpeedRatio > GOV_HS_DETECT_RATIO) {
        if (!gov.motorRPMDetectTime) {
            gov.motorRPMDetectTime = millis();
        }
    }
    else {
        if (gov.motorRPMDetectTime) {
            gov.motorRPMDetectTime = 0;
        }
    }

    // Headspeed is present if RPM is stable long enough
    gov.motorRPMGood = (gov.motorRPMDetectTime && cmp32(millis(),gov.motorRPMDetectTime) > GOV_HS_DETECT_DELAY);

    // Calculate request ratio (HS or throttle)
    if (gov.govMode == GOV_MODE_DIRECT)
        gov.requestRatio = (gov.throttleInput > 0) ? gov.throttleOutput / gov.throttleInput : 0;
    else
        gov.requestRatio = (gov.motorRPMGood) ? gov.currentHeadSpeed / gov.requestedHeadSpeed : 0;

    // Voltage drop compensation
    gov.voltageCompGain = govCalcVoltCompGain();

    // Tail Torque Assist
    gov.ttaAdd = govCalcTTA();

    // TTA momentum banking
    govCalcTTABanking();

    // Normalized RPM error
    const float newError = (gov.targetHeadSpeed + gov.bankHeadSpeed - gov.currentHeadSpeed) / gov.fullHeadSpeed + gov.ttaAdd - gov.bankRelease;
    const float newDiff = difFilterApply(&gov.differentiator, newError);

    // Update PID terms
    gov.P = gov.K * gov.Kp * newError;
    gov.C = gov.K * gov.Ki * newError * pidGetDT();
    gov.D = gov.K * gov.Kd * newDiff;

    // Motorised tail: the TTA and bank release share of P is added after the P limit,
    // so gov_p_limit limits the speed loop only
    gov.ttaP = gov.useTTAAfterPLimit ? gov.K * gov.Kp * (gov.ttaAdd - gov.bankRelease) : 0;
    gov.P -= gov.ttaP;

    // All precomps
    gov.F = govCalcFeedforward();
}

static void govThrottleSlewControl(float minThrottle, float maxThrottle, float upRate, float downRate)
{
    if (gov.throttleInputOff) {
        gov.targetHeadSpeed = 0;
        gov.throttleOutput = 0;
        gov.throttleSlew = 0;
    }
    else {
        // Limit input value range
        const float throttle = constrainf(gov.throttleInput, minThrottle, maxThrottle);

        // Limit change rate
        gov.throttleOutput = gov.throttleSlew = slewUpDownLimit(gov.throttleSlew, throttle, upRate, downRate);

        // Update headspeed target
        gov.targetHeadSpeed = gov.currentHeadSpeed;
    }
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** Throttle limits only
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void govUpdateLimitedThrottle(void)
{
    const float minThrottle = fmaxf(gov.idleThrottle, gov.minActiveThrottle);
    const float maxThrottle = gov.maxThrottle;

    gov.throttleOutput = isThrottleOff() ? 0 : constrainf(getThrottle(), minThrottle, maxThrottle);
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** Direct throttle control (Simple External Gov or Throttle Curve)
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void govDirectActiveControl(float minThrottle, float maxThrottle, float upRate, float downRate)
{
    float throttle = 0;

    // Limit input value range
    throttle = constrainf(gov.throttleInput, minThrottle, maxThrottle);

    // Limit change rate
    throttle = gov.throttleSlew = slewUpDownLimit(gov.throttleSlew, throttle, upRate, downRate);

    // TTA effect
    if (gov.useTorqueAssist) {
        throttle += throttle * gov.ttaAdd;
    }

    // Set output throttle
    gov.throttleOutput = fminf(throttle, gov.maxThrottle);
}

static void govUpdateDirectThrottle(void)
{
    switch (gov.state) {
        case GOV_STATE_THROTTLE_OFF:
            gov.throttleOutput = 0;
            gov.throttleSlew = 0;
            break;
        case GOV_STATE_THROTTLE_HOLD:
        case GOV_STATE_THROTTLE_IDLE:
            govThrottleSlewControl(gov.idleThrottle, gov.handoverThrottle, gov.throttleStartupRate, gov.throttleSpooldownRate);
            break;
        case GOV_STATE_SPOOLUP:
            govThrottleSlewControl(gov.minSpoolupThrottle, gov.maxSpoolupThrottle, gov.throttleSpoolupRate, gov.throttleSpooldownRate);
            break;
        case GOV_STATE_ACTIVE:
            govDirectActiveControl(gov.minActiveThrottle, gov.maxThrottle, gov.throttleTrackingRate, gov.throttleTrackingRate);
            break;
        case GOV_STATE_FALLBACK:
            govThrottleSlewControl(gov.minActiveThrottle, gov.maxThrottle, gov.throttleTrackingRate, gov.throttleTrackingRate);
            break;
        case GOV_STATE_AUTOROTATION:
            govThrottleSlewControl(gov.autoThrottle, gov.handoverThrottle, gov.throttleRecoveryRate, gov.throttleSpooldownRate);
            break;
        case GOV_STATE_RECOVERY:
        case GOV_STATE_BAILOUT:
            govThrottleSlewControl(gov.minSpoolupThrottle, gov.maxSpoolupThrottle, gov.throttleRecoveryRate, gov.throttleRecoveryRate);
            break;
        case GOV_STATE_BYPASS:
            govThrottleBypass(gov.throttleCurve, gov.idleThrottle, gov.maxThrottle, gov.throttleRecoveryRate);
            break;
        default:
            break;
    }
}

static void govUpdateDirectState(void)
{
    // Handle DISARM separately for SAFETY!
    if (!ARMING_FLAG(ARMED)) {
        govChangeState(GOV_STATE_THROTTLE_OFF);
    }
    // Governor bypassed / disabled
    else if (isGovBypass()) {
        govChangeState(GOV_STATE_BYPASS);
    }
    else {
        switch (gov.state)
        {
            // Throttle is OFF
            case GOV_STATE_THROTTLE_OFF:
                if (!gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                break;

            // Throttle is IDLE, follow with a limited ramupup rate.
            //  -- If NO throttle, move to THROTTLE_OFF
            //  -- if throttle > handover, move to SPOOLUP
            case GOV_STATE_THROTTLE_IDLE:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput > gov.handoverThrottle)
                    govChangeState(GOV_STATE_SPOOLUP);
                break;

            // Throttle is low. If it is a mistake, give a chance to recover.
            //  -- If throttle returns, move to RECOVERY
            //  -- When timer expires, move to OFF
            case GOV_STATE_THROTTLE_HOLD:
                if (gov.throttleInput > gov.handoverThrottle)
                    govChangeState(GOV_STATE_RECOVERY);
                else if (govStateTime() > gov.throttleHoldTimeout) {
                    if (gov.throttleInputOff)
                        govChangeState(GOV_STATE_THROTTLE_OFF);
                    else
                        govChangeState(GOV_STATE_THROTTLE_IDLE);
                }
                break;

            // Follow the throttle, with a limited ramp up rate.
            //  -- If NO throttle, move to THROTTLE_OFF
            //  -- If throttle < handover, move to IDLE
            //  -- Once throttle level reached, move to ACTIVE
            case GOV_STATE_SPOOLUP:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput < gov.handoverThrottle)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (gov.throttleOutput >= gov.throttleInput && gov.throttleInput >= gov.minActiveThrottle)
                    govChangeState(GOV_STATE_ACTIVE);
                break;

            // Follow the throttle without ramp limits.
            //  -- If NO throttle, move to THROTTLE_HOLD
            //  -- If throttle < handover, move to AUTO or SPOOLING_UP
            case GOV_STATE_ACTIVE:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_HOLD);
                else if (gov.throttleInput < gov.handoverThrottle) {
                    if (isAutorotation())
                        govChangeState(GOV_STATE_AUTOROTATION);
                    else
                        govChangeState(GOV_STATE_THROTTLE_HOLD);
                }
                break;

            // Fallback not applicable here.
            case GOV_STATE_FALLBACK:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else
                    govChangeState(GOV_STATE_ACTIVE);
                break;

            // Follow the throttle, with a high(er) ramp rate.
            //  -- Once throttle is not ramping up any more, move to ACTIVE
            //  -- If throttle < handover, move to IDLE
            case GOV_STATE_RECOVERY:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput < gov.handoverThrottle)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (gov.throttleOutput >= gov.throttleInput && gov.throttleInput >= gov.minActiveThrottle)
                    govChangeState(GOV_STATE_ACTIVE);
                break;

            // Follow throttle with high(er) ramp rate.
            //  -- If throttle is > handover, move to BAILOUT
            //  -- If timer expires, move to IDLE
            case GOV_STATE_AUTOROTATION:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput > gov.handoverThrottle)
                    govChangeState(GOV_STATE_BAILOUT);
                else if (!isAutorotation())
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (govStateTime() > gov.autorotationTimeout)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                break;

            // Follow the throttle, with a high(er) ramp rate.
            //  -- Once throttle is not ramping up any more, move to ACTIVE
            //  -- If throttle < handover, move back to AUTO
            case GOV_STATE_BAILOUT:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_HOLD);
                else if (gov.throttleInput < gov.handoverThrottle)
                    govChangeState(GOV_STATE_AUTOROTATION);
                else if (gov.throttleOutput >= gov.throttleInput && gov.throttleInput >= gov.minActiveThrottle)
                    govChangeState(GOV_STATE_ACTIVE);
                break;

            // Bypass is now disabled, move to approriate state
            //  -- If NO throttle, move to THROTTLE_OFF
            //  -- If throttle > handover with RPM, move to RECOVERY
            //  -- Otherwise IDLE
            case GOV_STATE_BYPASS:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput > gov.handoverThrottle)
                    govChangeState(GOV_STATE_RECOVERY);
                else
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                break;

            // Should not be here
            default:
                govChangeState(GOV_STATE_THROTTLE_OFF);
                break;
        }
    }

    // Get throttle
    govUpdateDirectThrottle();
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** Governed Speed Control
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void govSpoolupControl(float minThrottle, float maxThrottle, float maxRate)
{
    if (gov.pidSpoolupActive)
    {
        // PID limits
        gov.P = constrainf(gov.P, gov.minP, gov.maxP) + gov.ttaP;
        gov.I = constrainf(gov.I, gov.minI, gov.maxI);
        gov.D = constrainf(gov.D, gov.minD, gov.maxD);

        // Reset needed
        if (gov.stateResetReq) {
            // Update gov.I from current throttle
            gov.I = gov.throttleOutput - (gov.P + gov.D);

            // Do it once when requested
            gov.stateResetReq = false;
        }

        // Governor PID sum
        gov.pidSum = gov.P + gov.I + gov.C + gov.D;

        // Apply gov.C if pidsum not saturated
        if ((gov.pidSum > minThrottle || gov.C > 0) && (gov.pidSum < maxThrottle || gov.C < 0))
            gov.I += gov.C;

        // Limit value range
        gov.throttleOutput = gov.throttleSlew = constrainf(gov.pidSum, minThrottle, maxThrottle);

        // Update headspeed target
        gov.targetHeadSpeed = slewLimit(gov.targetHeadSpeed, gov.requestedHeadSpeed, govCalcHeadspeedRate(maxRate));
    }
    else
    {
        // Limit value range
        const float throttle = constrainf(gov.throttleInput, minThrottle, maxThrottle);

        // Update output throttle
        gov.throttleOutput = gov.throttleSlew = slewLimit(gov.throttleSlew, throttle, maxRate);

        // Update headspeed target
        gov.targetHeadSpeed = gov.currentHeadSpeed;

        // Move to HS rampup, if applicable
        if (gov.usePidSpoolup && gov.throttleInput > gov.handoverThrottle && gov.throttleOutput > gov.handoverThrottle)
        {
            // Now HS control active
            gov.pidSpoolupActive = true;

            // Request reset
            gov.stateResetReq = true;
        }
    }

    // Update motor data
    govMotorConstantUpdate();
}

static void govPIDControl(float minThrottle, float maxThrottle, float maxRate)
{
    // PID limits
    gov.P = constrainf(gov.P, gov.minP, gov.maxP) + gov.ttaP;
    gov.I = constrainf(gov.I, gov.minI, gov.maxI);
    gov.D = constrainf(gov.D, gov.minD, gov.maxD);
    gov.F = constrainf(gov.F, gov.minF, gov.maxF);

    // PID suspended
    if (isGovSuspend()) {
        gov.P = gov.C = gov.D = 0;
    }
    // Reset requested
    else if (gov.stateResetReq) {
        // Expected PID output
        const float pidTarget = gov.throttleOutput / gov.voltageCompGain;

        // Adjust I to prevent throttle jumps
        gov.I = pidTarget - (gov.P + gov.D + gov.F);

        // Do it once when requested
        gov.stateResetReq = false;
    }

    // Governor PIDF sum
    gov.pidSum = gov.P + gov.I + gov.C + gov.D + gov.F;

    // Generate throttle signal
    const float throttle = gov.pidSum * gov.voltageCompGain;

    // update minThrottle
    minThrottle = govCalcDynMinThrottle(minThrottle);

    // Apply gov.C if pidsum not saturated
    if ((throttle > minThrottle || gov.C > 0) && (throttle < maxThrottle || gov.C < 0))
        gov.I += gov.C;

    // Limit value range
    gov.throttleOutput = gov.throttleSlew = constrainf(throttle, minThrottle, maxThrottle);

    // Update headspeed target
    gov.targetHeadSpeed = slewLimit(gov.targetHeadSpeed, gov.requestedHeadSpeed, govCalcHeadspeedRate(maxRate));

    // Update motor data
    govMotorConstantUpdate();
}

static void govFallbackControl(float minThrottle, float maxThrottle, float __unused maxRate)
{
    // Precomp enabled in fallback
    if (gov.useFallbackPrecomp)
        gov.F = constrainf(gov.F, gov.minF, gov.maxF);
    else
        gov.F = 0;

    // Fallback "PID sum"
    gov.pidSum = gov.I + gov.F;

    // Generate throttle signal
    const float throttle = gov.pidSum * gov.voltageCompGain * gov.fallbackRatio;

    // Limit value range
    gov.throttleOutput = gov.throttleSlew = constrainf(throttle, minThrottle, maxThrottle);
}

static void govRecoveryInit(void)
{
    // Start recovery from the current headspeed
    gov.targetHeadSpeed = gov.currentHeadSpeed;

    // Set initial output throttle value
    if (gov.useElectricMotor) {
        // Headspeed is still reasonably high. Motor constant has been acquired.
        //  => calculate estimated throttle for the target headspeed
        if (gov.motorRPMGood && gov.fullHeadSpeedRatio > 0.2f && gov.motorRPMK > gov.fullHeadSpeed) {
            gov.throttleOutput = gov.throttleSlew = fminf(gov.targetHeadSpeed / gov.motorRPMK, gov.requestRatio);
        }
    }
}

static void govThrottleBypass(const float *throttleCurve, float minThrottle, float maxThrottle, float maxRate)
{
    if (gov.throttleInputOff) {
        gov.targetHeadSpeed = 0;
        gov.throttleOutput = 0;
        gov.throttleSlew = 0;
        gov.bypassActive = false;
    }
    else {
        minThrottle = fmaxf(minThrottle, 1e-6f); // Prevent throttle from going down to 0

        const float throttle = govGetMappedThrottle(throttleCurve, minThrottle, maxThrottle);

        if (!gov.bypassActive) {
            // Limit change speed
            gov.throttleOutput = gov.throttleSlew = slewLimit(gov.throttleSlew, throttle, maxRate);

            // Bypass level reached
            if (gov.throttleOutput == throttle)
                gov.bypassActive = true;
        }
        else {
            gov.throttleOutput = gov.throttleSlew = throttle;
        }

        // Update headspeed target
        gov.targetHeadSpeed = gov.currentHeadSpeed;
    }
}

static void govUpdateGovernedThrottle(void)
{
    switch (gov.state) {
        case GOV_STATE_THROTTLE_OFF:
            gov.targetHeadSpeed = 0;
            gov.throttleOutput = 0;
            gov.throttleSlew = 0;
            break;
        case GOV_STATE_THROTTLE_HOLD:
        case GOV_STATE_THROTTLE_IDLE:
            govThrottleSlewControl(gov.idleThrottle, gov.handoverThrottle, gov.throttleStartupRate, gov.throttleSpooldownRate);
            break;
        case GOV_STATE_SPOOLUP:
            govSpoolupControl(gov.minSpoolupThrottle, gov.maxSpoolupThrottle, gov.throttleSpoolupRate);
            break;
        case GOV_STATE_ACTIVE:
            govPIDControl(gov.minActiveThrottle, gov.maxThrottle, gov.throttleTrackingRate);
            break;
        case GOV_STATE_FALLBACK:
            govFallbackControl(gov.minActiveThrottle, gov.maxThrottle, gov.throttleTrackingRate);
            break;
        case GOV_STATE_AUTOROTATION:
            govThrottleSlewControl(gov.autoThrottle, gov.handoverThrottle, gov.throttleRecoveryRate, gov.throttleSpooldownRate);
            break;
        case GOV_STATE_RECOVERY:
        case GOV_STATE_BAILOUT:
            govThrottleSlewControl(gov.minSpoolupThrottle, gov.maxSpoolupThrottle, gov.throttleRecoveryRate, gov.throttleRecoveryRate);
            break;
        case GOV_STATE_BYPASS:
            govThrottleBypass(gov.throttleCurve, gov.idleThrottle, gov.maxThrottle, gov.throttleRecoveryRate);
            break;
        default:
            break;
    }
}

static void govEnterRecoveryState(void)
{
    govChangeState(GOV_STATE_RECOVERY);
    govRecoveryInit();
}

static void govEnterBailoutState(void)
{
    govChangeState(GOV_STATE_BAILOUT);
    govRecoveryInit();
}

static void govUpdateGovernedState(void)
{
    // Handle DISARM separately for SAFETY!
    if (!ARMING_FLAG(ARMED)) {
        govChangeState(GOV_STATE_THROTTLE_OFF);
    }
    // Governor bypassed / disabled
    else if (isGovBypass()) {
        govChangeState(GOV_STATE_BYPASS);
    }
    else {
        switch (gov.state)
        {
            // Throttle is OFF
            case GOV_STATE_THROTTLE_OFF:
                if (!gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                break;

            // Throttle is IDLE, follow with a limited startup rate
            //  -- If NO throttle, move to THROTTLE_OFF
            //  -- if throttle > handover and stable RPM, move to SPOOLUP
            case GOV_STATE_THROTTLE_IDLE:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput > gov.handoverThrottle && gov.motorRPMGood)
                    govChangeState(GOV_STATE_SPOOLUP);
                break;

            // Throttle is moved from high to off. If it is a mistake, give a chance to recover
            //  -- When throttle returns high and motor runs, move to RECOVERY
            //  -- When timer expires, move to OFF/IDLE
            case GOV_STATE_THROTTLE_HOLD:
                if (gov.throttleInput > gov.handoverThrottle && gov.motorRPMGood)
                    govEnterRecoveryState();
                else if (govStateTime() > gov.throttleHoldTimeout) {
                    if (gov.throttleInputOff)
                        govChangeState(GOV_STATE_THROTTLE_OFF);
                    else
                        govChangeState(GOV_STATE_THROTTLE_IDLE);
                }
                break;

            // Ramp up throttle until target is reached
            //  -- If NO throttle, move to THROTTLE_OFF
            //  -- Once 99% headspeed reached, move to ACTIVE
            //  -- If throttle reaches 95% before headspeed target, also move to ACTIVE
            //  -- If throttle < handover, move back to IDLE
            //  -- If no headspeed detected, move to IDLE
            case GOV_STATE_SPOOLUP:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput < gov.handoverThrottle)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (!gov.motorRPMGood)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (gov.currentHeadSpeed > gov.requestedHeadSpeed * 0.99f || gov.throttleOutput > gov.maxSpoolupThrottle * 0.95f)
                    govChangeState(GOV_STATE_ACTIVE);
                break;

            // Governor active, maintain headspeed
            //  -- If NO throttle, move to THROTTLE_HOLD
            //  -- If no headspeed signal, move to FALLBACK
            //  -- If throttle < handover, move to AUTOROTATION or LOW
            case GOV_STATE_ACTIVE:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_HOLD);
                else if (gov.throttleInput < gov.handoverThrottle) {
                    if (isAutorotation())
                        govChangeState(GOV_STATE_AUTOROTATION);
                    else
                        govChangeState(GOV_STATE_THROTTLE_HOLD);
                }
                else if (!gov.motorRPMGood)
                    govChangeState(GOV_STATE_FALLBACK);
                break;

            // Fallback: No headspeed signal. Use curves.
            //  -- If NO throttle, move to HOLD
            //  -- If throttle below handover, change state
            //  -- If headspeed recovers, move to RECOVERY
            case GOV_STATE_FALLBACK:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_HOLD);
                else if (gov.throttleInput < gov.handoverThrottle) {
                    if (isAutorotation())
                        govChangeState(GOV_STATE_AUTOROTATION);
                    else
                        govChangeState(GOV_STATE_THROTTLE_HOLD);
                }
                else if (gov.motorRPMGood)
                    govEnterRecoveryState();
                break;

            // Ramp up throttle until target headspeed is reached, with fast(er) ramp up.
            //  -- If NO throttle, move to THROTTLE_HOLD
            //  -- If no headspeed detected, move to IDLE
            //  -- If throttle reaches 95%, move to ACTIVE
            //  -- Once 99% headspeed reached, move to ACTIVE
            case GOV_STATE_RECOVERY:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_HOLD);
                else if (gov.throttleInput < gov.handoverThrottle)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (!gov.motorRPMGood)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (gov.currentHeadSpeed > gov.requestedHeadSpeed * 0.99f || gov.throttleOutput > gov.maxSpoolupThrottle * 0.95f)
                    govChangeState(GOV_STATE_ACTIVE);
                break;

            // Throttle passthrough with ramp up limit
            //  -- If NO throttle, move to THROTTLE_OFF
            //  -- If throttle > handover with RPM, move to BAILOUT
            //  -- Map throttle to motor output
            case GOV_STATE_AUTOROTATION:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput > gov.handoverThrottle && gov.motorRPMGood)
                    govEnterBailoutState();
                else if (!isAutorotation())
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                else if (govStateTime() > gov.autorotationTimeout)
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                break;

            // Ramp up throttle until target headspeed is reached, with fast(er) ramp up.
            //  -- If NO throttle, move to THROTTLE_HOLD
            //  -- If no headspeed detected, move back to AUTOROTATION
            //  -- If throttle < handover, move back to AUTOROTATION
            //  -- If throttle reaches 95%, move to ACTIVE
            //  -- Once 99% headspeed reached, move to ACTIVE
            case GOV_STATE_BAILOUT:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_HOLD);
                else if (gov.throttleInput < gov.handoverThrottle)
                    govChangeState(GOV_STATE_AUTOROTATION);
                else if (!gov.motorRPMGood)
                    govChangeState(GOV_STATE_AUTOROTATION);
                else if (gov.currentHeadSpeed > gov.requestedHeadSpeed * 0.99f || gov.throttleOutput > gov.maxSpoolupThrottle * 0.95f)
                    govChangeState(GOV_STATE_ACTIVE);
                break;

            // Bypass is now disabled, move to approriate state
            //  -- If NO throttle, move to THROTTLE_OFF
            //  -- If throttle > handover with RPM, move to RECOVERY
            //  -- Otherwise IDLE
            case GOV_STATE_BYPASS:
                if (gov.throttleInputOff)
                    govChangeState(GOV_STATE_THROTTLE_OFF);
                else if (gov.throttleInput > gov.handoverThrottle && gov.motorRPMGood)
                    govEnterRecoveryState();
                else
                    govChangeState(GOV_STATE_THROTTLE_IDLE);
                break;

            // Should not be here
            default:
                govChangeState(GOV_STATE_THROTTLE_OFF);
                break;
        }
    }

    // Update throttle and HS target
    govUpdateGovernedThrottle();
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** Adjustment functions
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void validateAndSetIdleAutoThrottle(uint8_t idleThrottle, uint8_t autoThrottle);
static void validateAndSetMinMaxThrottle(uint8_t minThrottle, uint8_t maxThrottle);

int get_ADJUSTMENT_GOV_GAIN(void)
{
    return currentPidProfile->governor.gain;
}

void set_ADJUSTMENT_GOV_GAIN(int value)
{
    currentPidProfile->governor.gain = value;
    gov.K = currentPidProfile->governor.gain / 100.0f;
}

int get_ADJUSTMENT_GOV_P_GAIN(void)
{
    return currentPidProfile->governor.p_gain;
}

void set_ADJUSTMENT_GOV_P_GAIN(int value)
{
    currentPidProfile->governor.p_gain = value;
    gov.Kp = currentPidProfile->governor.p_gain / 10.0f;
}

int get_ADJUSTMENT_GOV_I_GAIN(void)
{
    return currentPidProfile->governor.i_gain;
}

void set_ADJUSTMENT_GOV_I_GAIN(int value)
{
    currentPidProfile->governor.i_gain = value;
    gov.Ki = currentPidProfile->governor.i_gain / 10.0f;
}

int get_ADJUSTMENT_GOV_D_GAIN(void)
{
    return currentPidProfile->governor.d_gain;
}

void set_ADJUSTMENT_GOV_D_GAIN(int value)
{
    currentPidProfile->governor.d_gain = value;
    gov.Kd = currentPidProfile->governor.d_gain / 1000.0f;
}

int get_ADJUSTMENT_GOV_F_GAIN(void)
{
    return currentPidProfile->governor.f_gain;
}

void set_ADJUSTMENT_GOV_F_GAIN(int value)
{
    currentPidProfile->governor.f_gain = value;
    gov.Kf = currentPidProfile->governor.f_gain / 100.0f;
}

int get_ADJUSTMENT_GOV_TTA_GAIN(void)
{
    return currentPidProfile->governor.tta_gain;
}

void set_ADJUSTMENT_GOV_TTA_GAIN(int value)
{
    currentPidProfile->governor.tta_gain = value;
    govInitTTA((const pidProfile_t *)currentPidProfile);
}

int get_ADJUSTMENT_GOV_CYCLIC_FF(void)
{
    return currentPidProfile->governor.cyclic_weight;
}

void set_ADJUSTMENT_GOV_CYCLIC_FF(int value)
{
    currentPidProfile->governor.cyclic_weight = value;
    gov.cyclicWeight = currentPidProfile->governor.cyclic_weight / 100.0f;
}

int get_ADJUSTMENT_GOV_COLLECTIVE_FF(void)
{
    return currentPidProfile->governor.collective_weight;
}

void set_ADJUSTMENT_GOV_COLLECTIVE_FF(int value)
{
    currentPidProfile->governor.collective_weight = value;
    gov.collectiveWeight = currentPidProfile->governor.collective_weight / 100.0f;
}

int get_ADJUSTMENT_GOV_IDLE_THROTTLE(void)
{
    return governorConfig()->gov_idle_throttle;
}

void set_ADJUSTMENT_GOV_IDLE_THROTTLE(int value)
{
    validateAndSetIdleAutoThrottle(value, governorConfig()->gov_auto_throttle);
    gov.autoThrottle = governorConfig()->gov_auto_throttle / 1000.0f;
    gov.idleThrottle = governorConfig()->gov_idle_throttle / 1000.0f;
    gov.minSpoolupThrottle = gov.idleThrottle;
}

int get_ADJUSTMENT_GOV_AUTO_THROTTLE(void)
{
    return governorConfig()->gov_auto_throttle;
}

void set_ADJUSTMENT_GOV_AUTO_THROTTLE(int value)
{
    validateAndSetIdleAutoThrottle(governorConfig()->gov_idle_throttle, value);
    gov.autoThrottle = governorConfig()->gov_auto_throttle / 1000.0f;
    gov.idleThrottle = governorConfig()->gov_idle_throttle / 1000.0f;
    gov.minSpoolupThrottle = gov.idleThrottle;
}

int get_ADJUSTMENT_GOV_MAX_THROTTLE(void)
{
    return currentPidProfile->governor.max_throttle;
}

void set_ADJUSTMENT_GOV_MAX_THROTTLE(int value)
{
    validateAndSetMinMaxThrottle(currentPidProfile->governor.min_throttle, value);
    gov.maxThrottle = currentPidProfile->governor.max_throttle / 100.0f;
    gov.minActiveThrottle = currentPidProfile->governor.min_throttle / 100.0f;
    gov.maxSpoolupThrottle = gov.maxThrottle;
}

int get_ADJUSTMENT_GOV_MIN_THROTTLE(void)
{
    return currentPidProfile->governor.min_throttle;
}

void set_ADJUSTMENT_GOV_MIN_THROTTLE(int value)
{
    validateAndSetMinMaxThrottle(value, currentPidProfile->governor.max_throttle);
    gov.minActiveThrottle = currentPidProfile->governor.min_throttle / 100.0f;
}

int get_ADJUSTMENT_GOV_HEADSPEED(void)
{
    return currentPidProfile->governor.headspeed;
}

void set_ADJUSTMENT_GOV_HEADSPEED(int value)
{
    currentPidProfile->governor.headspeed = value;
    gov.fullHeadSpeed = constrainf(value, 100, 50000);
    gov.requestedHeadSpeed = gov.fullHeadSpeed;
}

int get_ADJUSTMENT_GOV_YAW_FF(void)
{
    return currentPidProfile->governor.yaw_weight;
}

void set_ADJUSTMENT_GOV_YAW_FF(int value)
{
    currentPidProfile->governor.yaw_weight = value;
    gov.yawWeight = value / 100.0f;
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** Loop update function
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

void governorUpdate(void)
{
    switch (gov.govMode)
    {
        case GOV_MODE_LIMIT:
            govUpdateLimitedThrottle();
            break;

        case GOV_MODE_DIRECT:
            govDataUpdate();
            govUpdateDirectState();
            break;

        case GOV_MODE_ELECTRIC:
        case GOV_MODE_NITRO:
            govDataUpdate();
            govUpdateGovernedState();
            govDebugUpdate();

            break;

        default:
            gov.throttleOutput = getThrottle();
            break;
    }
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** Init functions
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void validateAndSetIdleAutoThrottle(uint8_t idleThrottle, uint8_t autoThrottle)
{
    const int maxIdle = constrain(governorConfig()->gov_handover_throttle * 10 - 1, 0, 250);

    idleThrottle = constrain(idleThrottle, 0, maxIdle);
    autoThrottle = constrain(autoThrottle, idleThrottle, maxIdle);

    governorConfigMutable()->gov_idle_throttle = idleThrottle;
    governorConfigMutable()->gov_auto_throttle = autoThrottle;
}

static void validateAndSetMinMaxThrottle(uint8_t minThrottle, uint8_t maxThrottle)
{
    maxThrottle = constrain(maxThrottle, governorConfig()->gov_handover_throttle, 100);
    minThrottle = constrain(minThrottle, 10, maxThrottle);

    currentPidProfile->governor.min_throttle = minThrottle;
    currentPidProfile->governor.max_throttle = maxThrottle;
}

void INIT_CODE validateAndFixGovernorConfig(void)
{
    if (governorConfig()->gov_mode < GOV_MODE_ELECTRIC) {
        if (governorConfig()->gov_throttle_type == GOV_THROTTLE_SWITCH) {
            governorConfigMutable()->gov_throttle_type = GOV_THROTTLE_NORMAL;
        }
    }

    governorConfigMutable()->gov_handover_throttle =
        constrain(governorConfig()->gov_handover_throttle, 10, 100);

    validateAndSetIdleAutoThrottle(
        governorConfig()->gov_idle_throttle,
        governorConfig()->gov_auto_throttle
    );
}

void INIT_CODE validateAndFixGovernorProfile(void)
{
    pidProfile_t * pidProfile = currentPidProfile;

    if (governorConfig()->gov_mode < GOV_MODE_ELECTRIC) {
        CLEAR_BIT(pidProfile->governor.flags,
            BIT(GOV_FLAG_FALLBACK_PRECOMP) |
            BIT(GOV_FLAG_VOLTAGE_COMP) |
            BIT(GOV_FLAG_PID_SPOOLUP) |
            BIT(GOV_FLAG_DYN_MIN_THROTTLE) |
            BIT(GOV_FLAG_TTA_BANKING));
    }

    validateAndSetMinMaxThrottle(
        pidProfile->governor.min_throttle,
        pidProfile->governor.max_throttle
    );
}

static void INIT_CODE govInitTTA(const pidProfile_t *pidProfile)
{
    if ((gov.govMode == GOV_MODE_DIRECT || gov.govMode == GOV_MODE_ELECTRIC) &&
        pidProfile->governor.tta_gain > 0 && pidProfile->governor.tta_limit > 0)
    {
        gov.ttaGain = pidProfile->governor.tta_gain / 125.0f;
        gov.ttaLimit = pidProfile->governor.tta_limit / 100.0f;
        gov.ttaThreshold = pidProfile->governor.tta_threshold / 1000.0f;
        gov.useTorqueAssist = true;
        gov.useTTABanking = (gov.govMode == GOV_MODE_ELECTRIC) && mixerIsTailMode(TAIL_MODE_MOTORIZED) &&
            (pidProfile->governor.flags & BIT(GOV_FLAG_TTA_BANKING));
        gov.useTTAAfterPLimit = (gov.govMode == GOV_MODE_ELECTRIC) && mixerIsTailMode(TAIL_MODE_MOTORIZED);
        gov.bankLimit = pidProfile->governor.tta_bank_limit / 100.0f;
        gov.bankRate = pidProfile->governor.tta_bank_rate / 100.0f;
        gov.bankReleasePoint = pidProfile->governor.tta_bank_release / 100.0f;

        if (gov.govMode == GOV_MODE_ELECTRIC)
            gov.ttaGain = (gov.K * gov.Kp > 0) ? gov.ttaGain / (gov.K * gov.Kp) : 0;

        // No banking without TTA (governor P gain 0)
        gov.useTTABanking = gov.useTTABanking && gov.ttaGain > 0;
    }
    else
    {
        gov.ttaGain = 0;
        gov.ttaLimit = 0;
        gov.ttaThreshold = 0;
        gov.useTorqueAssist = false;
        gov.useTTABanking = false;
        gov.useTTAAfterPLimit = false;
        gov.ttaP = 0;
    }
}

void INIT_CODE governorInitProfile(const pidProfile_t *pidProfile)
{
    if (gov.govMode)
    {
        validateAndFixGovernorProfile();

        gov.stateResetReq = true;

        gov.useHsAdjustment = (gov.throttleType == GOV_THROTTLE_SWITCH);
        gov.useFallbackPrecomp = (pidProfile->governor.flags & BIT(GOV_FLAG_FALLBACK_PRECOMP));
        gov.usePidSpoolup = (pidProfile->governor.flags & BIT(GOV_FLAG_PID_SPOOLUP));
        gov.useElectricMotor = (gov.govMode == GOV_MODE_ELECTRIC);
        gov.useDynMinThrottle = (pidProfile->governor.flags & BIT(GOV_FLAG_DYN_MIN_THROTTLE)) && gov.useElectricMotor;
        gov.useVoltageComp = (pidProfile->governor.flags & BIT(GOV_FLAG_VOLTAGE_COMP)) && (getBatteryVoltageSource() == VOLTAGE_METER_ADC) && gov.useElectricMotor;
        gov.useAutorotation = (gov.autorotationTimeout > 0);

        gov.K  = pidProfile->governor.gain / 100.0f;
        gov.Kp = pidProfile->governor.p_gain / 10.0f;
        gov.Ki = pidProfile->governor.i_gain / 10.0f;
        gov.Kd = pidProfile->governor.d_gain / 1000.0f;
        gov.Kf = pidProfile->governor.f_gain / 100.0f;

        gov.maxP = pidProfile->governor.p_limit / 100.0f;
        gov.maxI = pidProfile->governor.i_limit / 100.0f;
        gov.maxD = pidProfile->governor.d_limit / 100.0f;
        gov.maxF = pidProfile->governor.f_limit / 100.0f;

        gov.minP = -gov.maxP;
        gov.minI = -gov.maxI;
        gov.minD = -gov.maxD;
        gov.minF = 0;

        gov.maxThrottle = pidProfile->governor.max_throttle / 100.0f;
        gov.minActiveThrottle = pidProfile->governor.min_throttle / 100.0f;

        gov.minSpoolupThrottle = gov.idleThrottle;
        gov.maxSpoolupThrottle = gov.maxThrottle;

        gov.voltageCompGain = 1.0f;

        gov.fallbackRatio = (100 - constrain(pidProfile->governor.fallback_drop, 0, 50)) / 100.0f;

        gov.dynMinThrottle = pidProfile->governor.dyn_min_throttle / 100.0f;

        gov.yawWeight = pidProfile->governor.yaw_weight / 100.0f;
        gov.cyclicWeight = pidProfile->governor.cyclic_weight / 100.0f;
        gov.collectiveWeight = pidProfile->governor.collective_weight / 100.0f;
        gov.collectiveCurve = pidProfile->governor.collective_curve;

        gov.fullHeadSpeed = constrainf(pidProfile->governor.headspeed, 100, 50000);
        gov.fullHeadSpeedRatio = 1.0f;
        gov.requestedHeadSpeed = gov.fullHeadSpeed;

        gov.motorRPMGlitchDelta = (gov.fullHeadSpeed / gov.mainGearRatio) * GOV_HS_GLITCH_DELTA;
        gov.motorRPMGlitchLimit = (gov.fullHeadSpeed / gov.mainGearRatio) * GOV_HS_GLITCH_LIMIT;

        govInitTTA(pidProfile);
    }
}

static float INIT_CODE govCalcRate(uint16_t param, uint16_t min, uint16_t max)
{
    if (param)
        return 10 * pidGetDT() / constrain(param,min,max);
    else
        return 0;
}

void INIT_CODE governorInit(const pidProfile_t *pidProfile)
{
    if (getMotorCount() > 0)
    {
        validateAndFixGovernorConfig();

        gov.state = GOV_STATE_THROTTLE_OFF;

        gov.govMode = governorConfig()->gov_mode;
        gov.throttleType = governorConfig()->gov_throttle_type;

        switch (gov.govMode)
        {
            case GOV_MODE_LIMIT:
            case GOV_MODE_DIRECT:
                break;
            case GOV_MODE_ELECTRIC:
            case GOV_MODE_NITRO:
                if (!isMotorFastRpmSourceActive(0)) {
                    setArmingDisabled(ARMING_DISABLED_GOVERNOR);
                    setArmingDisabled(ARMING_DISABLED_RPM_SIGNAL);
                    gov.govMode = GOV_MODE_NONE;
                }
                break;
            default:
                gov.govMode = GOV_MODE_NONE;
                break;
        }

        if (gov.govMode)
        {
            gov.mainGearRatio = getMainGearRatio();

            gov.throttleStartupRate  = govCalcRate(governorConfig()->gov_startup_time, 1, 600);
            gov.throttleSpoolupRate  = govCalcRate(governorConfig()->gov_spoolup_time, 1, 600);
            gov.throttleTrackingRate = govCalcRate(governorConfig()->gov_tracking_time, 1, 600);
            gov.throttleRecoveryRate = govCalcRate(governorConfig()->gov_recovery_time, 1, 600);
            gov.throttleSpooldownRate  = govCalcRate(governorConfig()->gov_spooldown_time, 1, 600);

            gov.throttleHoldTimeout  = governorConfig()->gov_throttle_hold_timeout * 100;
            gov.autorotationTimeout = governorConfig()->gov_autorotation_timeout * 1000;

            gov.idleThrottle = governorConfig()->gov_idle_throttle / 1000.0f;
            gov.autoThrottle = governorConfig()->gov_auto_throttle / 1000.0f;

            gov.handoverThrottle = governorConfig()->gov_handover_throttle / 100.0f;

            for (int i=0; i<GOV_THROTTLE_CURVE_POINTS; i++)
                gov.throttleCurve[i] = governorConfig()->gov_bypass_throttle[i] / 200.0f;

            difFilterInit(&gov.differentiator, governorConfig()->gov_d_filter / 10.0f, gyro.targetRateHz);

            ewma1FilterInit(&gov.motorRPMKFilter, GOV_RPM_K_CUTOFF, gyro.targetRateHz);

            lowpassFilterInit(&gov.motorVoltageFilter, LPF_PT2, governorConfig()->gov_pwr_filter, gyro.targetRateHz, 0);
            lowpassFilterInit(&gov.motorRPMFilter, LPF_PT2, governorConfig()->gov_rpm_filter, gyro.targetRateHz, 0);
            lowpassFilterInit(&gov.ttaFilter, LPF_PT2, governorConfig()->gov_tta_filter, gyro.targetRateHz, 0);
            lowpassFilterInit(&gov.precompFilter, LPF_PT2, governorConfig()->gov_ff_filter, gyro.targetRateHz, 0);

            governorInitProfile(pidProfile);
        }
    }
}
