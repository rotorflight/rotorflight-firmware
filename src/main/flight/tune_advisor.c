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

// Tune advisor: in-flight statistics on how the helicopter answers the rate loop, read over
// MSP (MSP2_GET_TUNE_ADVISOR) by the radio/Configurator, which turn them into per-axis advice.
// Ported from Wingflight. Heli differences: the flying check (spooled up), yaw in the motion
// check, |collective| instead of throttle bands, and a counter-output without F, so the tail and
// collective-to-pitch precomp do not count as braking.
// The firmware only measures; the advice rules live in the clients so they can change without
// a flash.
//
// Only plain rate flight counts: spooled up, airborne, the body actually rotating recently, and
// no leveling/trainer/rescue layer changing the setpoint.
//
// Feed-forward match. F sends the setpoint straight to the surfaces, so gyro / setpoint says how
// well F fits the airframe: 1.0 = the aircraft flies the rate it is asked for, above 1 = F is hot.
// The aircraft answers late (servo, aero), so the setpoint is compared delayed by 0..250 ms and
// the delay with the best correlation wins. Samples with a saturated surface are left out: there
// the rate is capped by travel, not by F. The ratio is also split by stick size (large requests
// run out of authority) and by |collective| (rotor load changes cyclic and tail authority).
//
// Stick releases. After a roll/pitch/yaw input of at least TA_RELEASE_SP_MIN is released and
// the stick stays centred, the opposite-sign rate peak within TA_RELEASE_WINDOW is the rebound.
// The controller's counter-output and I at release are kept next to it, so a client can tell
// airframe rebound (small counter-output, I near 0: needs damping) from I-term push-back.
//
// Shake. An oscillating loop (usually P too high) also leaves an opposite-sign peak after every
// stop, so it reads as rebound. The RMS of the gyro, high-passed at 2 Hz, while every stick is
// centred and the stop has settled tells the two apart: a tuned heli holds a few deg/s there,
// an oscillating one tens. Every stick, because a commanded axis couples into the others (a
// flip moves roll too); settled, because a slow rebound is still moving the heli until the
// end of TA_RELEASE_WINDOW.
//
// Tunes. Statistics never mix two tunes: the tune is checked when arming, and in flight after a
// profile switch, an adjustment or an MSP write of the tune. There are two sets. Switching to
// another PID or rate profile keeps the set of the profile left, so a pilot who flies on one
// profile and lands on another still has the flight when the radio reads it after the disarm;
// switching back continues it. A third profile replaces the set with less data. Editing a profile
// drops the sets measured on its old values. The set reported is the one with more data from the
// last flight, together with the tune it was measured on, which need not be the active one.
// Everything accumulates across flights, so the numbers firm up, until MSP2_CLEAR_TUNE_ADVISOR.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#ifdef USE_TUNE_ADVISOR

#include "common/maths.h"

#ifndef UNIT_TEST
#include "config/config.h"

#include "fc/rc.h"
#include "fc/rc_rates.h"
#include "fc/runtime_config.h"

#include "flight/airborne.h"
#include "flight/governor.h"
#include "flight/mixer.h"
#include "flight/pid.h"

#include "pg/pid.h"
#endif

#include "tune_advisor.h"

typedef struct {
    float ab;                   // sum setpoint * gyro
    float aa;                   // sum setpoint^2
    float bb;                   // sum gyro^2
    uint32_t count;
} taSums_t;

typedef enum {
    TA_REL_IDLE = 0,            // stick centred
    TA_REL_ACTIVE,              // stick out, tracking peaks
    TA_REL_RELEASED,            // stick back, watching for the rebound
} taReleaseState_e;

typedef struct {
    taReleaseState_e state;
    float spMax, spMin;         // setpoint extremes while the stick was out
    float gyroMax, gyroMin;
    float sign;                 // direction of the input that was released
    float spPeak;               // |setpoint| peak of that input
    float gyroPeak;             // rate peak in that direction
    float rebound;              // opposite-direction rate peak after release
    float counter;              // opposite-direction surface peak after release
    float iterm;                // I at release, positive = opposing the input
    uint16_t since;             // samples since release
} taRelease_t;

// Running state of one axis: follows the last samples, whatever the tune
typedef struct {
    float spHist[TA_LAG_MAX + 1];
    float deflHist[TA_LAG_MAX + 1];
    bool okHist[TA_LAG_MAX + 1];    // sample was usable for the FF match

    taRelease_t rel;

    float shakeLp;              // slow part of the gyro, removed before the shake is measured
    uint16_t shakeQuiet;        // samples the stick has been centred
} taAxis_t;

// Statistics of one axis on one tune
typedef struct {
    taSums_t lag[TA_LAG_MAX + 1];
    uint8_t bestLag;
    taSums_t spBand[TA_SP_BAND_COUNT];
    taSums_t collBand[TA_COLL_BAND_COUNT];

    uint32_t fullCount;
    uint32_t fullSatCount;
    float fullRate;             // sum of rate in the stick direction
    float fullSetpoint;         // sum of |setpoint|
    float fullMaxRate;

    uint16_t releases;
    uint16_t bigRebounds;
    float sumRebound;
    float sumOvershoot;
    float sumCounter;
    float sumIterm;

    uint32_t shakeCount;
    float shakeSumSq;
} taStats_t;

// Statistics measured on one tune
typedef struct {
    tuneAdvisorTune_t tune;
    uint32_t validSamples;
    uint32_t flightSamples;     // validSamples of the current or last flight
    taStats_t axis[XYZ_AXIS_COUNT];
} taSet_t;

typedef struct {
    taAxis_t axis[XYZ_AXIS_COUNT];
    taSet_t set[2];
    uint8_t active;             // the set being counted into
    uint8_t histPos;
    uint32_t sampleCount;       // samples processed since reset, for the history fill
    uint16_t sinceMotion;       // samples since the body last rotated at TA_MOTION_RATE
    bool collecting;

#ifndef UNIT_TEST
    // Block average of PID loops into one sample
    tuneAdvisorSample_t acc;
    uint16_t accCount;
    bool accValid;
    float accTime;
    bool wasArmed;
    bool tuneChanged;           // a profile or an adjusted setting changed: check the tune
#endif
} tuneAdvisor_t;

static tuneAdvisor_t ta;

void tuneAdvisorReset(void)
{
    const tuneAdvisorTune_t tune = ta.set[ta.active].tune;

    memset(&ta, 0, sizeof(ta));
    ta.sinceMotion = UINT16_MAX;
    ta.set[ta.active].tune = tune;
}

static bool sameTune(const tuneAdvisorTune_t *a, const tuneAdvisorTune_t *b)
{
    return a->pidProfile == b->pidProfile && a->pidHash == b->pidHash &&
        a->rateProfile == b->rateProfile && a->rateHash == b->rateHash;
}

// Same profile, other values: whatever was measured on the old ones is out of date
static bool tuneEdited(const tuneAdvisorTune_t *a, const tuneAdvisorTune_t *b)
{
    return (a->pidProfile == b->pidProfile && a->pidHash != b->pidHash) ||
        (a->rateProfile == b->rateProfile && a->rateHash != b->rateHash);
}

// The last flight decides; with none in either set, everything counted since the clear
static bool hasMoreData(const taSet_t *a, const taSet_t *b)
{
    if (a->flightSamples != b->flightSamples)
        return a->flightSamples > b->flightSamples;

    return a->validSamples > b->validSamples;
}

static const taSet_t *reportedSet(void)
{
    const taSet_t *active = &ta.set[ta.active];
    const taSet_t *kept = &ta.set[ta.active ^ 1];

    return hasMoreData(kept, active) ? kept : active;
}

void tuneAdvisorStartFlight(void)
{
    ta.set[0].flightSamples = 0;
    ta.set[1].flightSamples = 0;
}

bool tuneAdvisorSetTune(const tuneAdvisorTune_t *tune)
{
    if (sameTune(&ta.set[ta.active].tune, tune))
        return false;

    for (int i = 0; i < 2; i++) {
        if (tuneEdited(&ta.set[i].tune, tune))
            memset(&ta.set[i], 0, sizeof(ta.set[i]));
    }

    const uint8_t other = ta.active ^ 1;

    if (sameTune(&ta.set[other].tune, tune)) {
        ta.active = other;
    }
    else {
        if (hasMoreData(&ta.set[ta.active], &ta.set[other]))
            ta.active = other;
        memset(&ta.set[ta.active], 0, sizeof(ta.set[ta.active]));
        ta.set[ta.active].tune = *tune;
    }

    // Stick history, releases and centred time began on the other tune
    memset(ta.axis, 0, sizeof(ta.axis));

    return true;
}

bool tuneAdvisorGetTune(tuneAdvisorTune_t *out)
{
    const taSet_t *set = reportedSet();

    *out = set->tune;

    return set->validSamples > 0;
}

static void addSums(taSums_t *s, float a, float b)
{
    s->ab += a * b;
    s->aa += a * a;
    s->bb += b * b;
    s->count++;
}

static float sumsGain(const taSums_t *s)
{
    return (s->aa > 0) ? s->ab / s->aa : 0;
}

static float sumsCorr(const taSums_t *s)
{
    const float d = s->aa * s->bb;
    return (d > 0) ? s->ab / sqrtf(d) : 0;
}

static void updateBestLag(taStats_t *st)
{
    float best = -2;
    for (int lag = 0; lag <= TA_LAG_MAX; lag++) {
        if (st->lag[lag].count > 0) {
            const float r = sumsCorr(&st->lag[lag]);
            if (r > best) {
                best = r;
                st->bestLag = lag;
            }
        }
    }
}

static bool ffUsable(float setpoint, bool saturated)
{
    const float a = fabsf(setpoint);
    return a >= TA_SP_MIN && !saturated;
}

static void processFeedforward(taAxis_t *ax, taStats_t *st, const tuneAdvisorSample_t *s, int axis, uint8_t pos)
{
    const float sp = s->setpoint[axis];
    const float gyro = s->gyro[axis];

    ax->spHist[pos] = sp;
    ax->deflHist[pos] = s->deflection[axis];
    ax->okHist[pos] = s->valid && ffUsable(sp, s->saturated[axis]);

    if (!s->valid || s->saturated[axis])
        return;

    const uint32_t filled = MIN(ta.sampleCount, (uint32_t)(TA_LAG_MAX + 1));

    for (uint32_t lag = 0; lag < filled; lag++) {
        const uint8_t i = (pos + TA_LAG_MAX + 1 - lag) % (TA_LAG_MAX + 1);
        const float a = ax->spHist[i];
        if (ax->okHist[i] && fabsf(a) < TA_SP_HIGH)
            addSums(&st->lag[lag], a, gyro);
    }

    if (st->bestLag >= filled)
        return;

    const uint8_t i = (pos + TA_LAG_MAX + 1 - st->bestLag) % (TA_LAG_MAX + 1);
    const float a = ax->spHist[i];

    if (!ax->okHist[i])
        return;

    const float mag = fabsf(a);
    const int band = (mag < TA_SP_MID) ? TA_SP_BAND_LOW : (mag < TA_SP_HIGH) ? TA_SP_BAND_MID : TA_SP_BAND_HIGH;
    addSums(&st->spBand[band], a, gyro);

    if (mag < TA_SP_HIGH) {
        const int coll = (s->collective < TA_COLL_LOW) ? TA_COLL_BAND_LOW : (s->collective < TA_COLL_HIGH) ? TA_COLL_BAND_MID : TA_COLL_BAND_HIGH;
        addSums(&st->collBand[coll], a, gyro);
    }
}

// Rate now against the full-stick request one best-lag ago, as for the FF match. Direction comes
// from the setpoint, not the stick: yaw is negated between the two (setpoint.c).
static void processFullStick(const taAxis_t *ax, taStats_t *st, const tuneAdvisorSample_t *s, int axis, uint8_t pos)
{
    const uint8_t lag = (ta.sampleCount > (uint32_t)st->bestLag) ? st->bestLag : 0;
    const uint8_t i = (pos + TA_LAG_MAX + 1 - lag) % (TA_LAG_MAX + 1);
    const float sp = ax->spHist[i];

    if (!s->valid || fabsf(ax->deflHist[i]) < TA_FULL_STICK)
        return;

    const float dir = (sp >= 0) ? 1.0f : -1.0f;
    const float rate = dir * s->gyro[axis];

    st->fullCount++;
    if (s->saturated[axis])
        st->fullSatCount++;
    st->fullRate += rate;
    st->fullSetpoint += fabsf(sp);
    st->fullMaxRate = MAX(st->fullMaxRate, rate);
}

static void releaseStart(taRelease_t *r, float sp, float gyro)
{
    r->state = TA_REL_ACTIVE;
    r->spMax = r->spMin = sp;
    r->gyroMax = r->gyroMin = gyro;
}

static void releaseFinish(taRelease_t *r, taStats_t *st)
{
    if (r->spPeak >= TA_RELEASE_SP_MIN && r->gyroPeak >= TA_RELEASE_GYRO_MIN) {
        const float rebound = MAX(r->rebound, 0.0f) / r->gyroPeak;

        st->releases++;
        if (rebound >= TA_REBOUND_BIG)
            st->bigRebounds++;
        st->sumRebound += rebound;
        st->sumOvershoot += r->gyroPeak / r->spPeak;
        st->sumCounter += MAX(r->counter, 0.0f);
        st->sumIterm += r->iterm;
    }

    r->state = TA_REL_IDLE;
}

static void processRelease(taAxis_t *ax, taStats_t *st, const tuneAdvisorSample_t *s, int axis)
{
    taRelease_t *r = &ax->rel;
    const float sp = s->setpoint[axis];
    const float gyro = s->gyro[axis];
    const bool centred = fabsf(sp) < TA_STICK_CENTER;

    if (!s->valid || st->releases == UINT16_MAX) {
        r->state = TA_REL_IDLE;
        return;
    }

    switch (r->state) {
        case TA_REL_IDLE:
            if (!centred)
                releaseStart(r, sp, gyro);
            break;

        case TA_REL_ACTIVE:
            if (!centred) {
                r->spMax = MAX(r->spMax, sp);
                r->spMin = MIN(r->spMin, sp);
                r->gyroMax = MAX(r->gyroMax, gyro);
                r->gyroMin = MIN(r->gyroMin, gyro);
            }
            else {
                r->sign = (r->spMax >= -r->spMin) ? 1.0f : -1.0f;
                r->spPeak = (r->sign > 0) ? r->spMax : -r->spMin;
                r->gyroPeak = (r->sign > 0) ? r->gyroMax : -r->gyroMin;
                r->rebound = -r->sign * gyro;
                r->counter = -r->sign * s->feedback[axis];
                r->iterm = -r->sign * s->iterm[axis];
                r->since = 0;
                r->state = TA_REL_RELEASED;
            }
            break;

        case TA_REL_RELEASED:
            if (!centred) {
                if (r->since >= TA_RELEASE_MIN_QUIET)
                    releaseFinish(r, st);
                releaseStart(r, sp, gyro);
                break;
            }
            r->since++;
            if (r->since <= TA_RELEASE_PEAK_TAIL)
                r->gyroPeak = MAX(r->gyroPeak, r->sign * gyro);
            r->rebound = MAX(r->rebound, -r->sign * gyro);
            r->counter = MAX(r->counter, -r->sign * s->feedback[axis]);
            if (r->since >= TA_RELEASE_WINDOW)
                releaseFinish(r, st);
            break;
    }
}

// centred: every axis's setpoint is inside TA_STICK_CENTER
static void processShake(taAxis_t *ax, taStats_t *st, const tuneAdvisorSample_t *s, int axis, bool centred)
{
    const float gyro = s->gyro[axis];

    ax->shakeLp += TA_SHAKE_LP_K * (gyro - ax->shakeLp);

    if (!s->valid || !centred) {
        ax->shakeQuiet = 0;
        return;
    }
    if (ax->shakeQuiet < TA_SHAKE_SETTLE) {
        ax->shakeQuiet++;
        return;
    }

    const float shake = gyro - ax->shakeLp;
    st->shakeCount++;
    st->shakeSumSq += shake * shake;
}

void tuneAdvisorProcessSample(const tuneAdvisorSample_t *s)
{
    // All three axes: a pirouette is flying. (Wingflight leaves yaw out because of taxi turns.)
    const float motion = fabsf(s->gyro[FD_ROLL]) + fabsf(s->gyro[FD_PITCH]) + fabsf(s->gyro[FD_YAW]);

    if (motion >= TA_MOTION_RATE)
        ta.sinceMotion = 0;
    else if (ta.sinceMotion < UINT16_MAX)
        ta.sinceMotion++;

    tuneAdvisorSample_t gated = *s;
    gated.valid = s->valid && ta.sinceMotion <= TA_MOTION_HOLD;
    ta.collecting = gated.valid;

    taSet_t *set = &ta.set[ta.active];

    if (gated.valid) {
        set->validSamples++;
        set->flightSamples++;
    }

    ta.sampleCount++;
    ta.histPos = (ta.histPos + 1) % (TA_LAG_MAX + 1);

    const bool centred = fabsf(s->setpoint[FD_ROLL]) < TA_STICK_CENTER &&
                         fabsf(s->setpoint[FD_PITCH]) < TA_STICK_CENTER &&
                         fabsf(s->setpoint[FD_YAW]) < TA_STICK_CENTER;

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        taAxis_t *ax = &ta.axis[axis];
        taStats_t *st = &set->axis[axis];

        processFeedforward(ax, st, &gated, axis, ta.histPos);
        processFullStick(ax, st, &gated, axis, ta.histPos);
        processRelease(ax, st, &gated, axis);
        processShake(ax, st, &gated, axis, centred);

        if ((ta.sampleCount % TA_SAMPLE_HZ) == 0)
            updateBestLag(st);
    }
}

void tuneAdvisorGetAxis(int axis, tuneAdvisorAxis_t *out)
{
    const taStats_t *st = &reportedSet()->axis[axis];
    const taSums_t *best = &st->lag[st->bestLag];

    memset(out, 0, sizeof(*out));

    out->ffCount = best->count;
    out->ffGain = sumsGain(best);
    out->ffCorr = sumsCorr(best);
    out->ffLagMs = st->bestLag * (1000 / TA_SAMPLE_HZ);

    for (int i = 0; i < TA_SP_BAND_COUNT; i++) {
        out->spBand[i].gain = sumsGain(&st->spBand[i]);
        out->spBand[i].count = st->spBand[i].count;
    }
    for (int i = 0; i < TA_COLL_BAND_COUNT; i++) {
        out->collBand[i].gain = sumsGain(&st->collBand[i]);
        out->collBand[i].count = st->collBand[i].count;
    }

    out->fullCount = st->fullCount;
    out->fullSatCount = st->fullSatCount;
    out->fullRatio = (st->fullSetpoint > 0) ? st->fullRate / st->fullSetpoint : 0;
    out->fullMaxRate = st->fullMaxRate;

    out->releases = st->releases;
    out->bigRebounds = st->bigRebounds;
    if (st->releases) {
        out->meanRebound = st->sumRebound / st->releases;
        out->meanOvershoot = st->sumOvershoot / st->releases;
        out->meanCounter = st->sumCounter / st->releases;
        out->meanIterm = st->sumIterm / st->releases;
    }

    out->shakeCount = st->shakeCount;
    if (st->shakeCount)
        out->shakeRms = sqrtf(st->shakeSumSq / st->shakeCount);
}

uint32_t tuneAdvisorGetValidSamples(void)
{
    return reportedSet()->validSamples;
}

bool tuneAdvisorIsCollecting(void)
{
    return ta.collecting;
}

#ifndef UNIT_TEST

static uint32_t hashBytes(uint32_t h, const void *data, size_t len)
{
    const uint8_t *p = data;
    for (size_t i = 0; i < len; i++) {
        h = (h ^ p[i]) * 16777619u;     // FNV-1a
    }
    return h;
}

// The hashes cover anything that changes what the statistics describe. Worked out when arming and
// after a change in flight (tuneAdvisorTuneChanged()), so the numbers always belong to one tune.
void tuneAdvisorReadTune(tuneAdvisorTune_t *tune)
{
    const pidProfile_t *pid = currentPidProfile;
    const controlRateConfig_t *rate = currentControlRateProfile;
    uint32_t h;

    memset(tune, 0, sizeof(*tune));

    tune->pidProfile = getCurrentPidProfileIndex();
    tune->rateProfile = getCurrentControlRateProfileIndex();

    h = 2166136261u;
    h = hashBytes(h, pid->pid, sizeof(pid->pid));
    h = hashBytes(h, &pid->cyclic_master_gain, sizeof(pid->cyclic_master_gain));
    h = hashBytes(h, &pid->yaw_master_gain, sizeof(pid->yaw_master_gain));
    h = hashBytes(h, &pid->iterm_relax_type, sizeof(pid->iterm_relax_type));
    h = hashBytes(h, pid->iterm_relax_cutoff, sizeof(pid->iterm_relax_cutoff));
    h = hashBytes(h, &pid->pid_mode, sizeof(pid->pid_mode));
    h = hashBytes(h, pid->gyro_cutoff, sizeof(pid->gyro_cutoff));
    tune->pidHash = h;

    h = 2166136261u;
    h = hashBytes(h, &rate->rates_type, sizeof(rate->rates_type));
    h = hashBytes(h, rate->rcRates, sizeof(rate->rcRates));
    h = hashBytes(h, rate->rcExpo, sizeof(rate->rcExpo));
    h = hashBytes(h, rate->sRates, sizeof(rate->sRates));
    h = hashBytes(h, &rate->cyclic_polar, sizeof(rate->cyclic_polar));
    h = hashBytes(h, &rate->cyclic_ring, sizeof(rate->cyclic_ring));
    tune->rateHash = h;

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        tune->P[axis] = pid->pid[axis].P;
        tune->F[axis] = pid->pid[axis].F;
        tune->B[axis] = pid->pid[axis].B;
        tune->relaxCutoff[axis] = pid->iterm_relax_cutoff[axis];
        tune->rcRate[axis] = rate->rcRates[axis];
        tune->sRate[axis] = rate->sRates[axis];
    }
    tune->relaxType = pid->iterm_relax_type;
    tune->ratesType = rate->rates_type;
    tune->cyclicPolar = rate->cyclic_polar;
    tune->cyclicRing = rate->cyclic_ring;
}

static bool plainRateFlight(void)
{
    return ARMING_FLAG(ARMED) && isSpooledUp() && isAirborne() &&
        !FLIGHT_MODE(ANGLE_MODE | HORIZON_MODE | TRAINER_MODE | ALTHOLD_MODE | RESCUE_MODE |
                     GPS_RESCUE_MODE | FAILSAFE_MODE);
}

void tuneAdvisorTuneChanged(void)
{
    ta.tuneChanged = true;
}

void tuneAdvisorUpdate(float dT)
{
    const bool armed = ARMING_FLAG(ARMED);

    if (armed && !ta.wasArmed) {
        tuneAdvisorTune_t tune;
        tuneAdvisorReadTune(&tune);
        tuneAdvisorStartFlight();
        tuneAdvisorSetTune(&tune);
        ta.tuneChanged = false;
    }
    ta.wasArmed = armed;

    const pidAxisData_t *pd = pidGetAxisData();
    tuneAdvisorSample_t *acc = &ta.acc;

    if (ta.accCount == 0) {
        memset(acc, 0, sizeof(*acc));
        ta.accValid = true;
    }

    // While a profile switch blends the gains, they belong to neither tune
    ta.accValid = ta.accValid && plainRateFlight() && !pidBlendActive();
    acc->collective += getCollectiveDeflectionAbs();
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc->setpoint[axis] += pd[axis].setPoint;
        acc->gyro[axis] += pd[axis].gyroRate;
        acc->iterm[axis] += pd[axis].I;
        acc->feedback[axis] += pd[axis].pidSum - pd[axis].F - pd[axis].O;
        acc->deflection[axis] += getRcDeflection(axis);
        acc->saturated[axis] |= pidAxisSaturated(axis);
    }
    ta.accCount++;
    ta.accTime += dT;

    if (ta.accTime < 1.0f / TA_SAMPLE_HZ)
        return;

    // A profile switch or an adjustment in flight changes the tune too. The sample it happened
    // in belongs to neither tune and is dropped. The tune is only read again after
    // tuneAdvisorTuneChanged() was called, not on every sample.
    if (armed && ta.tuneChanged) {
        tuneAdvisorTune_t tune;
        tuneAdvisorReadTune(&tune);
        ta.tuneChanged = false;
        if (tuneAdvisorSetTune(&tune)) {
            ta.accCount = 0;
            ta.accTime = 0;
            return;
        }
    }

    const float k = 1.0f / ta.accCount;
    acc->valid = ta.accValid;
    acc->collective *= k;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc->setpoint[axis] *= k;
        acc->gyro[axis] *= k;
        acc->iterm[axis] *= k;
        acc->feedback[axis] *= k;
        acc->deflection[axis] *= k;
    }

    tuneAdvisorProcessSample(acc);

    ta.accCount = 0;
    ta.accTime -= 1.0f / TA_SAMPLE_HZ;
}

#endif // !UNIT_TEST

#endif // USE_TUNE_ADVISOR
