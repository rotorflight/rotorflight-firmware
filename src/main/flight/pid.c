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

#include "common/axis.h"
#include "common/filter.h"

#include "config/config_reset.h"

#include "pg/pg.h"
#include "pg/pid.h"
#include "pg/adjustments.h"
#include "pg/pg_ids.h"

#include "drivers/pwm_output.h"
#include "drivers/dshot_command.h"
#include "drivers/sound_beeper.h"
#include "drivers/time.h"

#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"

#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_rates.h"
#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/rescue.h"
#include "flight/trainer.h"
#include "flight/leveling.h"
#include "flight/governor.h"
#include "flight/rpm_filter.h"

#include "pid.h"

static FAST_DATA_ZERO_INIT pidData_t pid;

static const uint8_t error_decay_rate_curve[PID_LOOKUP_CURVE_POINTS]   = { 12,13,14,15,17,20,23,28,36,49,78,187,250,250,250,250 };
static const uint8_t error_decay_limit_curve[PID_LOOKUP_CURVE_POINTS]  = { 12,12,12,12,12,12,12,12,12,12,12,12,12,12,12,12 };

static const uint8_t offset_decay_rate_curve[PID_LOOKUP_CURVE_POINTS]  = { 250,250,250,250,250,30,5,0,0,0,0,0,0,0,0,0 };
static const uint8_t offset_decay_limit_curve[PID_LOOKUP_CURVE_POINTS] = { 12,12,10,8,6,4,2,2,2,2,2,2,2,2,2,2 };

static const uint8_t offset_bleed_rate_curve[PID_LOOKUP_CURVE_POINTS]  = { 0,0,0,0,0,0,2,4,30,250,250,250,250,250,250,250 };
static const uint8_t offset_bleed_limit_curve[PID_LOOKUP_CURVE_POINTS] = { 0,0,0,0,0,0,15,40,100,150,200,250,250,250,250,250 };

static const uint8_t offset_charge_curve[PID_LOOKUP_CURVE_POINTS]      = { 0,100,100,100,100,100,95,90,82,76,72,68,65,62,60,58 };
static const uint8_t offset_flood_curve[PID_LOOKUP_CURVE_POINTS]       = { 0,0,0,20,50,100,180,220,220,220,220,220,220,220,220,220 };


//// Access functions

float pidGetDT(void)
{
    return pid.dT;
}

float pidGetPidFrequency(void)
{
    return pid.freq;
}

float pidGetSetpoint(int axis)
{
    return pid.data[axis].setPoint;
}

float pidGetOutput(int axis)
{
    return pid.data[axis].pidSum;
}

float pidGetSlowOutput(int axis)
{
    // P + I + F (feedforward and precomp), without the fast D and B terms
    return pid.data[axis].P + pid.data[axis].I + pid.data[axis].F;
}

float pidGetYawInertiaPrecomp(void)
{
    // Main rotor inertia precomp in the yaw output, with direction
    return pid.precomp.yawInertiaPrecomp;
}

float pidGetCollective(void)
{
    return pid.collective;
}

const pidAxisData_t * pidGetAxisData(void)
{
    return pid.data;
}

void INIT_CODE pidReset(void)
{
    memset(pid.data, 0, sizeof(pid.data));
    pid.precomp.yawInertiaPrecomp = 0;
}

void INIT_CODE pidResetAxisError(int axis)
{
    pid.data[axis].I = 0;
    pid.data[axis].axisError = 0;
    pid.data[axis].O = 0;
    pid.data[axis].axisOffset = 0;
}

void INIT_CODE pidResetAxisErrors(void)
{
    for (int axis = 0; axis < 3; axis++) {
        pid.data[axis].I = 0;
        pid.data[axis].axisError = 0;
        pid.data[axis].O = 0;
        pid.data[axis].axisOffset = 0;
    }
}


//// Adjustment functions

int get_ADJUSTMENT_PID_PROFILE(void)
{
    return getCurrentPidProfileIndex() + 1;
}

void set_ADJUSTMENT_PID_PROFILE(int value)
{
    changePidProfile(value - 1);
}

int get_ADJUSTMENT_PITCH_P_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].P;
}

void set_ADJUSTMENT_PITCH_P_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].P = value;
    pid.coef[PID_PITCH].Kp = PITCH_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_ROLL_P_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].P;
}

void set_ADJUSTMENT_ROLL_P_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].P = value;
    pid.coef[PID_ROLL].Kp = ROLL_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_YAW_P_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].P;
}

void set_ADJUSTMENT_YAW_P_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].P = value;
    pid.coef[PID_YAW].Kp = YAW_P_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_I_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].I;
}

void set_ADJUSTMENT_PITCH_I_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].I = value;
    pid.coef[PID_PITCH].Ki = PITCH_I_TERM_SCALE * value;

    if (currentPidProfile->pid[PID_PITCH].O > 0 && currentPidProfile->pid[PID_PITCH].I > 0)
      pid.coef[PID_PITCH].Kc = pid.coef[PID_PITCH].Ko / pid.coef[PID_PITCH].Ki;
    else
      pid.coef[PID_PITCH].Kc = 0;
}

int get_ADJUSTMENT_ROLL_I_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].I;
}

void set_ADJUSTMENT_ROLL_I_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].I = value;
    pid.coef[PID_ROLL].Ki = ROLL_I_TERM_SCALE * value;

    if (currentPidProfile->pid[PID_ROLL].O > 0 && currentPidProfile->pid[PID_ROLL].I > 0)
      pid.coef[PID_ROLL].Kc = pid.coef[PID_ROLL].Ko / pid.coef[PID_ROLL].Ki;
    else
      pid.coef[PID_ROLL].Kc = 0;
}

int get_ADJUSTMENT_YAW_I_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].I;
}

void set_ADJUSTMENT_YAW_I_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].I = value;
    pid.coef[PID_YAW].Ki = YAW_I_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_D_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].D;
}

void set_ADJUSTMENT_PITCH_D_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].D = value;
    pid.coef[PID_PITCH].Kd = PITCH_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_ROLL_D_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].D;
}

void set_ADJUSTMENT_ROLL_D_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].D = value;
    pid.coef[PID_ROLL].Kd = ROLL_D_TERM_SCALE * value * (pid.pidMode == 4 ? 0.2f : 1.0f);
}

int get_ADJUSTMENT_YAW_D_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].D;
}

void set_ADJUSTMENT_YAW_D_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].D = value;
    pid.coef[PID_YAW].Kd = YAW_D_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_F_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].F;
}

void set_ADJUSTMENT_PITCH_F_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].F = value;
    pid.coef[PID_PITCH].Kf = PITCH_F_TERM_SCALE * value;
}

int get_ADJUSTMENT_ROLL_F_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].F;
}

void set_ADJUSTMENT_ROLL_F_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].F = value;
    pid.coef[PID_ROLL].Kf = ROLL_F_TERM_SCALE * value;
}

int get_ADJUSTMENT_YAW_F_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].F;
}

void set_ADJUSTMENT_YAW_F_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].F = value;
    pid.coef[PID_YAW].Kf = YAW_F_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_B_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].B;
}

void set_ADJUSTMENT_PITCH_B_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].B = value;
    pid.coef[PID_PITCH].Kb = PITCH_B_TERM_SCALE * value * (pid.pidMode == 4 ? 10 : 1);
}

int get_ADJUSTMENT_ROLL_B_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].B;
}

void set_ADJUSTMENT_ROLL_B_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].B = value;
    pid.coef[PID_ROLL].Kb = ROLL_B_TERM_SCALE * value * (pid.pidMode == 4 ? 0.2f : 1.0f);
}

int get_ADJUSTMENT_YAW_B_GAIN(void)
{
    return currentPidProfile->pid[PID_YAW].B;
}

void set_ADJUSTMENT_YAW_B_GAIN(int value)
{
    currentPidProfile->pid[PID_YAW].B = value;
    pid.coef[PID_YAW].Kb = YAW_B_TERM_SCALE * value;
}

int get_ADJUSTMENT_PITCH_O_GAIN(void)
{
    return currentPidProfile->pid[PID_PITCH].O;
}

void set_ADJUSTMENT_PITCH_O_GAIN(int value)
{
    currentPidProfile->pid[PID_PITCH].O = value;
    pid.coef[PID_PITCH].Ko = PITCH_I_TERM_SCALE * value;

    if (currentPidProfile->pid[PID_PITCH].O > 0 && currentPidProfile->pid[PID_PITCH].I > 0)
      pid.coef[PID_PITCH].Kc = pid.coef[PID_PITCH].Ko / pid.coef[PID_PITCH].Ki;
    else
      pid.coef[PID_PITCH].Kc = 0;
}

int get_ADJUSTMENT_ROLL_O_GAIN(void)
{
    return currentPidProfile->pid[PID_ROLL].O;
}

void set_ADJUSTMENT_ROLL_O_GAIN(int value)
{
    currentPidProfile->pid[PID_ROLL].O = value;
    pid.coef[PID_ROLL].Ko = ROLL_I_TERM_SCALE * value;

    if (currentPidProfile->pid[PID_ROLL].O > 0 && currentPidProfile->pid[PID_ROLL].I > 0)
      pid.coef[PID_ROLL].Kc = pid.coef[PID_ROLL].Ko / pid.coef[PID_ROLL].Ki;
    else
      pid.coef[PID_ROLL].Kc = 0;
}

int get_ADJUSTMENT_YAW_CW_GAIN(void)
{
    return currentPidProfile->yaw_cw_stop_gain;
}

void set_ADJUSTMENT_YAW_CW_GAIN(int value)
{
    currentPidProfile->yaw_cw_stop_gain = value;
    pid.yawCWStopGain = pid.yawCWStopGainI = value / 100.0f;
}

int get_ADJUSTMENT_YAW_CCW_GAIN(void)
{
    return currentPidProfile->yaw_ccw_stop_gain;
}

void set_ADJUSTMENT_YAW_CCW_GAIN(int value)
{
    currentPidProfile->yaw_ccw_stop_gain = value;
    pid.yawCCWStopGain = pid.yawCCWStopGainI = value / 100.0f;
}

int get_ADJUSTMENT_YAW_CYCLIC_FF(void)
{
    return currentPidProfile->yaw_cyclic_ff_gain;
}

void set_ADJUSTMENT_YAW_CYCLIC_FF(int value)
{
    currentPidProfile->yaw_cyclic_ff_gain = value;
    pid.precomp.yawCyclicFFGain = value / 100.0f;
}

int get_ADJUSTMENT_YAW_COLLECTIVE_FF(void)
{
    return currentPidProfile->yaw_collective_ff_gain;
}

void set_ADJUSTMENT_YAW_COLLECTIVE_FF(int value)
{
    currentPidProfile->yaw_collective_ff_gain = value;
    pid.precomp.yawCollectiveFFGain = value / 100.0f;
}

int get_ADJUSTMENT_PITCH_COLLECTIVE_FF(void)
{
    return currentPidProfile->pitch_collective_ff_gain;
}

void set_ADJUSTMENT_PITCH_COLLECTIVE_FF(int value)
{
    currentPidProfile->pitch_collective_ff_gain = value;
    pid.precomp.pitchCollectiveFFGain = value / 500.0f;
}

int get_ADJUSTMENT_PITCH_GYRO_CUTOFF(void)
{
    return currentPidProfile->gyro_cutoff[PID_PITCH];
}

void set_ADJUSTMENT_PITCH_GYRO_CUTOFF(int value)
{
    currentPidProfile->gyro_cutoff[PID_PITCH] = value;
    filterUpdate(&pid.gyrorFilter[PID_PITCH], value, pid.freq);
}

int get_ADJUSTMENT_ROLL_GYRO_CUTOFF(void)
{
    return currentPidProfile->gyro_cutoff[PID_ROLL];
}

void set_ADJUSTMENT_ROLL_GYRO_CUTOFF(int value)
{
    currentPidProfile->gyro_cutoff[PID_ROLL] = value;
    filterUpdate(&pid.gyrorFilter[PID_ROLL], value, pid.freq);
}

int get_ADJUSTMENT_YAW_GYRO_CUTOFF(void)
{
    return currentPidProfile->gyro_cutoff[PID_YAW];
}

void set_ADJUSTMENT_YAW_GYRO_CUTOFF(int value)
{
    currentPidProfile->gyro_cutoff[PID_YAW] = value;
    filterUpdate(&pid.gyrorFilter[PID_YAW], value, pid.freq);
}

int get_ADJUSTMENT_PITCH_DTERM_CUTOFF(void)
{
    return currentPidProfile->dterm_cutoff[PID_PITCH];
}

void set_ADJUSTMENT_PITCH_DTERM_CUTOFF(int value)
{
    currentPidProfile->dterm_cutoff[PID_PITCH] = value;
    difFilterUpdate(&pid.dtermFilter[PID_PITCH], value, pid.freq);
}

int get_ADJUSTMENT_ROLL_DTERM_CUTOFF(void)
{
    return currentPidProfile->dterm_cutoff[PID_ROLL];
}

void set_ADJUSTMENT_ROLL_DTERM_CUTOFF(int value)
{
    currentPidProfile->dterm_cutoff[PID_ROLL] = value;
    difFilterUpdate(&pid.dtermFilter[PID_ROLL], value, pid.freq);
}

int get_ADJUSTMENT_YAW_DTERM_CUTOFF(void)
{
    return currentPidProfile->dterm_cutoff[PID_YAW];
}

void set_ADJUSTMENT_YAW_DTERM_CUTOFF(int value)
{
    currentPidProfile->dterm_cutoff[PID_YAW] = value;
    difFilterUpdate(&pid.dtermFilter[PID_YAW], value, pid.freq);
}

int get_ADJUSTMENT_YAW_PRECOMP_CUTOFF(void)
{
    return currentPidProfile->yaw_precomp_cutoff;
}

void set_ADJUSTMENT_YAW_PRECOMP_CUTOFF(int value)
{
    currentPidProfile->yaw_precomp_cutoff = value;
    filterUpdate(&pid.precomp.yawPrecompFilter,
        value * (pid.pidMode == 4 ? 0.1f : 1.0f),
        pid.freq);
}

int get_ADJUSTMENT_CROSS_COUPLING_GAIN(void)
{
    return currentPidProfile->cyclic_cross_coupling_gain;
}

void set_ADJUSTMENT_CROSS_COUPLING_GAIN(int value)
{
    currentPidProfile->cyclic_cross_coupling_gain = value;
    pid.cyclicCrossCouplingGain[FD_PITCH] = currentPidProfile->cyclic_cross_coupling_gain * mixerRotationSign() * -CROSS_COUPLING_SCALE;
    pid.cyclicCrossCouplingGain[FD_ROLL]  = pid.cyclicCrossCouplingGain[FD_PITCH] * currentPidProfile->cyclic_cross_coupling_ratio / -100.0f;
}

int get_ADJUSTMENT_CROSS_COUPLING_RATIO(void)
{
    return currentPidProfile->cyclic_cross_coupling_ratio;
}

void set_ADJUSTMENT_CROSS_COUPLING_RATIO(int value)
{
    currentPidProfile->cyclic_cross_coupling_ratio = value;
    pid.cyclicCrossCouplingGain[FD_PITCH] = currentPidProfile->cyclic_cross_coupling_gain * mixerRotationSign() * -CROSS_COUPLING_SCALE;
    pid.cyclicCrossCouplingGain[FD_ROLL]  = pid.cyclicCrossCouplingGain[FD_PITCH] * currentPidProfile->cyclic_cross_coupling_ratio / -100.0f;
}

int get_ADJUSTMENT_CROSS_COUPLING_CUTOFF(void)
{
    return currentPidProfile->cyclic_cross_coupling_cutoff;
}

void set_ADJUSTMENT_CROSS_COUPLING_CUTOFF(int value)
{
    currentPidProfile->cyclic_cross_coupling_cutoff = value;
    firstOrderHPFUpdate(&pid.crossCouplingFilter[FD_PITCH], value / 10.0f, pid.freq);
    firstOrderHPFUpdate(&pid.crossCouplingFilter[FD_ROLL], value / 10.0f, pid.freq);
}

int get_ADJUSTMENT_INERTIA_PRECOMP_GAIN(void)
{
    return currentPidProfile->yaw_inertia_precomp_gain;
}

void set_ADJUSTMENT_INERTIA_PRECOMP_GAIN(int value)
{
    currentPidProfile->yaw_inertia_precomp_gain = value;
    pid.precomp.yawInertiaGain = value / 200.0f;
}

int get_ADJUSTMENT_INERTIA_PRECOMP_CUTOFF(void)
{
    return currentPidProfile->yaw_inertia_precomp_cutoff;
}

void set_ADJUSTMENT_INERTIA_PRECOMP_CUTOFF(int value)
{
    currentPidProfile->yaw_inertia_precomp_cutoff = value;
    difFilterUpdate(&pid.precomp.yawInertiaFilter, value / 10.0f, pid.freq);
}

int get_ADJUSTMENT_CYCLIC_MASTER_GAIN(void)
{
    return currentPidProfile->cyclic_master_gain;
}

void set_ADJUSTMENT_CYCLIC_MASTER_GAIN(int value)
{
    currentPidProfile->cyclic_master_gain = value;
    pid.masterGain[PID_ROLL] = pid.masterGain[PID_PITCH] = value / 100.0f;
}

int get_ADJUSTMENT_YAW_MASTER_GAIN(void)
{
    return currentPidProfile->yaw_master_gain;
}

void set_ADJUSTMENT_YAW_MASTER_GAIN(int value)
{
    currentPidProfile->yaw_master_gain = value;
    pid.masterGain[PID_YAW] = value / 100.0f;
}


//// Internal functions

static void INIT_CODE pidSetLooptime(uint32_t pidLooptime)
{
    pid.dT = pidLooptime * 1e-6f;
    pid.freq = 1.0f / pid.dT;

#ifdef USE_DSHOT
    dshotSetPidLoopTime(pidLooptime);
#endif
}

static void INIT_CODE pidInitFilters(const pidProfile_t *pidProfile)
{
    // PID Filters
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        lowpassFilterInit(&pid.gyrorFilter[i], LPF_1ST_ORDER, pidProfile->gyro_cutoff[i], pid.freq, LPF_UPDATE);
        difFilterInit(&pid.dtermFilter[i], pidProfile->dterm_cutoff[i], pid.freq);
        difFilterInit(&pid.btermFilter[i], pidProfile->bterm_cutoff[i], pid.freq);
        pt1FilterInit(&pid.relaxFilter[i], 1, pid.freq);
    }

    // RPM change filter
    lowpassFilterInit(&pid.precomp.headspeedFilter, LPF_PT2, 20, pid.freq, 0);
    difFilterInit(&pid.precomp.yawInertiaFilter, pidProfile->yaw_inertia_precomp_cutoff / 10.0f, pid.freq);

    // Collective/cyclic deflection lowpass filters
    lowpassFilterInit(&pid.precomp.yawPrecompFilter, LPF_1ST_ORDER, 10, pid.freq, LPF_UPDATE);

    // Cross-coupling filters
    firstOrderHPFInit(&pid.crossCouplingFilter[FD_PITCH], pidProfile->cyclic_cross_coupling_cutoff / 10.0f, pid.freq);
    firstOrderHPFInit(&pid.crossCouplingFilter[FD_ROLL], pidProfile->cyclic_cross_coupling_cutoff / 10.0f, pid.freq);

    // Offset flood filter
    pt1FilterInit(&pid.offsetFloodRelaxFilter, 1, pid.freq);
}

//// Profile gain blending
//
// When the PID profile is switched in flight, the gains below move from the
// old profile's values to the new one's instead of stepping. The headspeed
// the governor is heading for sets the pace. Rotor and tail authority grow
// with headspeed squared, so profiles tuned for their own headspeed have
// gains that go roughly with 1/headspeed². The progress follows that curve:
// with such profiles the loop gain stays constant through the change, where
// a progress linear in headspeed would overshoot it by up to ~20% (for
// 2500 -> 1500 rpm) on the way. Whenever headspeed
// can't be trusted (external governor, throttle curve, lost RPM signal,
// throttle hold, autorotation, ...) the blend carries on over time instead.
// Every path is rate limited, only moves forward and always comes to an end.
//
// Filters, curves and the governor's own settings still switch at once.

// Smallest headspeed change worth following, relative to the larger one
#define PID_BLEND_MIN_HS_CHANGE     0.05f

typedef struct {
    pidAxisCoef_t coef[PID_AXIS_COUNT];
    float masterGain[PID_AXIS_COUNT];
    float errorLimit[PID_AXIS_COUNT];
    float offsetLimit[XY_AXIS_COUNT];
    float yawCWStopGain;
    float yawCCWStopGain;
    float yawCWStopGainI;
    float yawCCWStopGainI;
    float cyclicCrossCouplingGain[XY_AXIS_COUNT];
    float yawCollectiveFFGain;
    float yawCyclicFFGain;
    float yawInertiaGain;
    float pitchCollectiveFFGain;
} pidGains_t;

// Blending treats the gains as a flat array of floats
STATIC_ASSERT(sizeof(pidGains_t) % sizeof(float) == 0, pidGains_t_holds_only_floats);

typedef struct {
    bool active;
    uint8_t pidMode;

    // Blend progress, 0 = old gains, 1 = new gains
    float ratio;

    // Headspeed progress is measured from this point (ratio and headspeed),
    // taken when headspeed tracking starts or resumes
    bool anchored;
    float anchorRatio;
    float anchorHeadSpeed;

    // Time based progress per second
    float timeRate;

    pidGains_t start;
    pidGains_t target;
} pidBlend_t;

static pidBlend_t blend;

static void pidCalcGains(const pidProfile_t *pidProfile, uint8_t pidMode, pidGains_t *gains)
{
    pidAxisCoef_t *coef = gains->coef;

    // Roll axis
    coef[PID_ROLL].Kp = ROLL_P_TERM_SCALE * pidProfile->pid[PID_ROLL].P;
    coef[PID_ROLL].Ki = ROLL_I_TERM_SCALE * pidProfile->pid[PID_ROLL].I;
    coef[PID_ROLL].Kd = ROLL_D_TERM_SCALE * pidProfile->pid[PID_ROLL].D;
    coef[PID_ROLL].Kf = ROLL_F_TERM_SCALE * pidProfile->pid[PID_ROLL].F;
    coef[PID_ROLL].Kb = ROLL_B_TERM_SCALE * pidProfile->pid[PID_ROLL].B;
    coef[PID_ROLL].Ko = ROLL_I_TERM_SCALE * pidProfile->pid[PID_ROLL].O;

    // Pitch axis
    coef[PID_PITCH].Kp = PITCH_P_TERM_SCALE * pidProfile->pid[PID_PITCH].P;
    coef[PID_PITCH].Ki = PITCH_I_TERM_SCALE * pidProfile->pid[PID_PITCH].I;
    coef[PID_PITCH].Kd = PITCH_D_TERM_SCALE * pidProfile->pid[PID_PITCH].D;
    coef[PID_PITCH].Kf = PITCH_F_TERM_SCALE * pidProfile->pid[PID_PITCH].F;
    coef[PID_PITCH].Kb = PITCH_B_TERM_SCALE * pidProfile->pid[PID_PITCH].B;
    coef[PID_PITCH].Ko = PITCH_I_TERM_SCALE * pidProfile->pid[PID_PITCH].O;

    // Yaw axis (no offset term)
    coef[PID_YAW].Kp = YAW_P_TERM_SCALE * pidProfile->pid[PID_YAW].P;
    coef[PID_YAW].Ki = YAW_I_TERM_SCALE * pidProfile->pid[PID_YAW].I;
    coef[PID_YAW].Kd = YAW_D_TERM_SCALE * pidProfile->pid[PID_YAW].D;
    coef[PID_YAW].Kf = YAW_F_TERM_SCALE * pidProfile->pid[PID_YAW].F;
    coef[PID_YAW].Kb = YAW_B_TERM_SCALE * pidProfile->pid[PID_YAW].B;
    coef[PID_YAW].Ko = 0;
    coef[PID_YAW].Kc = 0;

    // Adjust for PID Mode4
    if (pidMode == 4) {
        coef[PID_ROLL].Ki = coef[PID_PITCH].Ki = fminf(coef[PID_ROLL].Ki, coef[PID_PITCH].Ki);
        coef[PID_ROLL].Ko = coef[PID_PITCH].Ko = fminf(coef[PID_ROLL].Ko, coef[PID_PITCH].Ko);
        coef[PID_ROLL].Kf = coef[PID_PITCH].Kf = fminf(coef[PID_ROLL].Kf, coef[PID_PITCH].Kf);

        coef[PID_PITCH].Kb *= 10;
        coef[PID_ROLL].Kd /= 5;
        coef[PID_ROLL].Kb /= 5;
    }

    // Bleed conversion for pitch
    if (pidProfile->pid[PID_PITCH].O > 0 && pidProfile->pid[PID_PITCH].I > 0)
      coef[PID_PITCH].Kc = coef[PID_PITCH].Ko / coef[PID_PITCH].Ki;
    else
      coef[PID_PITCH].Kc = 0;

    // Bleed conversion for roll
    if (pidProfile->pid[PID_ROLL].O > 0 && pidProfile->pid[PID_ROLL].I > 0)
      coef[PID_ROLL].Kc = coef[PID_ROLL].Ko / coef[PID_ROLL].Ki;
    else
      coef[PID_ROLL].Kc = 0;

    // Accumulated error limit
    for (int i = 0; i < XYZ_AXIS_COUNT; i++)
        gains->errorLimit[i] = pidProfile->error_limit[i];
    for (int i = 0; i < XY_AXIS_COUNT; i++)
        gains->offsetLimit[i] = pidProfile->offset_limit[i];

    // Tail/yaw PID parameters
    gains->yawCWStopGain = pidProfile->yaw_cw_stop_gain / 100.0f;
    gains->yawCCWStopGain = pidProfile->yaw_ccw_stop_gain / 100.0f;
    gains->yawCWStopGainI = gains->yawCWStopGain;
    gains->yawCCWStopGainI = gains->yawCCWStopGain;

    // Master gains scale the feedback terms only: P and D directly, I and O
    // through their integration rate, so trim already held in I and O does not
    // jump when the gain is changed in flight. F, B and the precomps are
    // feedforward and stay as set. Roll and pitch share one gain, as the
    // accumulated cyclic error is rotated between them during pirouettes and
    // must stay in common units.
    gains->masterGain[PID_ROLL] = gains->masterGain[PID_PITCH] =
        constrain(pidProfile->cyclic_master_gain, MASTER_GAIN_MIN, MASTER_GAIN_MAX) / 100.0f;
    gains->masterGain[PID_YAW] =
        constrain(pidProfile->yaw_master_gain, MASTER_GAIN_MIN, MASTER_GAIN_MAX) / 100.0f;

    // Tail/yaw precomp
    gains->yawCollectiveFFGain = pidProfile->yaw_collective_ff_gain / 100.0f;
    gains->yawCyclicFFGain = pidProfile->yaw_cyclic_ff_gain / 100.0f;
    gains->yawInertiaGain = pidProfile->yaw_inertia_precomp_gain / 200.0f;

    // Pitch precomp
    gains->pitchCollectiveFFGain = pidProfile->pitch_collective_ff_gain / 500.0f;

    // Cross-coupling compensation
    gains->cyclicCrossCouplingGain[FD_PITCH] = pidProfile->cyclic_cross_coupling_gain * mixerRotationSign() * -CROSS_COUPLING_SCALE;
    gains->cyclicCrossCouplingGain[FD_ROLL]  = gains->cyclicCrossCouplingGain[FD_PITCH] * pidProfile->cyclic_cross_coupling_ratio / -100.0f;
}

static void pidGetGains(pidGains_t *gains)
{
    for (int i = 0; i < PID_AXIS_COUNT; i++) {
        gains->coef[i] = pid.coef[i];
        gains->masterGain[i] = pid.masterGain[i];
        gains->errorLimit[i] = pid.errorLimit[i];
    }
    for (int i = 0; i < XY_AXIS_COUNT; i++) {
        gains->offsetLimit[i] = pid.offsetLimit[i];
        gains->cyclicCrossCouplingGain[i] = pid.cyclicCrossCouplingGain[i];
    }

    gains->yawCWStopGain = pid.yawCWStopGain;
    gains->yawCCWStopGain = pid.yawCCWStopGain;
    gains->yawCWStopGainI = pid.yawCWStopGainI;
    gains->yawCCWStopGainI = pid.yawCCWStopGainI;

    gains->yawCollectiveFFGain = pid.precomp.yawCollectiveFFGain;
    gains->yawCyclicFFGain = pid.precomp.yawCyclicFFGain;
    gains->yawInertiaGain = pid.precomp.yawInertiaGain;
    gains->pitchCollectiveFFGain = pid.precomp.pitchCollectiveFFGain;
}

static void pidSetGains(const pidGains_t *gains)
{
    for (int i = 0; i < PID_AXIS_COUNT; i++) {
        pid.coef[i] = gains->coef[i];
        pid.masterGain[i] = gains->masterGain[i];
        pid.errorLimit[i] = gains->errorLimit[i];
    }
    for (int i = 0; i < XY_AXIS_COUNT; i++) {
        pid.offsetLimit[i] = gains->offsetLimit[i];
        pid.cyclicCrossCouplingGain[i] = gains->cyclicCrossCouplingGain[i];
    }

    pid.yawCWStopGain = gains->yawCWStopGain;
    pid.yawCCWStopGain = gains->yawCCWStopGain;
    pid.yawCWStopGainI = gains->yawCWStopGainI;
    pid.yawCCWStopGainI = gains->yawCCWStopGainI;

    pid.precomp.yawCollectiveFFGain = gains->yawCollectiveFFGain;
    pid.precomp.yawCyclicFFGain = gains->yawCyclicFFGain;
    pid.precomp.yawInertiaGain = gains->yawInertiaGain;
    pid.precomp.pitchCollectiveFFGain = gains->pitchCollectiveFFGain;
}

static void pidBlendMix(pidGains_t *gains)
{
    // Copy first: a restart mixes into blend.start itself
    const pidGains_t from = blend.start;
    const pidGains_t *to = &blend.target;
    const float ratio = blend.ratio;

    const float *start = (const float *)&from;
    const float *target = (const float *)to;
    float *mixed = (float *)gains;

    for (unsigned i = 0; i < sizeof(pidGains_t) / sizeof(float); i++)
        mixed[i] = start[i] + (target[i] - start[i]) * ratio;

    // The feedback terms act as K * masterGain. Mixing both factors on their
    // own makes the product bulge past both profiles when they move in
    // opposite directions, so mix the product and divide out the mixed
    // master gain (>= MASTER_GAIN_MIN, never zero). F and B are not scaled
    // by the master gain and stay mixed as above.
    for (int axis = 0; axis < PID_AXIS_COUNT; axis++) {
        const pidAxisCoef_t *s = &from.coef[axis];
        const pidAxisCoef_t *t = &to->coef[axis];
        const float ms = from.masterGain[axis];
        const float mt = to->masterGain[axis];
        const float mm = gains->masterGain[axis];
        pidAxisCoef_t *coef = &gains->coef[axis];

        coef->Kp = (s->Kp * ms + (t->Kp * mt - s->Kp * ms) * ratio) / mm;
        coef->Ki = (s->Ki * ms + (t->Ki * mt - s->Ki * ms) * ratio) / mm;
        coef->Kd = (s->Kd * ms + (t->Kd * mt - s->Kd * ms) * ratio) / mm;
        coef->Ko = (s->Ko * ms + (t->Ko * mt - s->Ko * ms) * ratio) / mm;
    }

    // Yaw P and I act as K * masterGain * stop gain, with a stop gain for
    // each direction. Mix that whole product per term and direction and
    // derive the stop gains from it, so neither bulges past both profiles.
    // P and I get their own stop gains for this, as one shared pair can't
    // keep both products in range. Without a gain on either end the stop
    // gain has no effect and stays mixed as above.
    {
        const float ms = from.masterGain[PID_YAW];
        const float mt = to->masterGain[PID_YAW];
        const float ps = from.coef[PID_YAW].Kp * ms;
        const float pt = to->coef[PID_YAW].Kp * mt;
        const float pm = ps + (pt - ps) * ratio;
        const float is = from.coef[PID_YAW].Ki * ms;
        const float it = to->coef[PID_YAW].Ki * mt;
        const float im = is + (it - is) * ratio;

        if (pm > 0) {
            gains->yawCWStopGain = (ps * from.yawCWStopGain +
                (pt * to->yawCWStopGain - ps * from.yawCWStopGain) * ratio) / pm;
            gains->yawCCWStopGain = (ps * from.yawCCWStopGain +
                (pt * to->yawCCWStopGain - ps * from.yawCCWStopGain) * ratio) / pm;
        }
        if (im > 0) {
            gains->yawCWStopGainI = (is * from.yawCWStopGainI +
                (it * to->yawCWStopGainI - is * from.yawCWStopGainI) * ratio) / im;
            gains->yawCCWStopGainI = (is * from.yawCCWStopGainI +
                (it * to->yawCCWStopGainI - is * from.yawCCWStopGainI) * ratio) / im;
        }
    }

    // The bleed conversion is a ratio, not a gain: derive it from the mixed gains
    for (int axis = PID_ROLL; axis <= PID_PITCH; axis++) {
        pidAxisCoef_t *coef = &gains->coef[axis];
        coef->Kc = (coef->Ko > 0 && coef->Ki > 0) ? coef->Ko / coef->Ki : 0;
    }
}

static void pidBlendApply(void)
{
    pidGains_t gains;
    pidBlendMix(&gains);
    pidSetGains(&gains);
}

static void pidBlendRestart(void)
{
    // The target changed mid-blend: blend again from the gains in use now,
    // so the change fades in as well instead of jumping by ratio * change.
    // (Mixed from the blend state, as an adjustment may already have
    // written the new value to the live gains.)
    pidBlendMix(&blend.start);
    blend.ratio = 0;
    blend.anchored = false;
}

static void pidBlendRetargetTo(const pidGains_t *gains)
{
    if (memcmp(gains, &blend.target, sizeof(pidGains_t)) != 0) {
        pidBlendRestart();
        blend.target = *gains;
    }
    pidBlendApply();
}

static void pidBlendFinish(void)
{
    if (blend.active) {
        blend.active = false;
        blend.ratio = 1;
        pidSetGains(&blend.target);
    }
}

static void pidBlendCancel(void)
{
    blend.active = false;
    blend.ratio = 1;
}

static void pidBlendUpdate(void)
{
    const bool tracking = blend.active && isGovernorTrackingHeadSpeed();
    const float headSpeed = getGovernorHeadSpeed();
    const float targetHeadSpeed = getGovernorRequestedHeadSpeed();

    if (blend.active) {
        if (!ARMING_FLAG(ARMED)) {
            pidBlendFinish();
        }
        else {
            // Never slower than the slowest allowed blend
            float ratio = blend.ratio + pid.dT / PID_BLEND_MAX_TIME;
            bool followHeadSpeed = false;

            if (tracking) {
                // (Re)start measuring from here, so losing and regaining the
                // headspeed signal never makes the gains jump
                if (!blend.anchored) {
                    blend.anchored = true;
                    blend.anchorRatio = blend.ratio;
                    blend.anchorHeadSpeed = headSpeed;
                }

                const float change = targetHeadSpeed - blend.anchorHeadSpeed;
                const float minChange = PID_BLEND_MIN_HS_CHANGE * fmaxf(targetHeadSpeed, blend.anchorHeadSpeed);

                if (minChange > 0 && fabsf(change) > minChange) {
                    // Progress in 1/headspeed², from the anchor to the target
                    const float anchorSq = sq(blend.anchorHeadSpeed);
                    const float progress = (anchorSq / sq(fmaxf(headSpeed, 1.0f)) - 1) /
                                           (anchorSq / sq(targetHeadSpeed) - 1);
                    ratio = fmaxf(ratio, blend.anchorRatio + (1 - blend.anchorRatio) * progress);
                    followHeadSpeed = true;
                }
            }
            else {
                blend.anchored = false;
            }

            // No usable headspeed: blend over time
            if (!followHeadSpeed) {
                ratio = fmaxf(ratio, blend.ratio + pid.dT * blend.timeRate);
            }

            // Never faster than the fastest allowed blend
            ratio = fminf(ratio, blend.ratio + pid.dT / PID_BLEND_MIN_TIME);

            if (ratio >= 1) {
                pidBlendFinish();
            }
            else if (ratio > blend.ratio) {
                blend.ratio = ratio;
                pidBlendApply();
            }
        }
    }

    DEBUG(PROFILE_BLEND, 0, lrintf(pidBlendRatio() * 1000));
    DEBUG(PROFILE_BLEND, 1, blend.active ? (tracking ? 2 : 1) : 0);
    DEBUG(PROFILE_BLEND, 2, lrintf(headSpeed));
    DEBUG(PROFILE_BLEND, 3, lrintf(targetHeadSpeed));
    DEBUG(PROFILE_BLEND, 4, lrintf(pid.coef[PID_YAW].Kp / YAW_P_TERM_SCALE));
    DEBUG(PROFILE_BLEND, 5, lrintf(pid.coef[PID_YAW].Kf / YAW_F_TERM_SCALE));
    DEBUG(PROFILE_BLEND, 6, lrintf(pid.coef[PID_PITCH].Kp / PITCH_P_TERM_SCALE));
    DEBUG(PROFILE_BLEND, 7, lrintf(pid.coef[PID_ROLL].Kp / ROLL_P_TERM_SCALE));
}

bool pidBlendActive(void)
{
    return blend.active;
}

float pidBlendRatio(void)
{
    return blend.active ? blend.ratio : 1.0f;
}

void pidBlendRetarget(void)
{
    // An in-flight adjustment changed the active profile: blend towards it
    if (blend.active) {
        pidGains_t gains;
        pidCalcGains(currentPidProfile, pid.pidMode, &gains);
        pidBlendRetargetTo(&gains);
    }
}


void INIT_CODE pidLoadProfile(const pidProfile_t *pidProfile)
{
    // PID not initialised yet
    if (pid.dT == 0)
      return;

    // Both ends of a blend must use the same PID mode
    if (blend.active && pidProfile->pid_mode != blend.pidMode)
        pidBlendCancel();

    // PID algorithm
    pid.pidMode = pidProfile->pid_mode;

    // Gains, limits and precomp gains
    pidGains_t gains;
    pidCalcGains(pidProfile, pid.pidMode, &gains);

    if (blend.active) {
        pidBlendRetargetTo(&gains);
    }
    else {
        pidSetGains(&gains);
    }

    // Exponential error decay rates
    pid.errorDecayRateGround = (pidProfile->error_decay_time_ground) ? (10.0f / pidProfile->error_decay_time_ground) : 0;
    pid.errorDecayRateCyclic = (pidProfile->error_decay_time_cyclic) ? (10.0f / pidProfile->error_decay_time_cyclic) : 0;
    pid.errorDecayGainCyclic = (pidProfile->error_decay_gain_cyclic) ? (pidProfile->error_decay_gain_cyclic / 50.0f) : 0;
    pid.errorDecayRateYaw    = (pidProfile->error_decay_time_yaw)    ? (10.0f / pidProfile->error_decay_time_yaw) : 0;

    // Max decay speeds in degs/s (linear decay)
    pid.errorDecayLimitCyclic = (pidProfile->error_decay_limit_cyclic) ? pidProfile->error_decay_limit_cyclic : 3600;
    pid.errorDecayLimitYaw    = (pidProfile->error_decay_limit_yaw)    ? pidProfile->error_decay_limit_yaw : 3600;

    // If in rate-mode (I-gain == 0), decay remaining I-term
    if (pidProfile->pid[PID_YAW].I == 0) {
      pid.errorDecayRateYaw = fmaxf(PID_YAW_RATE_MODE_DECAY, pid.errorDecayRateYaw);
    }

    // Filters
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        filterUpdate(&pid.gyrorFilter[i], pidProfile->gyro_cutoff[i], pid.freq);
        difFilterUpdate(&pid.dtermFilter[i], pidProfile->dterm_cutoff[i], pid.freq);
        difFilterUpdate(&pid.btermFilter[i], pidProfile->bterm_cutoff[i], pid.freq);
    }

    // Error relax
    pid.itermRelaxType = pidProfile->iterm_relax_type;
    if (pid.itermRelaxType) {
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            uint8_t freq = constrain(pidProfile->iterm_relax_cutoff[i], 1, 100);
            pt1FilterUpdate(&pid.relaxFilter[i], freq, pid.freq);
            pid.itermRelaxLevel[i] = constrain(pidProfile->iterm_relax_level[i], 10, 250);
        }
    }

    // Collective/cyclic deflection lowpass filters
    filterUpdate(&pid.precomp.yawPrecompFilter,
      pidProfile->yaw_precomp_cutoff * (pid.pidMode == 4 ? 0.1f : 1.0f),
      pid.freq);

    // RPM change filter
    difFilterUpdate(&pid.precomp.yawInertiaFilter, pidProfile->yaw_inertia_precomp_cutoff / 10.0f, pid.freq);

    // Cross-coupling filters
    firstOrderHPFUpdate(&pid.crossCouplingFilter[FD_PITCH], pidProfile->cyclic_cross_coupling_cutoff / 10.0f, pid.freq);
    firstOrderHPFUpdate(&pid.crossCouplingFilter[FD_ROLL], pidProfile->cyclic_cross_coupling_cutoff / 10.0f, pid.freq);

    // Offset flood
    pid.offsetFloodRelaxLevel = 1.0f / constrain(pidProfile->offset_flood_relax_level, 10, 250);
    const uint8_t offset_flood_relax_freq = constrain(pidProfile->offset_flood_relax_cutoff, 1, 100);
    pt1FilterUpdate(&pid.offsetFloodRelaxFilter, offset_flood_relax_freq, pid.freq);

    // Initialise sub-profiles
    governorInitProfile(pidProfile);
#ifdef USE_ACC
    levelingInit(pidProfile);
#endif
#ifdef USE_ACRO_TRAINER
    acroTrainerInit(pidProfile);
#endif
    rescueInitProfile(pidProfile);
}

void INIT_CODE pidChangeProfile(const pidProfile_t *pidProfile)
{
    // Load the whole profile at once, without blending
    pidBlendCancel();
    pidLoadProfile(pidProfile);
    //pidResetAxisErrors();
}

void pidSwitchProfile(const pidProfile_t *pidProfile)
{
    // Blend only in flight, with the PID loop running and the same PID mode
    const bool useBlend = governorConfig()->gov_profile_blend &&
                          ARMING_FLAG(ARMED) &&
                          pid.dT > 0 &&
                          pidProfile->pid_mode == pid.pidMode;

    if (useBlend) {
        // Start from the gains in use now, which may be a blend in progress
        pidGetGains(&blend.start);

        const float blendTime = constrain(governorConfig()->gov_profile_blend_time, 2, 100) / 10.0f;

        blend.active = true;
        blend.pidMode = pid.pidMode;
        blend.ratio = 0;
        blend.anchored = false;
        blend.timeRate = 1.0f / blendTime;

        pidLoadProfile(pidProfile);
    }
    else {
        pidChangeProfile(pidProfile);
    }
}

void INIT_CODE pidInit(const pidProfile_t *pidProfile)
{
    pidReset();
    pidSetLooptime(gyro.targetLooptime);
    pidInitFilters(pidProfile);
    pidChangeProfile(pidProfile);
}

// Returns false, with nothing copied, for an index out of range or a copy onto itself
bool INIT_CODE pidCopyProfile(uint8_t dstPidProfileIndex, uint8_t srcPidProfileIndex)
{
    if (dstPidProfileIndex < PID_PROFILE_COUNT && srcPidProfileIndex < PID_PROFILE_COUNT &&
        dstPidProfileIndex != srcPidProfileIndex) {
        memcpy(pidProfilesMutable(dstPidProfileIndex), pidProfilesMutable(srcPidProfileIndex), sizeof(pidProfile_t));
        return true;
    }

    return false;
}


/*
 * 2D Rotation matrix
 *
 *        | cos(r)   -sin(r) |
 *    R = |                  |
 *        | sin(r)    cos(r) |
 *
 *
 *               x³    x⁵    x⁷    x⁹
 * sin(x) = x - ――― + ――― - ――― + ――― - …
 *               3!    5!    7!    9!
 *
 *
 *               x²    x⁴    x⁶    x⁸
 * cos(x) = 1 - ――― + ――― - ――― + ――― - …
 *               2!    4!    6!    8!
 *
 *
 * For very small values of x, sin(x) ~= x and cos(x) ~= 1.
 *
 * In this use case, using two or three terms gives nearly 24bits of
 * resolution, which is what can be stored in a float.
 */

static inline void rotateAxisError(void)
{
      const float r = gyro.gyroADCf[Z] * RAD * pid.dT;

      const float t = r * r / 2;
      const float C = t * (1 - t / 6);
      const float S = r * (1 - t / 3);

      const float x = pid.data[PID_ROLL].axisError;
      const float y = pid.data[PID_PITCH].axisError;

      pid.data[PID_ROLL].axisError  -= x * C - y * S;
      pid.data[PID_PITCH].axisError -= y * C + x * S;

      const float fx = pid.data[PID_ROLL].axisOffset;
      const float fy = pid.data[PID_PITCH].axisOffset;

      pid.data[PID_ROLL].axisOffset  -= fx * C - fy * S;
      pid.data[PID_PITCH].axisOffset -= fy * C + fx * S;
}


static float applyItermRelax(int axis, float itermError, float gyroRate, float setpoint)
{
    if ((pid.itermRelaxType == ITERM_RELAX_RPY) ||
        (pid.itermRelaxType == ITERM_RELAX_RP && axis == PID_ROLL) ||
        (pid.itermRelaxType == ITERM_RELAX_RP && axis == PID_PITCH))
    {
        const float setpointLpf = pt1FilterApply(&pid.relaxFilter[axis], setpoint);
        const float setpointHpf = setpoint - setpointLpf;

        const float itermRelaxFactor = MAX(0, 1.0f - fabsf(setpointHpf) / pid.itermRelaxLevel[axis]);

        itermError *= itermRelaxFactor;

        DEBUG_AXIS(ITERM_RELAX, axis, 0, setpoint * 1000);
        DEBUG_AXIS(ITERM_RELAX, axis, 1, gyroRate * 1000);
        DEBUG_AXIS(ITERM_RELAX, axis, 2, setpointLpf * 1000);
        DEBUG_AXIS(ITERM_RELAX, axis, 3, setpointHpf * 1000);
        DEBUG_AXIS(ITERM_RELAX, axis, 4, itermRelaxFactor * 1000);
        DEBUG_AXIS(ITERM_RELAX, axis, 5, itermError * 1000);
    }

    return itermError;
}


static float pidApplySetpoint(uint8_t axis)
{
    // Rate setpoint
    float setpoint = getSetpoint(axis);

#ifdef USE_ACC
    // Apply leveling modes
    if (FLIGHT_MODE(ANGLE_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE)) {
        setpoint = angleModeApply(axis, setpoint);
    }
    else if (FLIGHT_MODE(HORIZON_MODE)) {
        setpoint = horizonModeApply(axis, setpoint);
    }
#ifdef USE_ACRO_TRAINER
    else if (FLIGHT_MODE(TRAINER_MODE)) {
        setpoint = acroTrainerApply(axis, setpoint);
    }
#endif
    // Apply rescue
    setpoint = rescueApply(axis, setpoint);
#endif

    // Save setpoint
    pid.data[axis].setPoint = setpoint;

    return setpoint;
}

static float pidApplyGyroRate(uint8_t axis)
{
    // Get gyro rate
    float gyroRate = gyro.gyroADCf[axis];

    // Bandwidth limiter
    gyroRate = filterApply(&pid.gyrorFilter[axis], gyroRate);

    // Save current rate
    pid.data[axis].gyroRate = gyroRate;

    return gyroRate;
}

static void pidApplyCollective(void)
{
    float collective = getSetpoint(FD_COLL);

    // Apply rescue (override)
    collective = rescueApply(FD_COLL, collective);

    pid.collective = collective / 1000;
}

static inline float dragCoef(float x)
{
  /**
   * Alternatives
   *   - 7th order approx: (x^7 + 3x^2 + x) / 5
   *   - 5th order approx: (x^5 + 3x^2 + x) / 5
   *   - 2nd order approx: x^2
   *   - 1st order approx: x
   *
   * The 7th order is closest to simulation results, but would cause excessive
   * yaw deflection at high collective angles (>14deg).
   *
   * The second order approx is accurate up to 12deg, and doesn't cause issues
   * with excessive yaw or saturation.
   */
  return x * x;
}

static void pidApplyPrecomp(void)
{
    // Yaw precompensation direction and ratio
    const float masterGain = mixerRotationSign() * getSpoolUpRatio();

    // Get actual control deflections (from previous cycle)
    const float collectiveDeflection = getCollectiveDeflection();
    const float cyclicDeflection = getCyclicDeflection();


  //// Main rotor intertia precomp

    // Normalised effective rotor speed
    //const float rotorSpeed = getHeadSpeedf() / 3000;
    const float rotorSpeed = (getHeadSpeedf() + mixerRotationSign() * pidGetSetpoint(FD_YAW) / 6) / 3000;

    // Rotorspeed derivative
    const float speedFiltered = filterApply(&pid.precomp.headspeedFilter, rotorSpeed);
    const float speedChange = difFilterApply(&pid.precomp.yawInertiaFilter, speedFiltered);

    // Momentum change precomp
    const float torquePrecomp = speedChange * pid.precomp.yawInertiaGain;


  //// Collective-to-Yaw Precomp

    // Equivalent Average main rotor deflection
    const float mainDeflection =
      fabsf(collectiveDeflection) * pid.precomp.yawCollectiveFFGain +
      fabsf(cyclicDeflection) * pid.precomp.yawCyclicFFGain;

    // Drag estimate
    const float mainDrag = dragCoef(mainDeflection);

    // Apply filter
    const float mainPrecomp = filterApply(&pid.precomp.yawPrecompFilter, mainDrag);

    // Total precomp with direction
    const float totalPrecomp = (mainPrecomp + torquePrecomp) * masterGain;

    // Inertia part of the yaw output, kept out of TTA (it reacts to the headspeed change TTA makes)
    pid.precomp.yawInertiaPrecomp = torquePrecomp * masterGain;

    // Add to YAW feedforward
    pid.data[FD_YAW].F += totalPrecomp;
    pid.data[FD_YAW].pidSum += totalPrecomp;

    DEBUG(YAW_PRECOMP, 0, totalPrecomp * 1000);
    DEBUG(YAW_PRECOMP, 1, mainPrecomp * 1000);
    DEBUG(YAW_PRECOMP, 2, mainDeflection * 1000);
    DEBUG(YAW_PRECOMP, 3, collectiveDeflection * 1000);
    DEBUG(YAW_PRECOMP, 4, cyclicDeflection * 1000);
    DEBUG(YAW_PRECOMP, 6, speedChange * 1000);
    DEBUG(YAW_PRECOMP, 7, torquePrecomp * 1000);


  //// Collective-to-Pitch precomp

    // Collective component
    const float pitchPrecomp = collectiveDeflection * pid.precomp.pitchCollectiveFFGain;

    // Add to PITCH feedforward
    pid.data[FD_PITCH].F += pitchPrecomp;
    pid.data[FD_PITCH].pidSum += pitchPrecomp;

    DEBUG(PITCH_PRECOMP, 0, collectiveDeflection * 1000);
    DEBUG(PITCH_PRECOMP, 1, pitchPrecomp * 1000);
}

static void pidApplyCyclicCrossCoupling(void)
{
    // Cross-coupling filters
    const float pitchDeriv = firstOrderFilterApply(&pid.crossCouplingFilter[FD_PITCH], pid.data[FD_PITCH].setPoint);
    const float rollDeriv  = firstOrderFilterApply(&pid.crossCouplingFilter[FD_ROLL], pid.data[FD_ROLL].setPoint);
    const float pitchComp  = rollDeriv * pid.cyclicCrossCouplingGain[FD_ROLL];
    const float rollComp   = pitchDeriv * pid.cyclicCrossCouplingGain[FD_PITCH];

    // Add de-coupling terms
    pid.data[FD_ROLL].pidSum += rollComp;
    pid.data[FD_PITCH].pidSum += pitchComp;

    DEBUG(CROSS_COUPLING, 0, rollDeriv);
    DEBUG(CROSS_COUPLING, 1, pitchDeriv);
    DEBUG(CROSS_COUPLING, 2, rollComp * 1000);
    DEBUG(CROSS_COUPLING, 3, pitchComp * 1000);
}

static float pidTableLookup(float x, const uint8_t * table, int points)
{
    /* Number of bins */
    const int bins = points - 1;

    /* Map x in range 0..1 to piecewise linear table of size count */
    const int index = constrain(x * bins, 0, bins - 1);

    const int a = table[index + 0];
    const int b = table[index + 1];

    const float dy = b - a;
    const float dx = x * bins - index;
    const float y = a + dx * dy;

    return fmaxf(y, 0);
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** MODE 0 - PASSTHROUGH
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void pidApplyMode0(uint8_t axis)
{
    // Rate setpoint
    float setpoint = pidApplySetpoint(axis);

  //// Unused term
    pid.data[axis].P = 0;
    pid.data[axis].I = 0;
    pid.data[axis].D = 0;

  //// F-term

    // Calculate feedforward component
    pid.data[axis].F = pid.coef[axis].Kf * setpoint;

  //// PID Sum

    // Calculate PID sum
    pid.data[axis].pidSum = pid.data[axis].F;
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** MODE 3 - Current default PID mode
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void pidApplyOffsetBleedMode3(void)
{
    // Actual collective
    const float collective = getCollectiveDeflection();

    // Offset vector
    const float Bx = pid.data[PID_PITCH].axisOffset;
    const float By = pid.data[PID_ROLL ].axisOffset;

    // Cyclic vector
    const float Ax = pid.data[PID_PITCH].setPoint;
    const float Ay = pid.data[PID_ROLL].setPoint;

    // Cyclic norm²
    const float A2 = Ax * Ax + Ay * Ay;

    // Curve lookup input
    const float Cx = sqrtf(A2) / 300.0f;

    // Projection dot-product (>1 for stability)
    const float Dp = (A2 > 1) ? (Ax * Bx + Ay * By) / A2 : 0;

    // Projection components
    const float Px = Ax * Dp;
    const float Py = Ay * Dp;

    // Bleed variables
    float bleedRate = pidTableLookup(Cx, offset_bleed_rate_curve, PID_LOOKUP_CURVE_POINTS) * 0.04f;
    float bleedLimit = pidTableLookup(Cx, offset_bleed_limit_curve, PID_LOOKUP_CURVE_POINTS);

    // Offset bleed amount
    float bleedP = limitf(Px * bleedRate, bleedLimit) * pid.dT;
    float bleedR = limitf(Py * bleedRate, bleedLimit) * pid.dT;

    // Bleed from axisOffset to axisError
    pid.data[PID_PITCH].axisOffset -= bleedP;
    pid.data[PID_ROLL].axisOffset  -= bleedR;
    pid.data[PID_PITCH].axisError  += bleedP * pid.coef[PID_PITCH].Kc * collective;
    pid.data[PID_ROLL].axisError   += bleedR * pid.coef[PID_ROLL].Kc * collective;

    DEBUG(HS_BLEED, 0, pid.data[PID_PITCH].axisOffset * 10);
    DEBUG(HS_BLEED, 1, pid.data[PID_ROLL].axisOffset * 10);
    DEBUG(HS_BLEED, 2, pid.data[PID_PITCH].axisError * 10);
    DEBUG(HS_BLEED, 3, pid.data[PID_ROLL].axisError * 10);
    DEBUG(HS_BLEED, 4, bleedRate * 1000);
    DEBUG(HS_BLEED, 5, bleedLimit * 1000);
    DEBUG(HS_BLEED, 6, bleedP * 1e6);
    DEBUG(HS_BLEED, 7, bleedR * 1e6);
}

static void pidApplyOffsetFloodMode3(void)
{
    // Calculate `offsetFloodRelaxFactor`
    const float collective = getCollectiveDeflection();
    const float collectiveLpf = pt1FilterApply(&pid.offsetFloodRelaxFilter, collective);
    const float collectiveHpf = collective - collectiveLpf;
    const float offsetFloodRelaxFactor = fmaxf(0, 1.0f - fabsf(collectiveHpf) * pid.offsetFloodRelaxLevel);

    // Prepare curve lookup. Curve points are stored in 0..15° range.
    const float curve = fabsf(collective) * 0.8f;

    // Apply on ROLL and PITCH
    for (uint8_t axis = PID_ROLL; axis <= PID_PITCH; axis++)
    {
        // The algorithm only makes sense if Kc <> 0
        if (pid.coef[axis].Kc == 0)
            continue;

        const float axisError = pid.data[axis].axisError;
        const float axisOffset = pid.data[axis].axisOffset;

        // 0. calculate bleed rate
        float bleedRate = pidTableLookup(curve, offset_flood_curve, PID_LOOKUP_CURVE_POINTS) * 0.08f;
        bleedRate = copysignf(bleedRate, axisError) * offsetFloodRelaxFactor;

        // 1. offsetDelta = value to be added to axisOffset
        float offsetDelta = bleedRate * pid.dT;

        // 1. Determine sign of offsetDelta
        // offsetDelta is positive if bleedRate>0 && collective>0 || bleedRate<0
        // && collective<0
        offsetDelta = copysignf(offsetDelta, bleedRate * collective);

        // 1. Check offsetLimit
        offsetDelta = limitf(axisOffset + offsetDelta, pid.offsetLimit[axis]) - axisOffset;

        // 2. calculate equivalent output delta and errorDelta
        // errorDelta = value to be substract from axisError.
        float errorDelta = offsetDelta * collective * pid.coef[axis].Kc;

        // 2. Check axisError limit
        // Note: axisError and errorDelta have same sign
        // collective == 0 -> errorDelta == 0 and we will not enter (safe)
        if (fabsf(axisError) - fabsf(errorDelta) < 0) {
            // We need to re-calculate outputDelta and offsetDelta:
            errorDelta = axisError;
            offsetDelta = errorDelta / (collective * pid.coef[axis].Kc);
        }

        // 3. Update axisError and axisOffset
        pid.data[axis].axisError -= errorDelta;
        pid.data[axis].axisOffset += offsetDelta;
    }
}


static void pidApplyCyclicMode3(uint8_t axis)
{
    // Rate setpoint
    const float setpoint = pidApplySetpoint(axis);

    // Get gyro rate
    const float gyroRate = pidApplyGyroRate(axis);

    // Calculate error rate
    const float errorRate = setpoint - gyroRate;


  //// P-term

    // Calculate P-component
    pid.data[axis].P = pid.coef[axis].Kp * pid.masterGain[axis] * errorRate;


  //// D-term (gyro only)

    // Calculate D-term with bandwidth limit
    const float dTerm = difFilterApply(&pid.dtermFilter[axis], -gyroRate);

    // Calculate D-component
    pid.data[axis].D = pid.coef[axis].Kd * pid.masterGain[axis] * dTerm;


  //// I-term

    // Apply error relax
    const float itermErrorRate = applyItermRelax(axis, errorRate, gyroRate, setpoint);

    // Saturation
    const bool saturation = (pidAxisSaturated(axis) && pid.data[axis].axisError * itermErrorRate > 0);

    // I-term change
    const float itermDelta = saturation ? 0 : itermErrorRate * pid.dT * pid.masterGain[axis];

    // Calculate I-component
    pid.data[axis].axisError = limitf(pid.data[axis].axisError + itermDelta, pid.errorLimit[axis]);
    pid.data[axis].I = pid.coef[axis].Ki * pid.data[axis].axisError;

    // Get actual collective from the mixer
    const float collective = getCollectiveDeflection();

    // Convert 0..15° => 0..1
    const float curve = fabsf(collective) * 0.8f;

    // Apply error decay
    float errorDecayRate, errorDecayLimit;

    if (isAirborne() || pid.errorDecayRateGround == 0) {
      errorDecayRate  = pid.errorDecayRateCyclic * pidTableLookup(curve, error_decay_rate_curve, PID_LOOKUP_CURVE_POINTS) * 0.08f;
      errorDecayLimit = pid.errorDecayLimitCyclic * pidTableLookup(curve, error_decay_limit_curve, PID_LOOKUP_CURVE_POINTS) * 0.08f;
    }
    else {
      errorDecayRate  = pid.errorDecayRateGround;
      errorDecayLimit = 3600;
    }

    const float errorDecayBoost = 1.0f + fabsf(setpoint) * pid.errorDecayGainCyclic;
    const float errorDecay = limitf(pid.data[axis].axisError * errorDecayRate * errorDecayBoost, errorDecayLimit);

    pid.data[axis].axisError -= errorDecay * pid.dT;

    DEBUG_AXIS(ERROR_DECAY, axis, 0, errorDecayRate * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 1, errorDecayLimit);
    DEBUG_AXIS(ERROR_DECAY, axis, 2, errorDecay * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 3, pid.data[axis].axisError * 10);


  //// Offset term

    // Offset saturation
    const bool offSaturation = (pidAxisSaturated(axis) && pid.data[axis].axisOffset * itermErrorRate * collective > 0);

    // Offset change modulated by collective
    const float offMod = copysignf(pidTableLookup(curve, offset_charge_curve, PID_LOOKUP_CURVE_POINTS), collective) / 100.0f;
    const float offDelta = offSaturation ? 0 : itermErrorRate * pid.dT * offMod * pid.masterGain[axis];

    // Calculate Offset component
    pid.data[axis].axisOffset = limitf(pid.data[axis].axisOffset + offDelta, pid.offsetLimit[axis]);
    pid.data[axis].O = pid.coef[axis].Ko * pid.data[axis].axisOffset * collective;

    DEBUG_AXIS(HS_OFFSET, axis, 0, errorRate * 10);
    DEBUG_AXIS(HS_OFFSET, axis, 1, itermErrorRate * 10);
    DEBUG_AXIS(HS_OFFSET, axis, 2, offMod * 1000);
    DEBUG_AXIS(HS_OFFSET, axis, 3, offDelta * 1e6f);
    DEBUG_AXIS(HS_OFFSET, axis, 4, pid.data[axis].axisError * 10);
    DEBUG_AXIS(HS_OFFSET, axis, 5, pid.data[axis].axisOffset * 10);
    DEBUG_AXIS(HS_OFFSET, axis, 6, pid.data[axis].O * 1000);
    DEBUG_AXIS(HS_OFFSET, axis, 7, pid.data[axis].I * 1000);

    // Apply offset decay
    float offsetDecayRate, offsetDecayLimit;

    if (isAirborne() || pid.errorDecayRateGround == 0) {
      offsetDecayRate  = pidTableLookup(curve, offset_decay_rate_curve, PID_LOOKUP_CURVE_POINTS) * 0.04f;
      offsetDecayLimit = pidTableLookup(curve, offset_decay_limit_curve, PID_LOOKUP_CURVE_POINTS);
    }
    else {
      offsetDecayRate  = pid.errorDecayRateGround;
      offsetDecayLimit = 3600;
    }

    const float offsetDecay = limitf(pid.data[axis].axisOffset * offsetDecayRate, offsetDecayLimit);

    pid.data[axis].axisOffset -= offsetDecay * pid.dT;

    DEBUG_AXIS(ERROR_DECAY, axis, 4, offsetDecayRate * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 5, offsetDecayLimit);
    DEBUG_AXIS(ERROR_DECAY, axis, 6, offsetDecay * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 7, pid.data[axis].axisOffset * 10);


  //// Feedforward

    // Calculate F component
    pid.data[axis].F = pid.coef[axis].Kf * setpoint;


  //// Feedforward Boost (FF Derivative)

    // Calculate B-term with bandwidth limit
    const float bTerm = difFilterApply(&pid.btermFilter[axis], setpoint);

    // Calculate B-component
    pid.data[axis].B = pid.coef[axis].Kb * bTerm;


  //// PID Sum

    // Calculate sum of all terms
    pid.data[axis].pidSum = pid.data[axis].P + pid.data[axis].I + pid.data[axis].D +
                            pid.data[axis].F + pid.data[axis].B + pid.data[axis].O;
}


static void pidApplyYawMode3(void)
{
    const uint8_t axis = FD_YAW;

    // Rate setpoint
    const float setpoint = pidApplySetpoint(axis);

    // Get gyro rate
    const float gyroRate = pidApplyGyroRate(axis);

    // Calculate error rate
    const float errorRate = setpoint - gyroRate;

    // Select stop gain
    const float stopGain = transition(errorRate, -10, 10, pid.yawCCWStopGain, pid.yawCWStopGain);


  //// P-term

    // Calculate P-component
    pid.data[axis].P = pid.coef[axis].Kp * pid.masterGain[axis] * errorRate * stopGain;


  //// D-term

    // Calculate D-term with bandwidth limit
    const float dTerm = difFilterApply(&pid.dtermFilter[axis], -gyroRate);

    // Calculate D-component
    pid.data[axis].D = pid.coef[axis].Kd * pid.masterGain[axis] * dTerm;


  //// I-term

    // Apply error relax
    const float itermErrorRate = applyItermRelax(axis, errorRate, gyroRate, setpoint);

    // Saturation
    const bool saturation = (pidAxisSaturated(axis) && pid.data[axis].axisError * itermErrorRate > 0);

    // I-term change
    const float itermDelta = saturation ? 0 : itermErrorRate * pid.dT * pid.masterGain[axis];

    // Calculate I-component
    pid.data[axis].axisError = limitf(pid.data[axis].axisError + itermDelta, pid.errorLimit[axis]);
    pid.data[axis].I = pid.coef[axis].Ki * pid.data[axis].axisError;

    // Apply error decay
    float decayRate, decayLimit;

    if (isSpooledUp()) {
      decayRate = pid.errorDecayRateYaw;
      decayLimit = pid.errorDecayLimitYaw;
    }
    else {
      decayRate = pid.errorDecayRateGround;
      decayLimit = 3600;
    }

    const float errorDecay = limitf(pid.data[axis].axisError * decayRate, decayLimit);

    pid.data[axis].axisError -= errorDecay * pid.dT;

    DEBUG_AXIS(ERROR_DECAY, axis, 0, decayRate * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 1, decayLimit);
    DEBUG_AXIS(ERROR_DECAY, axis, 2, errorDecay * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 3, pid.data[axis].axisError * 10);


  //// Feedforward

    // Calculate F component
    pid.data[axis].F = pid.coef[axis].Kf * setpoint;


  //// Feedforward Boost (FF Derivative)

    // Calculate B-term with bandwidth limit
    const float bTerm = difFilterApply(&pid.btermFilter[axis], setpoint);

    // Calculate B-component
    pid.data[axis].B = pid.coef[axis].Kb * bTerm;


  //// PID Sum

    // Calculate sum of all terms
    pid.data[axis].pidSum = pid.data[axis].P + pid.data[axis].I + pid.data[axis].D +
                            pid.data[axis].F + pid.data[axis].B;
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **
 **
 ** MODE 4 - Test mode for new features
 **
 **   - axisError is now scaled with I-gain
 **   - I-gain for Pitch and Roll must be equal
 **
 ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

static void pidApplyOffsetBleedMode4(void)
{
    // Actual collective
    const float collective = getCollectiveDeflection();

    // Offset vector
    const float Bx = pid.data[PID_PITCH].axisOffset;
    const float By = pid.data[PID_ROLL ].axisOffset;

    // Cyclic vector
    const float Ax = pid.data[PID_PITCH].setPoint;
    const float Ay = pid.data[PID_ROLL].setPoint;

    // Cyclic norm²
    const float A2 = Ax * Ax + Ay * Ay;

    // Curve lookup input
    const float Cx = sqrtf(A2) / 300.0f;

    // Projection dot-product (>1 for stability)
    const float Dp = (A2 > 1) ? (Ax * Bx + Ay * By) / A2 : 0;

    // Projection components
    const float Px = Ax * Dp;
    const float Py = Ay * Dp;

    // Bleed variables
    float bleedRate = pidTableLookup(Cx, offset_bleed_rate_curve, PID_LOOKUP_CURVE_POINTS) * 0.04f;
    float bleedLimit = pidTableLookup(Cx, offset_bleed_limit_curve, PID_LOOKUP_CURVE_POINTS);

    // Offset bleed amount
    float bleedP = limitf(Px * bleedRate, bleedLimit) * pid.dT;
    float bleedR = limitf(Py * bleedRate, bleedLimit) * pid.dT;

    // Bleed from axisOffset to axisError
    pid.data[PID_PITCH].axisOffset -= bleedP;
    pid.data[PID_ROLL].axisOffset  -= bleedR;
    pid.data[PID_PITCH].axisError  += bleedP * collective;
    pid.data[PID_ROLL].axisError   += bleedR * collective;

    DEBUG(HS_BLEED, 0, pid.data[PID_PITCH].axisOffset * 1000);
    DEBUG(HS_BLEED, 1, pid.data[PID_ROLL].axisOffset * 1000);
    DEBUG(HS_BLEED, 2, pid.data[PID_PITCH].axisError * 1000);
    DEBUG(HS_BLEED, 3, pid.data[PID_ROLL].axisError * 1000);
    DEBUG(HS_BLEED, 4, bleedRate * 1000);
    DEBUG(HS_BLEED, 5, bleedLimit * 1000);
    DEBUG(HS_BLEED, 6, bleedP * 1e6);
    DEBUG(HS_BLEED, 7, bleedR * 1e6);
}

static void pidApplyOffsetFloodMode4(void)
{
    // Calculate `offsetFloodRelaxFactor`
    const float collective = getCollectiveDeflection();
    const float collectiveLpf = pt1FilterApply(&pid.offsetFloodRelaxFilter, collective);
    const float collectiveHpf = collective - collectiveLpf;
    const float offsetFloodRelaxFactor = fmaxf(0, 1.0f - fabsf(collectiveHpf) * pid.offsetFloodRelaxLevel);

    // Prepare curve lookup. Curve points are stored in 0..15° range.
    const float curve = fabsf(collective) * 0.8f;

    // Apply on ROLL and PITCH
    for (uint8_t axis = PID_ROLL; axis <= PID_PITCH; axis++)
    {
        const float axisError = pid.data[axis].axisError;
        const float axisOffset = pid.data[axis].axisOffset;

        // 0. calculate bleed rate
        float bleedRate = pidTableLookup(curve, offset_flood_curve, PID_LOOKUP_CURVE_POINTS) * 0.08f;
        bleedRate = copysignf(bleedRate, axisError) * offsetFloodRelaxFactor * pid.coef[axis].Ko;

        // 1. offsetDelta = value to be added to axisOffset
        float offsetDelta = bleedRate * pid.dT;

        // 1. determin sign of offsetDelta
        // offsetDelta is positive if bleedRate>0 && collective>0 || bleedRate<0
        // && collective<0
        offsetDelta = copysignf(offsetDelta, bleedRate * collective);

        // 1. Check offsetLimit
        offsetDelta = limitf(axisOffset + offsetDelta, pid.offsetLimit[axis] * pid.coef[axis].Ko) - axisOffset;

        // 2. calculate equivalent output delta and errorDelta
        // errorDelta = value to be substract from axisError.
        float errorDelta = offsetDelta * collective;

        // 2. Check axisError limit
        // Note: axisError and errorDelta have same sign
        // collective == 0 -> errorDelta == 0 and we will not enter (safe)
        if (fabsf(axisError) - fabsf(errorDelta) < 0) {
            // We need to re-calculate outputDelta and offsetDelta:
            errorDelta = axisError;
            offsetDelta = axisError / collective;
        }

        // 3. Update axisError and axisOffset
        pid.data[axis].axisError -= errorDelta;
        pid.data[axis].axisOffset += offsetDelta;
    }
}


static void pidApplyCyclicMode4(uint8_t axis)
{
    // Rate setpoint
    const float setpoint = pidApplySetpoint(axis);

    // Get gyro rate
    const float gyroRate = pidApplyGyroRate(axis);

    // Calculate error rate
    const float errorRate = setpoint - gyroRate;


  //// P-term

    // Calculate P-component
    pid.data[axis].P = pid.coef[axis].Kp * pid.masterGain[axis] * errorRate;


  //// D-term (gyro only)

    // Calculate D-term with bandwidth limit
    const float dTerm = difFilterApply(&pid.dtermFilter[axis], -gyroRate);

    // Calculate D-component
    pid.data[axis].D = pid.coef[axis].Kd * pid.masterGain[axis] * dTerm;


  //// I-term

    // Apply error relax
    const float itermErrorRate = applyItermRelax(axis, errorRate, gyroRate, setpoint);

    // Saturation
    const bool saturation = (pidAxisSaturated(axis) && pid.data[axis].axisError * itermErrorRate > 0);

    // I-term change
    const float itermDelta = saturation ? 0 : itermErrorRate * pid.dT * pid.coef[axis].Ki * pid.masterGain[axis];

    // Calculate I-component (axisError and I are the same in Mode 4)
    pid.data[axis].axisError = limitf(pid.data[axis].axisError + itermDelta, pid.errorLimit[axis] * pid.coef[axis].Ki);
    pid.data[axis].I = pid.data[axis].axisError;

    // Get actual collective from the mixer
    const float collective = getCollectiveDeflection();

    // Convert 0..15° => 0..1
    const float curve = fabsf(collective) * 0.8f;

    // Apply error decay
    float errorDecayRate, errorDecayLimit;

    if (isAirborne() || pid.errorDecayRateGround == 0) {
      errorDecayRate  = pidTableLookup(curve, error_decay_rate_curve, PID_LOOKUP_CURVE_POINTS) *
        pid.errorDecayRateCyclic * 0.08f;
      errorDecayLimit = pidTableLookup(curve, error_decay_limit_curve, PID_LOOKUP_CURVE_POINTS) *
        pid.errorDecayLimitCyclic * 0.08f;
    }
    else {
      errorDecayRate  = pid.errorDecayRateGround;
      errorDecayLimit = 3600;
    }

    const float errorDecay = limitf(pid.data[axis].axisError * errorDecayRate, errorDecayLimit * pid.coef[axis].Ki);

    pid.data[axis].axisError -= errorDecay * pid.dT;

    DEBUG_AXIS(ERROR_DECAY, axis, 0, errorDecayRate * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 1, errorDecayLimit);
    DEBUG_AXIS(ERROR_DECAY, axis, 2, errorDecay * 10000);
    DEBUG_AXIS(ERROR_DECAY, axis, 3, pid.data[axis].axisError * 1000);


  //// Offset term

    // Offset saturation
    const bool offSaturation = (pidAxisSaturated(axis) && pid.data[axis].axisOffset * itermErrorRate * collective > 0);

    // Offset change modulated by collective
    const float offMod = copysignf(pidTableLookup(curve, offset_charge_curve, PID_LOOKUP_CURVE_POINTS), collective) / 100.0f;
    const float offDelta = offSaturation ? 0 : itermErrorRate * pid.dT * offMod * pid.coef[axis].Ko * pid.masterGain[axis];

    // Calculate Offset component
    pid.data[axis].axisOffset = limitf(pid.data[axis].axisOffset + offDelta, pid.offsetLimit[axis] * pid.coef[axis].Ko);
    pid.data[axis].O = pid.data[axis].axisOffset * collective;

    DEBUG_AXIS(HS_OFFSET, axis, 0, errorRate * 10);
    DEBUG_AXIS(HS_OFFSET, axis, 1, itermErrorRate * 10);
    DEBUG_AXIS(HS_OFFSET, axis, 2, offMod * 1000);
    DEBUG_AXIS(HS_OFFSET, axis, 3, offDelta * 1e8f);
    DEBUG_AXIS(HS_OFFSET, axis, 4, pid.data[axis].axisError * 1000);
    DEBUG_AXIS(HS_OFFSET, axis, 5, pid.data[axis].axisOffset * 1000);
    DEBUG_AXIS(HS_OFFSET, axis, 6, pid.data[axis].O * 1000);
    DEBUG_AXIS(HS_OFFSET, axis, 7, pid.data[axis].I * 1000);

    // Apply offset decay
    float offsetDecayRate, offsetDecayLimit;

    if (isAirborne() || pid.errorDecayRateGround == 0) {
      offsetDecayRate  = pidTableLookup(curve, offset_decay_rate_curve, PID_LOOKUP_CURVE_POINTS) * 0.04f;
      offsetDecayLimit = pidTableLookup(curve, offset_decay_limit_curve, PID_LOOKUP_CURVE_POINTS);
    }
    else {
      offsetDecayRate  = pid.errorDecayRateGround;
      offsetDecayLimit = 3600;
    }

    const float offsetDecay = limitf(pid.data[axis].axisOffset * offsetDecayRate, offsetDecayLimit * pid.coef[axis].Ko);

    pid.data[axis].axisOffset -= offsetDecay * pid.dT;

    DEBUG_AXIS(ERROR_DECAY, axis, 4, offsetDecayRate * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 5, offsetDecayLimit);
    DEBUG_AXIS(ERROR_DECAY, axis, 6, offsetDecay * 10000);
    DEBUG_AXIS(ERROR_DECAY, axis, 7, pid.data[axis].axisOffset * 1000);


  //// Feedforward

    // Calculate F component
    pid.data[axis].F = pid.coef[axis].Kf * setpoint;


  //// Feedforward Boost (FF Derivative)

    // Calculate B-term with bandwidth limit
    const float bTerm = difFilterApply(&pid.btermFilter[axis], setpoint);

    // Calculate B-component
    pid.data[axis].B = pid.coef[axis].Kb * bTerm;


  //// PID Sum

    // Calculate sum of all terms
    pid.data[axis].pidSum = pid.data[axis].P + pid.data[axis].I + pid.data[axis].D +
                            pid.data[axis].F + pid.data[axis].B + pid.data[axis].O;
}


static void pidApplyYawMode4(void)
{
    const uint8_t axis = FD_YAW;

    // Rate setpoint
    const float setpoint = pidApplySetpoint(axis);

    // Get gyro rate
    const float gyroRate = pidApplyGyroRate(axis);

    // Calculate error rate
    const float errorRate = setpoint - gyroRate;

    // Select stop gain
    const float stopGain = transition(errorRate, -10, 10, pid.yawCCWStopGain, pid.yawCWStopGain);


  //// P-term

    // Calculate P-component
    pid.data[axis].P = pid.coef[axis].Kp * pid.masterGain[axis] * errorRate * stopGain;


  //// D-term

    // Calculate D-term with bandwidth limit
    const float dTerm = difFilterApply(&pid.dtermFilter[axis], -gyroRate);

    // Calculate D-component
    pid.data[axis].D = pid.coef[axis].Kd * pid.masterGain[axis] * dTerm;


  //// I-term

    // Apply error relax
    const float itermErrorRate = applyItermRelax(axis, errorRate, gyroRate, setpoint);

    // Saturation
    const bool saturation = (pidAxisSaturated(axis) && pid.data[axis].axisError * itermErrorRate > 0);

    // I-term change
    const float itermStopGain = transition(errorRate, -10, 10, pid.yawCCWStopGainI, pid.yawCWStopGainI);
    const float itermDelta = saturation ? 0 : itermErrorRate * pid.dT * pid.coef[axis].Ki * pid.masterGain[axis] * itermStopGain;

    // Calculate I-component
    pid.data[axis].axisError = limitf(pid.data[axis].axisError + itermDelta, pid.errorLimit[axis] * pid.coef[axis].Ki);
    pid.data[axis].I = pid.data[axis].axisError;

    // Apply error decay
    float decayRate, decayLimit;

    if (isSpooledUp()) {
      decayRate = pid.errorDecayRateYaw;
      decayLimit = pid.errorDecayLimitYaw;
    }
    else {
      decayRate = pid.errorDecayRateGround;
      decayLimit = 3600;
    }

    const float errorDecay = limitf(pid.data[axis].axisError * decayRate, decayLimit * pid.coef[axis].Ki);

    pid.data[axis].axisError -= errorDecay * pid.dT;

    DEBUG_AXIS(ERROR_DECAY, axis, 0, decayRate * 100);
    DEBUG_AXIS(ERROR_DECAY, axis, 1, decayLimit);
    DEBUG_AXIS(ERROR_DECAY, axis, 2, errorDecay * 10000);
    DEBUG_AXIS(ERROR_DECAY, axis, 3, pid.data[axis].axisError * 1000);


  //// Feedforward

    // Calculate F component
    pid.data[axis].F = pid.coef[axis].Kf * setpoint;


  //// Feedforward Boost (FF Derivative)

    // Calculate B-term with bandwidth limit
    const float bTerm = difFilterApply(&pid.btermFilter[axis], setpoint);

    // Calculate B-component
    pid.data[axis].B = pid.coef[axis].Kb * bTerm;


  //// PID Sum

    // Calculate sum of all terms
    pid.data[axis].pidSum = pid.data[axis].P + pid.data[axis].I + pid.data[axis].D +
                            pid.data[axis].F + pid.data[axis].B;
}


/** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** ** **/

void pidController(const pidProfile_t *pidProfile, timeUs_t currentTimeUs)
{
    UNUSED(pidProfile);
    UNUSED(currentTimeUs);

    // Move gains towards the new profile after an in-flight switch
    pidBlendUpdate();

    // Update leveling mode state (resets horizon activation timer when mode is off)
    levelingUpdate();

    // Rotate pitch/roll axis error with yaw rotation
    rotateAxisError();

    // Apply PID for each axis
    switch (pid.pidMode) {
        case 4:
            pidApplyCyclicMode4(PID_ROLL);
            pidApplyCyclicMode4(PID_PITCH);
            pidApplyOffsetBleedMode4();
            pidApplyOffsetFloodMode4();
            pidApplyCyclicCrossCoupling();
            pidApplyYawMode4();
            break;
        case 3:
            pidApplyCyclicMode3(PID_ROLL);
            pidApplyCyclicMode3(PID_PITCH);
            pidApplyOffsetBleedMode3();
            pidApplyOffsetFloodMode3();
            pidApplyCyclicCrossCoupling();
            pidApplyYawMode3();
            break;
        default:
            pidApplyMode0(PID_ROLL);
            pidApplyMode0(PID_PITCH);
            pidApplyMode0(PID_YAW);
            break;
    }

    // Calculate stabilized collective
    pidApplyCollective();

    // Calculate cyclic/collective precompensation
    pidApplyPrecomp();

    // Reset PID control if gyro overflow detected
    if (gyroOverflowDetected())
        pidReset();
}
