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

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "config/config.h"
#include "drivers/time.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/governor.h"
#include "flight/mixer.h"
#include "flight/setpoint.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"
}

namespace {
struct {
    float throttle;
    float yaw;
    float yawSetpoint;
    float collective;
    float motorRpm;
    bool throttleOff;
    bool bypass;
    timeMs_t now;
} input;
}

// Only external inputs are stubbed. Governor state, TTA, filters and slew
// limiting are all supplied by the production C implementation.
extern "C" {
uint8_t armingFlags;
pidProfile_t *currentPidProfile;
gyro_t gyro;

float getThrottle(void) { return input.throttle; }
bool isThrottleOff(void) { return input.throttleOff; }
float getRcDeflection(int axis) { return axis == COLLECTIVE ? input.collective : 0; }
float mixerGetInput(uint8_t index) { return index == MIXER_IN_STABILIZED_YAW ? input.yaw : 0; }
float getCyclicDeflection(void) { return 0; }
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { return boxId == BOXGOVBYPASS && input.bypass; }
uint8_t getMotorCount(void) { return 1; }
float getMainGearRatio(void) { return 0.1f; }
float getMotorRawRPMf(uint8_t) { return input.motorRpm; }
bool isMotorFastRpmSourceActive(uint8_t) { return true; }
float getSetpoint(int axis) { return axis == FD_YAW ? input.yawSetpoint : 0; }
float getMaxSetpoint(int axis) { return axis == FD_YAW ? 500 : 0; }

// Tail demand, as in mixer.c (no inertia precomp in these tests)
static float tailThrottle(void)
{
    return input.yaw * mixerRotationSign() + mixerConfig()->tail_center_trim / 1000.0f;
}
float getTailTorqueAssistStart(float threshold)
{
    return fmaxf(fmaxf(mixerConfig()->tail_motor_idle / 1000.0f, mixerConfig()->tail_center_trim / 1000.0f), threshold);
}
float getTailTorqueAssistDemand(float threshold)
{
    if (mixerIsTailMode(TAIL_MODE_MOTORIZED))
        return getTailTorqueAssistStart(threshold) - tailThrottle();
    return -input.yaw * mixerRotationSign();
}
float getTailMotorDemand(void)
{
    return mixerIsTailMode(TAIL_MODE_MOTORIZED) ? tailThrottle() : 0;
}
timeMs_t millis(void) { return input.now; }
float pidGetDT(void) { return 0.001f; }
void setArmingDisabled(armingDisableFlags_e) {}
uint8_t getBatteryVoltageSource(void) { return VOLTAGE_METER_ADC; }
uint8_t getBatteryCellCount(void) { return 6; }
const voltageMeter_t *getBatteryVoltageMeter(void)
{
    static const voltageMeter_t meter = { .sample = 22200 };
    return &meter;
}
}

class GovernorDirectTest : public ::testing::Test {
protected:
    pidProfile_t profile;

    void SetUp() override
    {
        input = {};
        input.motorRpm = 20000;
        input.throttleOff = true;
        input.now = 1000;
        armingFlags = 0;
        gyro = {};
        gyro.targetRateHz = 1000;
        gyro.targetLooptime = 1000;
        pgResetAll();
        profile = {};
        currentPidProfile = &profile;

        auto *config = governorConfigMutable();
        config->gov_mode = GOV_MODE_DIRECT;
        config->gov_throttle_type = GOV_THROTTLE_NORMAL;
        config->gov_handover_throttle = 25;
        config->gov_idle_throttle = 0;
        config->gov_auto_throttle = 0;
        config->gov_startup_time = 0;
        config->gov_spoolup_time = 0;
        config->gov_tracking_time = 0;
        config->gov_recovery_time = 0;
        config->gov_spooldown_time = 0;
        config->gov_tta_filter = 0;
        mixerConfigMutable()->main_rotor_dir = DIR_CW;
        profile.governor.headspeed = 2000;
        profile.governor.min_throttle = 10;
        profile.governor.max_throttle = 100;
        profile.governor.tta_gain = 125;
        profile.governor.tta_limit = 50;
    }

    void Update()
    {
        ++input.now;
        governorUpdate();
    }

    void InitDisarmed()
    {
        armingFlags = 0;
        governorInit(&profile);
        // Init alone does not clear static throttle output and slew history.
        Update();
        ASSERT_EQ(GOV_STATE_THROTTLE_OFF, getGovernorState());
        ASSERT_FLOAT_EQ(0, getGovernorOutput());
    }

    void EnterActive(float throttle = 0.30f)
    {
        ASSERT_NO_FATAL_FAILURE(InitDisarmed());
        input.throttle = throttle;
        input.throttleOff = false;
        input.yaw = 0;
        armingFlags = ARMED;
        for (int i = 0; i < 16 && getGovernorState() != GOV_STATE_ACTIVE; ++i) {
            Update();
        }
        ASSERT_EQ(GOV_STATE_ACTIVE, getGovernorState());
        // TTA is calculated before the state transition: settle in ACTIVE.
        Update();
    }

    void ExpectActiveOutput(float output, float assist)
    {
        ASSERT_EQ(GOV_STATE_ACTIVE, getGovernorState());
        EXPECT_NEAR(assist, getTTAIncrease(), 1e-6f);
        EXPECT_NEAR(output, getGovernorOutput(), 1e-6f);
    }
};

TEST_F(GovernorDirectTest, EnabledZeroAssistPreservesThrottle)
{
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    ExpectActiveOutput(0.30f, 0);
}

TEST_F(GovernorDirectTest, DisabledAssistPreservesThrottle)
{
    for (bool disableGain : {true, false}) {
        SCOPED_TRACE(disableGain ? "zero gain" : "zero limit");
        profile.governor.tta_gain = disableGain ? 0 : 125;
        profile.governor.tta_limit = disableGain ? 50 : 0;
        ASSERT_NO_FATAL_FAILURE(EnterActive());
        input.yaw = 0.10f;
        Update();
        ExpectActiveOutput(0.30f, 0);
    }
}

TEST_F(GovernorDirectTest, PositiveAssistIsProportional)
{
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    input.yaw = 0.10f;
    Update();
    ExpectActiveOutput(0.33f, 0.10f);
}

TEST_F(GovernorDirectTest, AssistDirectionIsRespected)
{
    for (const auto direction : {DIR_CW, DIR_CCW}) {
        SCOPED_TRACE(direction);
        mixerConfigMutable()->main_rotor_dir = direction;
        ASSERT_NO_FATAL_FAILURE(EnterActive());
        input.yaw = direction == DIR_CW ? 0.10f : -0.10f;
        Update();
        ExpectActiveOutput(0.33f, 0.10f);
        input.yaw = -input.yaw;
        Update();
        ExpectActiveOutput(0.30f, 0);
    }
}

TEST_F(GovernorDirectTest, AssistRespectsConfiguredLimit)
{
    profile.governor.tta_limit = 20;
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    input.yaw = 0.50f;
    Update();
    ExpectActiveOutput(0.36f, 0.20f);
}

TEST_F(GovernorDirectTest, MinimumIsAppliedBeforeAssist)
{
    profile.governor.min_throttle = 40;
    ASSERT_NO_FATAL_FAILURE(EnterActive(0.50f));
    input.throttle = 0.30f;
    input.yaw = 0.10f;
    Update();
    ExpectActiveOutput(0.44f, 0.10f);
}

TEST_F(GovernorDirectTest, OutputRespectsMaximum)
{
    // Saturated outputs check protection; the unsaturated tests above catch
    // the doubled baseline, which can otherwise be hidden by this ceiling.
    const struct {
        uint8_t maximum;
        float yaw;
        float output;
    } cases[] = {{80, 0.10f, 0.80f}, {100, 0.50f, 1.00f}};

    for (const auto &test : cases) {
        SCOPED_TRACE(test.maximum);
        profile.governor.max_throttle = test.maximum;
        ASSERT_NO_FATAL_FAILURE(EnterActive(0.75f));
        input.yaw = test.yaw;
        Update();
        ExpectActiveOutput(test.output, test.yaw);
    }
}

TEST_F(GovernorDirectTest, SlewIsAppliedBeforeAssist)
{
    governorConfigMutable()->gov_tracking_time = 1;
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    input.yaw = 0.10f;
    Update();
    ExpectActiveOutput(0.330f, 0.10f);

    // At 1 kHz and tracking time 1, the baseline moves 0.01 per update.
    input.throttle = 0.50f;
    Update();
    ExpectActiveOutput(0.341f, 0.10f);
    Update();
    ExpectActiveOutput(0.352f, 0.10f);
    input.throttle = 0.30f;
    Update();
    ExpectActiveOutput(0.341f, 0.10f);
    Update();
    ExpectActiveOutput(0.330f, 0.10f);
}

TEST_F(GovernorDirectTest, AssistDoesNotAccumulateIntoSlew)
{
    governorConfigMutable()->gov_tracking_time = 1;
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    ExpectActiveOutput(0.30f, 0);
    input.yaw = 0.20f;
    for (int i = 0; i < 5; ++i) {
        SCOPED_TRACE(i);
        Update();
        ExpectActiveOutput(0.36f, 0.20f);
    }
    input.yaw = 0;
    Update();
    ExpectActiveOutput(0.30f, 0);
}

TEST_F(GovernorDirectTest, DisarmAndThrottleOffRemainEffective)
{
    for (bool disarm : {true, false}) {
        SCOPED_TRACE(disarm ? "disarm" : "throttle off");
        ASSERT_NO_FATAL_FAILURE(EnterActive());
        input.yaw = 0.20f;
        Update();
        ExpectActiveOutput(0.36f, 0.20f);
        if (disarm) {
            armingFlags = 0;
        } else {
            input.throttle = 0;
            input.throttleOff = true;
        }
        Update();
        EXPECT_EQ(disarm ? GOV_STATE_THROTTLE_OFF : GOV_STATE_THROTTLE_HOLD, getGovernorState());
        EXPECT_FLOAT_EQ(0, getGovernorOutput());
    }
}

TEST_F(GovernorDirectTest, IdleAndSpoolupBaselineRemainsUnchanged)
{
    ASSERT_NO_FATAL_FAILURE(InitDisarmed());
    input.throttle = 0.30f;
    input.throttleOff = false;
    armingFlags = ARMED;
    Update();
    ASSERT_EQ(GOV_STATE_THROTTLE_IDLE, getGovernorState());
    EXPECT_NEAR(0.25f, getGovernorOutput(), 1e-6f);
    Update();
    ASSERT_EQ(GOV_STATE_SPOOLUP, getGovernorState());
    EXPECT_NEAR(0.30f, getGovernorOutput(), 1e-6f);
    Update();
    ExpectActiveOutput(0.30f, 0);
}

TEST_F(GovernorDirectTest, BypassRemainsCurveDriven)
{
    // Curve units are 1/200: points map to 0.20, 0.25, ... 0.60 over
    // collective -1..+1, so each collective position selects a distinct value.
    uint8_t point = 40;
    for (auto &value : governorConfigMutable()->gov_bypass_throttle) {
        value = point;
        point += 10;
    }
    ASSERT_NO_FATAL_FAILURE(EnterActive(0.50f));
    input.yaw = 0.20f;
    Update();
    ExpectActiveOutput(0.60f, 0.20f);
    input.bypass = true;

    const struct {
        float collective;
        float output;
    } cases[] = {
        {  0.000f, 0.400f }, // centre point
        { -1.000f, 0.200f }, // first point
        {  1.000f, 0.600f }, // last point
        { -0.500f, 0.300f }, // exact point below centre
        {  0.125f, 0.425f }, // interpolated between points
    };

    for (const auto &test : cases) {
        SCOPED_TRACE(test.collective);
        input.collective = test.collective;
        Update();
        ASSERT_EQ(GOV_STATE_BYPASS, getGovernorState());
        // TTA is still calculated, but bypass output follows the curve only.
        EXPECT_NEAR(0.20f, getTTAIncrease(), 1e-6f);
        EXPECT_NEAR(test.output, getGovernorOutput(), 1e-6f);
    }
}

// Electric governor with TTA. Headspeed = motor rpm x 0.1 gear ratio; target 2000 rpm.
class GovernorElectricTTATest : public GovernorDirectTest {
protected:
    void SetUp() override
    {
        GovernorDirectTest::SetUp();
        governorConfigMutable()->gov_mode = GOV_MODE_ELECTRIC;
        mixerConfigMutable()->tail_rotor_mode = TAIL_MODE_MOTORIZED;
        mixerConfigMutable()->tail_motor_idle = 100;
        mixerConfigMutable()->tail_center_trim = 0;
        profile.governor.gain = 100;    // K * Kp = 1, so TTA = tail shortfall x tta_gain / 125
        profile.governor.p_gain = 10;
        profile.governor.p_limit = 20;
        profile.governor.i_limit = 95;
        profile.governor.f_limit = 100;
        profile.governor.tta_limit = 20;
        profile.governor.collective_curve = 20; // the default; 0 (below the CLI minimum of 5) makes the precomp NaN
    }

    // Electric needs stable RPM for 200 ms and a spool-up to the target before ACTIVE
    void EnterElectricActive(float throttle = 0.50f)
    {
        ASSERT_NO_FATAL_FAILURE(InitDisarmed());
        input.throttle = throttle;
        input.throttleOff = false;
        input.yaw = 0;
        armingFlags = ARMED;
        for (int i = 0; i < 5000 && getGovernorState() != GOV_STATE_ACTIVE; ++i) {
            Update();
        }
        ASSERT_EQ(GOV_STATE_ACTIVE, getGovernorState());
        Update();
    }

    void SetHeadSpeed(float ratio)
    {
        input.motorRpm = 20000 * ratio;
        for (int i = 0; i < 500; ++i) {
            Update();
        }
    }

    // Tail throttle well below the TTA start point: the unbounded TTA is far above any limit
    void FullTailShortfall() { input.yaw = -0.9f * mixerRotationSign(); }
};

TEST_F(GovernorElectricTTATest, MotorisedTailTTAIsBoundedByTheLimit)
{
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    FullTailShortfall();
    SetHeadSpeed(1.0f);
    EXPECT_NEAR(0.20f, getTTAIncrease(), 1e-4f);
}

TEST_F(GovernorElectricTTATest, MotorisedTailBoundDoesNotDependOnHeadSpeed)
{
    // The old bound, 2 x (1 + limit - headspeed ratio), would be 0.10 at 1.15 and 0 at 1.25
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    FullTailShortfall();
    for (float ratio : { 0.90f, 1.15f, 1.25f }) {
        SetHeadSpeed(ratio);
        EXPECT_NEAR(0.20f, getTTAIncrease(), 1e-4f) << "headspeed ratio " << ratio;
    }
}

TEST_F(GovernorElectricTTATest, MotorisedTailTTABelowTheLimitIsProportional)
{
    // Tail 5% below the 10% start point: TTA = 0.05 x 125 / 125 / (K x Kp)
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    input.yaw = 0.05f * mixerRotationSign();
    SetHeadSpeed(1.0f);
    EXPECT_NEAR(0.05f, getTTAIncrease(), 1e-4f);
}

TEST_F(GovernorElectricTTATest, VariablePitchTailKeepsHeadSpeedBound)
{
    // Pitch tails are unchanged: TTA stays inside the P limit with the headspeed-based bound
    mixerConfigMutable()->tail_rotor_mode = TAIL_MODE_VARIABLE;
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    input.yaw = -0.5f * mixerRotationSign();
    SetHeadSpeed(1.15f);
    EXPECT_NEAR(2 * (1.0f + 0.20f - 1.15f), getTTAIncrease(), 2e-3f);
}

// TTA momentum banking. Bank and release are read from the TTA debug channels:
// debug[4] bank [rpm], debug[6] release [throttle x 1000].
class GovernorTTABankingTest : public GovernorElectricTTATest {
protected:
    void SetUp() override
    {
        GovernorElectricTTATest::SetUp();
        debugMode = DEBUG_TTA;
        profile.governor.flags |= BIT(GOV_FLAG_TTA_BANKING);
        profile.governor.tta_bank_limit = 10;     // 200 rpm at the 2000 rpm target
        profile.governor.tta_bank_rate = 50;      // 1000 rpm/s = 1 rpm per update
        profile.governor.tta_bank_release = 50;   // tail throttle 50 %
    }

    void TearDown() override { debugMode = DEBUG_NONE; }

    float Bank() const { return debug[4]; }
    float Release() const { return debug[6] / 1000.0f; }

    void Updates(int count)
    {
        for (int i = 0; i < count; ++i) {
            Update();
        }
    }

    // Tail throttle as a fraction, in the tail-motor direction (TTA start point is 10 %)
    void SetTail(float throttle) { input.yaw = throttle * mixerRotationSign(); }

    // Yaw setpoint as a fraction of the max rate, positive in the TTA (torque) direction
    void SetTTARate(float ratio) { input.yawSetpoint = -ratio * 500 * mixerRotationSign(); }

    // Bank 200 rpm: TTA active with the headspeed above the bank limit
    void FillBank()
    {
        ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
        FullTailShortfall();
        SetHeadSpeed(1.15f);
        ASSERT_NEAR(200, Bank(), 1);
    }
};

TEST_F(GovernorTTABankingTest, BankFollowsHeadSpeedWhileTTAIsActive)
{
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    FullTailShortfall();
    SetHeadSpeed(1.05f);
    EXPECT_NEAR(100, Bank(), 1);
    EXPECT_FLOAT_EQ(0, Release());
}

TEST_F(GovernorTTABankingTest, BankIsCappedByTheBankLimit)
{
    ASSERT_NO_FATAL_FAILURE(FillBank());
    SetHeadSpeed(1.25f);
    EXPECT_NEAR(200, Bank(), 1);
}

TEST_F(GovernorTTABankingTest, NoBankWithoutTTA)
{
    // Headspeed above the target, but the tail is in control: nothing to bank
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    SetTail(0.30f);
    SetHeadSpeed(1.10f);
    EXPECT_FLOAT_EQ(0, getTTAIncrease());
    EXPECT_FLOAT_EQ(0, Bank());
}

TEST_F(GovernorTTABankingTest, BankWindsDownAtTheBankRate)
{
    ASSERT_NO_FATAL_FAILURE(FillBank());
    SetTail(0.30f);   // TTA off, release not reached
    SetTTARate(0);
    Updates(50);
    EXPECT_NEAR(150, Bank(), 1.5f);
    Updates(200);
    EXPECT_FLOAT_EQ(0, Bank());
}

TEST_F(GovernorTTABankingTest, WindDownSlowsWithTTARate)
{
    ASSERT_NO_FATAL_FAILURE(FillBank());
    SetTail(0.30f);
    SetTTARate(0.5f);  // half the bank rate
    Updates(100);
    EXPECT_NEAR(150, Bank(), 1.5f);
    SetTTARate(1.0f);  // full rate in the TTA direction: held
    Updates(200);
    EXPECT_NEAR(150, Bank(), 1.5f);
    SetTTARate(-1.0f); // the tail direction winds down at the full bank rate
    Updates(50);
    EXPECT_NEAR(100, Bank(), 1.5f);
}

TEST_F(GovernorTTABankingTest, ReleaseDropsTheBankAndCutsThrottle)
{
    ASSERT_NO_FATAL_FAILURE(FillBank());
    const float before = getGovernorOutput();
    SetTail(0.60f);   // 10 % above the release point
    Update();
    EXPECT_FLOAT_EQ(0, Bank());
    EXPECT_FLOAT_EQ(0, getTTAIncrease());
    EXPECT_NEAR(0.10f, Release(), 2e-3f);
    EXPECT_LT(getGovernorOutput(), before);
}

TEST_F(GovernorTTABankingTest, ReleaseIsLimitedToTheSpeedAboveTarget)
{
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    SetTail(0.90f);   // 40 % above the release point
    SetHeadSpeed(1.05f);
    EXPECT_NEAR(0.05f, Release(), 2e-3f);
}

TEST_F(GovernorTTABankingTest, ReleaseNeverPullsBelowTarget)
{
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    SetTail(0.90f);
    for (float ratio : { 1.0f, 0.95f, 0.80f }) {
        SetHeadSpeed(ratio);
        EXPECT_FLOAT_EQ(0, Release()) << "headspeed ratio " << ratio;
    }
}

TEST_F(GovernorTTABankingTest, ReleasePointIsNeverBelowTheTTAStart)
{
    // Release set at 20 %, TTA starts at 25 % (the highest threshold): a 22 % tail gets TTA, not a release
    profile.governor.tta_threshold = 250;
    profile.governor.tta_bank_release = 20;
    ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
    SetTail(0.22f);
    SetHeadSpeed(1.05f);
    EXPECT_FLOAT_EQ(0, Release());
    EXPECT_NEAR(0.03f, getTTAIncrease(), 1e-4f);
}

TEST_F(GovernorTTABankingTest, BankingNeedsTheFlagAndAMotorisedTail)
{
    for (bool pitchTail : { false, true }) {
        SCOPED_TRACE(pitchTail ? "pitch tail" : "flag off");
        if (pitchTail)
            mixerConfigMutable()->tail_rotor_mode = TAIL_MODE_VARIABLE;
        else
            profile.governor.flags &= ~BIT(GOV_FLAG_TTA_BANKING);
        debug[4] = debug[6] = 0;
        ASSERT_NO_FATAL_FAILURE(EnterElectricActive());
        input.yaw = -0.9f * mixerRotationSign();
        SetHeadSpeed(1.05f);
        EXPECT_FLOAT_EQ(0, Bank());
        EXPECT_FLOAT_EQ(0, Release());
    }
}
