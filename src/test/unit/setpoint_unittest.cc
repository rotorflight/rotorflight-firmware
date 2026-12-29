#include <array>

#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "system_response.include/system_response.h"

extern "C" {
#include "flight/setpoint.h"
#include "pg/rates.h"
#include "pg/rx.h"
}

// Dummy functions (no intent to mock) to bypass linking errors.
extern "C" {
float getCosTiltAngle(void) { return 0; }
bool isSpooledUp(void) { return true; }
float pidGetPidFrequency() { return 1000; }
float pidGetDT() { return 1 / pidGetPidFrequency(); }
void airborneInit(void) {}
static float airborneCollective;
void airborneUpdate(const float rc[4]) { airborneCollective = rc[3]; }
PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

// We don't convert to any rates. The test focuses on normalized value (-1, 1).
float applyRatesCurve(const int, float rcCommandf) { return rcCommandf; }
}
// Dummy variables.
uint8_t armingFlags = 0;
uint16_t flightModeFlags = 0;

// Mock interface and their C function stubs
class MockInterface {
  public:
    MOCK_METHOD(float, getRcDeflection, (int axis), ());
} *g_mock = nullptr;

extern "C" {
float getRcDeflection(int axis) { return g_mock->getRcDeflection(axis); }
}

// Mocked variables
static controlRateConfig_t controlRateProfile;
controlRateConfig_t *currentControlRateProfile = &controlRateProfile;

using testing::StrictMock;

class SetpointBoostTest : public ::testing::Test {
  public:
    void SetUp() override
    {
        g_mock = &mock;
        setpointInit();
    }
    void TearDown() override { g_mock = nullptr; }
    void SetBoostParam(uint8_t boost, uint8_t cutoff)
    {
        controlRateProfile.setpoint_boost_gain[0] = boost;
        controlRateProfile.setpoint_boost_cutoff[0] = cutoff;
        setpointInitProfile();
    }
    std::tuple<int, int, float> CalcStepResponse()
    {
        // Output 0 for 1000 iterations
        EXPECT_CALL(mock, getRcDeflection(testing::_))
            .WillRepeatedly(testing::Return(0));
        for (int i = 0; i < 1000; ++i) {
            setpointUpdate();
        }

        // Output 1 for 1000 iterations and analyze the step response
        EXPECT_CALL(mock, getRcDeflection(testing::_))
            .WillRepeatedly(testing::Return(1));
        system_response::SystemResponse sr(
            [](void *) -> float {
                setpointUpdate();
                return getSetpoint(0);
            },
            1000, nullptr, 0.01);
        return {sr.GetSettleTime(), sr.GetOvershootTime(), sr.GetOvershoot()};
    }
    StrictMock<MockInterface> mock;
};

TEST_F(SetpointBoostTest, Boost0)
{
    SetBoostParam(0, 0);
    auto [settle_time, overshoot_time, overshoot] = CalcStepResponse();

    // 10ms settle time and no overshoot
    EXPECT_LT(settle_time, 10);
    EXPECT_LT(overshoot, 0.001);

    std::cout << "Boost 0: " << settle_time << ", " << overshoot_time << ", "
              << overshoot << std::endl;
}

TEST_F(SetpointBoostTest, Boost90)
{
    SetBoostParam(90, 35);
    auto [settle_time, overshoot_time, overshoot] = CalcStepResponse();

    // 50ms settle time and 5% overshoot (estimate)
    EXPECT_LT(settle_time, 50);
    EXPECT_GT(overshoot, 0.05);

    std::cout << "Boost 90: " << settle_time << ", " << overshoot_time << ", "
              << overshoot << std::endl;
}

class CollectiveCurveTest : public SetpointBoostTest {
  public:
    void SetCurve(std::array<int, COLLECTIVE_CURVE_POINTS> points)
    {
        for (int i = 0; i < COLLECTIVE_CURVE_POINTS; i++)
            controlRateProfile.collective_curve[i] = points[i];
        SetBoostParam(0, 0);
    }
    void TearDown() override
    {
        SetCurve({});
        SetpointBoostTest::TearDown();
    }
    // Settled collective setpoint. Checks that the liftoff detection sees the
    // curve output, and that the other axes do not.
    float Collective(float stick)
    {
        EXPECT_CALL(mock, getRcDeflection(testing::_))
            .WillRepeatedly(testing::Return(0));
        EXPECT_CALL(mock, getRcDeflection(3))
            .WillRepeatedly(testing::Return(stick));
        for (int i = 0; i < 2000; ++i) {
            setpointUpdate();
        }
        EXPECT_NEAR(airborneCollective, getSetpoint(3), 1e-3);
        EXPECT_NEAR(getSetpoint(0), 0, 1e-3);
        return getSetpoint(3);
    }
};

TEST_F(CollectiveCurveTest, LinearPassesStickThrough)
{
    SetCurve({-100, -75, -50, -25, 0, 25, 50, 75, 100});
    for (float stick : {-1.0f, -0.9f, -0.3f, 0.0f, 0.1f, 0.6f, 1.0f}) {
        EXPECT_NEAR(Collective(stick), stick, 1e-3);
    }
}

TEST_F(CollectiveCurveTest, AsymmetricCurve)
{
    SetCurve({-83, -60, -40, -20, 10, 30, 50, 75, 100});
    EXPECT_NEAR(Collective(-1.0f), -0.83f, 1e-3);
    EXPECT_NEAR(Collective(-0.75f), -0.60f, 1e-3);
    EXPECT_NEAR(Collective(-0.125f), -0.05f, 1e-3);
    EXPECT_NEAR(Collective(0.0f), 0.10f, 1e-3);
    EXPECT_NEAR(Collective(0.875f), 0.875f, 1e-3);
    EXPECT_NEAR(Collective(1.0f), 1.0f, 1e-3);
}

TEST_F(CollectiveCurveTest, LimitsStickAndPoints)
{
    // -128 and 127 can be stored from the CLI
    SetCurve({-128, -75, -50, -25, 0, 25, 50, 75, 127});
    EXPECT_NEAR(Collective(-1.0f), -1.0f, 1e-3);
    EXPECT_NEAR(Collective(1.0f), 1.0f, 1e-3);
    EXPECT_NEAR(Collective(1.5f), 1.0f, 1e-3);
    EXPECT_NEAR(Collective(-1.5f), -1.0f, 1e-3);
}
