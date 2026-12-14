#include "config.h"

#include "pid/ec/pid.hpp"
#include "pid/fan.hpp"
#include "pid/fancontroller.hpp"
#include "pid/pidcontroller.hpp"
#include "pid/tuning.hpp"
#include "sensors/sensor.hpp"
#include "test/sensor_mock.hpp"
#include "test/zone_mock.hpp"

#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

using ::testing::_;
using ::testing::Return;
using ::testing::StrEq;

TEST(FanControllerTest, BoringFactoryTest)
{
    // Verify the factory will properly build the FanPIDController in the
    // boring (uninteresting) case.
    ZoneMock z;

    std::vector<std::string> inputs = {"fan0"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    // Success
    EXPECT_FALSE(p == nullptr);
}

TEST(FanControllerTest, VerifyFactoryFailsWithZeroInputs)
{
    // A fan controller needs at least one input.

    ZoneMock z;

    std::vector<std::string> inputs = {};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_TRUE(p == nullptr);
}

TEST(FanControllerTest, InputProc_AllSensorsReturnZero)
{
    // If all your inputs are 0, return 0.

    ZoneMock z;

    std::vector<std::string> inputs = {"fan0", "fan1"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);

    EXPECT_CALL(z, getCachedValue(StrEq("fan0"))).WillOnce(Return(0));
    EXPECT_CALL(z, getCachedValue(StrEq("fan1"))).WillOnce(Return(0));

    EXPECT_EQ(0.0, p->inputProc());
}

TEST(FanControllerTest, InputProc_IfSensorNegativeIsIgnored)
{
    // A sensor value returning sub-zero is ignored as an error.
    ZoneMock z;

    std::vector<std::string> inputs = {"fan0", "fan1"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);

    EXPECT_CALL(z, getCachedValue(StrEq("fan0"))).WillOnce(Return(-1));
    EXPECT_CALL(z, getCachedValue(StrEq("fan1"))).WillOnce(Return(-1));

    EXPECT_EQ(0.0, p->inputProc());
}

TEST(FanControllerTest, InputProc_ChoosesMinimumValue)
{
    // Verify it selects the minimum value from its inputs.

    ZoneMock z;

    std::vector<std::string> inputs = {"fan0", "fan1", "fan2"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);

    EXPECT_CALL(z, getCachedValue(StrEq("fan0"))).WillOnce(Return(10.0));
    EXPECT_CALL(z, getCachedValue(StrEq("fan1"))).WillOnce(Return(30.0));
    EXPECT_CALL(z, getCachedValue(StrEq("fan2"))).WillOnce(Return(5.0));

    EXPECT_EQ(5.0, p->inputProc());
}

// The direction is unused presently, but these tests validate the logic.
TEST(FanControllerTest, SetPtProc_SpeedChanges_VerifyDirection)
{
    // The fan direction defaults to neutral, because we have no data.  Verify
    // that after this point it appropriately will indicate speeding up or
    // slowing down based on the RPM values specified.

    ZoneMock z;

    std::vector<std::string> inputs = {"fan0", "fan1"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);
    // Grab pointer for mocking.
    FanController* fp = reinterpret_cast<FanController*>(p.get());

    // Fanspeed starts are Neutral.
    EXPECT_EQ(FanSpeedDirection::NEUTRAL, fp->getFanDirection());

    // getMaxSetPointRequest returns a higher value than 0, so the fans should
    // be marked as speeding up.
    EXPECT_CALL(z, getMaxSetPointRequest()).WillOnce(Return(10.0));
    EXPECT_EQ(10.0, p->setptProc());
    EXPECT_EQ(FanSpeedDirection::UP, fp->getFanDirection());

    // getMaxSetPointRequest returns a lower value than 10, so the fans should
    // be marked as slowing down.
    EXPECT_CALL(z, getMaxSetPointRequest()).WillOnce(Return(5.0));
    EXPECT_EQ(5.0, p->setptProc());
    EXPECT_EQ(FanSpeedDirection::DOWN, fp->getFanDirection());

    // getMaxSetPointRequest returns the same value, so the fans should be
    // marked as neutral.
    EXPECT_CALL(z, getMaxSetPointRequest()).WillOnce(Return(5.0));
    EXPECT_EQ(5.0, p->setptProc());
    EXPECT_EQ(FanSpeedDirection::NEUTRAL, fp->getFanDirection());
}

TEST(FanControllerTest, OutputProc_VerifiesIfFailsafeEnabledInputIsIgnored)
{
    // Verify that if failsafe mode is enabled and the input value for the fans
    // is below the failsafe minimum value, the input is not used and the fans
    // are driven at failsafe RPM (this assumes STRICT_FAILSAFE_PWM is not set)

    ZoneMock z;

    std::vector<std::string> inputs = {"fan0", "fan1"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);

    EXPECT_CALL(z, getFailSafeMode()).WillOnce(Return(true));
    EXPECT_CALL(z, getFailSafePercent()).WillOnce(Return(75.0));

    int64_t timeout = 0;
    std::unique_ptr<Sensor> s1 = std::make_unique<SensorMock>("fan0", timeout);
    std::unique_ptr<Sensor> s2 = std::make_unique<SensorMock>("fan1", timeout);
    // Grab pointers for mocking.
    SensorMock* sm1 = reinterpret_cast<SensorMock*>(s1.get());
    SensorMock* sm2 = reinterpret_cast<SensorMock*>(s2.get());

    EXPECT_CALL(z, getRedundantWrite())
        .WillOnce(Return(false))
        .WillOnce(Return(false));
    EXPECT_CALL(z, getSensor(StrEq("fan0"))).WillOnce(Return(s1.get()));
    EXPECT_CALL(*sm1, write(0.75, false, _));
    EXPECT_CALL(z, getSensor(StrEq("fan1"))).WillOnce(Return(s2.get()));
    EXPECT_CALL(*sm2, write(0.75, false, _));

    // This is a fan PID, so calling outputProc will try to write this value
    // to the sensors.

    // Setting 50%, will end up being 75% because the sensors are in failsafe
    // mode.
    p->outputProc(50.0);
}

TEST(FanControllerTest, OutputProc_BehavesAsExpected)
{
    // Verifies that when the system is not in failsafe mode, the input value
    // to outputProc is used to drive the sensors (fans).

    ZoneMock z;

    std::vector<std::string> inputs = {"fan0", "fan1"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);

    EXPECT_CALL(z, getFailSafeMode()).WillOnce(Return(false));

    int64_t timeout = 0;
    std::unique_ptr<Sensor> s1 = std::make_unique<SensorMock>("fan0", timeout);
    std::unique_ptr<Sensor> s2 = std::make_unique<SensorMock>("fan1", timeout);
    // Grab pointers for mocking.
    SensorMock* sm1 = reinterpret_cast<SensorMock*>(s1.get());
    SensorMock* sm2 = reinterpret_cast<SensorMock*>(s2.get());

    EXPECT_CALL(z, getRedundantWrite())
        .WillOnce(Return(false))
        .WillOnce(Return(false));
    EXPECT_CALL(z, getSensor(StrEq("fan0"))).WillOnce(Return(s1.get()));
    EXPECT_CALL(*sm1, write(0.5, false, _));
    EXPECT_CALL(z, getSensor(StrEq("fan1"))).WillOnce(Return(s2.get()));
    EXPECT_CALL(*sm2, write(0.5, false, _));

    // This is a fan PID, so calling outputProc will try to write this value
    // to the sensors.
    p->outputProc(50.0);
}

TEST(FanControllerTest, OutputProc_VerifyFailSafeWhenInputHigher)
{
    // If STRICT_FAILSAFE_PWM flag is NOT defined and the requested output is
    // higher than the failsafe value, then use the value provided to outputProc
    //
    // If STRICT_FAILSAFE_PWM is defined, we expect the FailSafe PWM to be
    // capped to the failsafe PWM, and not go higher than that.

    ZoneMock z;

    std::vector<std::string> inputs = {"fan0"};
    ec::pidinfo initial;
    const double failsafePWM = 75.0;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);

    EXPECT_CALL(z, getFailSafeMode()).WillOnce(Return(true));
    EXPECT_CALL(z, getFailSafePercent()).WillOnce(Return(failsafePWM));

    int64_t timeout = 0;
    std::unique_ptr<Sensor> s1 = std::make_unique<SensorMock>("fan0", timeout);
    // Grab pointer for mocking.
    SensorMock* sm1 = reinterpret_cast<SensorMock*>(s1.get());

    double percent = 80;

    EXPECT_CALL(z, getRedundantWrite()).WillOnce(Return(false));
    EXPECT_CALL(z, getSensor(StrEq("fan0"))).WillOnce(Return(s1.get()));
    if constexpr (STRICT_FAILSAFE_PWM)
    {
        double failsafeValue = failsafePWM / 100;
        EXPECT_CALL(*sm1, write(failsafeValue, false, _));
    }
    else
    {
        // Converting from double to double for expectation.
        double value = percent / 100;
        EXPECT_CALL(*sm1, write(value, false, _));
    }

    // This is a fan PID, so calling outputProc will try to write this value
    // to the sensors.
    p->outputProc(percent);
}

TEST(FanControllerTest, OutputProc_VerifyRedundantWrites)
{
    /* when a zone indicates that redundant writes are enabled
     * make sure the fan controller honors this by forcing a sensor write
     */
    ZoneMock z;

    std::vector<std::string> inputs = {"fan0", "fan1"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    EXPECT_FALSE(p == nullptr);

    EXPECT_CALL(z, getFailSafeMode()).WillOnce(Return(false));

    int64_t timeout = 0;
    std::unique_ptr<Sensor> s1 = std::make_unique<SensorMock>("fan0", timeout);
    std::unique_ptr<Sensor> s2 = std::make_unique<SensorMock>("fan1", timeout);
    // Grab pointers for mocking.
    SensorMock* sm1 = reinterpret_cast<SensorMock*>(s1.get());
    SensorMock* sm2 = reinterpret_cast<SensorMock*>(s2.get());

    EXPECT_CALL(z, getRedundantWrite())
        .WillOnce(Return(true))
        .WillOnce(Return(true));
    EXPECT_CALL(z, getSensor(StrEq("fan0"))).WillOnce(Return(s1.get()));
    EXPECT_CALL(*sm1, write(0.5, true, _));
    EXPECT_CALL(z, getSensor(StrEq("fan1"))).WillOnce(Return(s2.get()));
    EXPECT_CALL(*sm2, write(0.5, true, _));

    // This is a fan PID, so calling outputProc will try to write this value
    // to the sensors.
    p->outputProc(50.0);
}

TEST(FanControllerTest, InputProc_ExceptionFromZonePropagates)
{
    ZoneMock z;
    std::vector<std::string> inputs = {"fan0"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    ASSERT_FALSE(p == nullptr);

    EXPECT_CALL(z, getCachedValue(StrEq("fan0")))
        .WillOnce(::testing::Throw(std::runtime_error("no cache entry")));
    EXPECT_THROW(p->inputProc(), std::runtime_error);
}

TEST(FanControllerTest, InputProc_NonFiniteIgnored)
{
    ZoneMock z;
    std::vector<std::string> inputs = {"fan0", "fan1"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    ASSERT_FALSE(p == nullptr);

    EXPECT_CALL(z, getCachedValue(StrEq("fan0")))
        .WillOnce(Return(std::numeric_limits<double>::quiet_NaN()));
    EXPECT_CALL(z, getCachedValue(StrEq("fan1"))).WillOnce(Return(1200.0));
    EXPECT_EQ(1200.0, p->inputProc());
}

TEST(FanControllerTest, OutputProc_TuningModeBypassesFailsafe)
{
    ZoneMock z;
    std::vector<std::string> inputs = {"fan0"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    ASSERT_FALSE(p == nullptr);

    bool savedTuning = tuningEnabled;
    bool savedDebug = debugEnabled;
    tuningEnabled = true;
    debugEnabled = true;

    EXPECT_CALL(z, getFailSafeMode()).Times(0);

    std::unique_ptr<Sensor> s1 = std::make_unique<SensorMock>("fan0", 0);
    SensorMock* sm1 = reinterpret_cast<SensorMock*>(s1.get());
    EXPECT_CALL(z, getRedundantWrite()).WillOnce(Return(false));
    EXPECT_CALL(z, getSensor(StrEq("fan0"))).WillOnce(Return(s1.get()));
    EXPECT_CALL(*sm1, write(0.25, false, _));

    p->outputProc(25.0);

    tuningEnabled = savedTuning;
    debugEnabled = savedDebug;
}

TEST(FanControllerTest, OutputProc_DebugEnabledReportsFailsafe)
{
    ZoneMock z;
    std::vector<std::string> inputs = {"fan0"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    ASSERT_FALSE(p == nullptr);

    bool savedDebug = debugEnabled;
    debugEnabled = true;

    EXPECT_CALL(z, getFailSafeMode()).WillOnce(Return(true));
    EXPECT_CALL(z, getFailSafePercent()).WillOnce(Return(60.0));

    std::unique_ptr<Sensor> s1 = std::make_unique<SensorMock>("fan0", 0);
    SensorMock* sm1 = reinterpret_cast<SensorMock*>(s1.get());
    EXPECT_CALL(z, getRedundantWrite()).WillOnce(Return(false));
    EXPECT_CALL(z, getSensor(StrEq("fan0"))).WillOnce(Return(s1.get()));
    EXPECT_CALL(*sm1, write(0.6, false, _));

    p->outputProc(10.0);
    debugEnabled = savedDebug;
}

TEST(FanControllerTest, OutputProc_FailsafeTransitionListsFailedSensors)
{
    ZoneMock z;
    std::vector<std::string> inputs = {"fan0"};
    ec::pidinfo initial;

    std::unique_ptr<PIDController> p =
        FanController::createFanPid(&z, "fan1", inputs, initial);
    ASSERT_FALSE(p == nullptr);

    bool savedDebug = debugEnabled;
    bool savedTuning = tuningEnabled;
    debugEnabled = false;
    tuningEnabled = false;

    // The state changes once (normal -> failsafe), so the failed sensor list
    // is queried exactly once across the two calls.
    EXPECT_CALL(z, getFailSafeMode()).WillRepeatedly(Return(true));
    EXPECT_CALL(z, getFailSafePercent()).WillRepeatedly(Return(90.0));
    EXPECT_CALL(z, getFailSafeSensors())
        .Times(1)
        .WillOnce(Return(std::map<std::string, std::pair<std::string, double>>{
            {"fan0", {"Sensor unavailable", 90.0}}}));

    std::unique_ptr<Sensor> s1 = std::make_unique<SensorMock>("fan0", 0);
    SensorMock* sm1 = reinterpret_cast<SensorMock*>(s1.get());
    EXPECT_CALL(z, getRedundantWrite()).WillRepeatedly(Return(false));
    EXPECT_CALL(z, getSensor(StrEq("fan0"))).WillRepeatedly(Return(s1.get()));
    EXPECT_CALL(*sm1, write(0.9, false, _)).Times(2);

    p->outputProc(0.0);
    p->outputProc(0.0);

    debugEnabled = savedDebug;
    tuningEnabled = savedTuning;
}

class TestPid : public PIDController
{
  public:
    TestPid() : PIDController("testpid", nullptr) {}
    double inputProc(void) override
    {
        return in;
    }
    double setptProc(void) override
    {
        return sp;
    }
    void outputProc(double value) override
    {
        outputs.push_back(value);
    }
    double in = 0.0;
    double sp = 0.0;
    std::vector<double> outputs;
};

TEST(PidControllerTest, NoHysteresisRunsPidAndRecordsInput)
{
    TestPid p;
    auto* info = p.getPIDInfo();
    info->ts = 1.0;
    info->proportionalCoeff = 1.0;
    info->outLim.min = -100.0;
    info->outLim.max = 100.0;

    double out = p.calPIDOutput(10.0, 4.0, info);
    EXPECT_DOUBLE_EQ(6.0, out);
    EXPECT_DOUBLE_EQ(4.0, p.getLastInput());
}

TEST(PidControllerTest, SetpointWithHysteresisAboveBoundRunsPid)
{
    TestPid p;
    auto* info = p.getPIDInfo();
    info->checkHysterWithSetpt = true;
    info->positiveHysteresis = 2.0;
    info->negativeHysteresis = 2.0;
    info->ts = 1.0;
    info->proportionalCoeff = 1.0;
    info->outLim.min = -100.0;
    info->outLim.max = 100.0;

    double out = p.calPIDOutput(10.0, 15.0, info);
    EXPECT_DOUBLE_EQ(-5.0, out);
    EXPECT_DOUBLE_EQ(15.0, p.getLastInput());
    EXPECT_DOUBLE_EQ(-5.0, info->lastOutput);
}

TEST(PidControllerTest, SetpointWithHysteresisBelowBoundResets)
{
    TestPid p;
    auto* info = p.getPIDInfo();
    info->checkHysterWithSetpt = true;
    info->positiveHysteresis = 2.0;
    info->negativeHysteresis = 2.0;
    info->integral = 42.0;

    double out = p.calPIDOutput(10.0, 5.0, info);
    EXPECT_DOUBLE_EQ(0.0, out);
    EXPECT_DOUBLE_EQ(10.0, p.getLastInput());
    EXPECT_DOUBLE_EQ(0.0, info->integral);
}

TEST(PidControllerTest, SetpointWithHysteresisInsideBandKeepsLastOutput)
{
    TestPid p;
    auto* info = p.getPIDInfo();
    info->checkHysterWithSetpt = true;
    info->positiveHysteresis = 2.0;
    info->negativeHysteresis = 2.0;
    info->lastOutput = 33.0;

    double out = p.calPIDOutput(10.0, 11.0, info);
    EXPECT_DOUBLE_EQ(33.0, out);
    EXPECT_DOUBLE_EQ(11.0, p.getLastInput());
}

TEST(PidControllerTest, InputHysteresisInitialisesFromFirstReading)
{
    TestPid p;
    auto* info = p.getPIDInfo();
    info->positiveHysteresis = 1.0;
    info->negativeHysteresis = 1.0;
    info->ts = 1.0;
    info->proportionalCoeff = 1.0;
    info->outLim.min = -100.0;
    info->outLim.max = 100.0;

    // lastInput starts as NaN, so the first reading is adopted.
    EXPECT_DOUBLE_EQ(5.0, p.calPIDOutput(10.0, 5.0, info));
    EXPECT_DOUBLE_EQ(5.0, p.getLastInput());
}

TEST(PidControllerTest, InputHysteresisIgnoresSmallChangesAndFollowsLarge)
{
    TestPid p;
    auto* info = p.getPIDInfo();
    info->positiveHysteresis = 1.0;
    info->negativeHysteresis = 1.0;
    info->ts = 1.0;
    info->proportionalCoeff = 1.0;
    info->outLim.min = -100.0;
    info->outLim.max = 100.0;

    p.calPIDOutput(10.0, 5.0, info);

    // Within the band: last input retained.
    p.calPIDOutput(10.0, 5.5, info);
    EXPECT_DOUBLE_EQ(5.0, p.getLastInput());

    // Rise above the positive band.
    p.calPIDOutput(10.0, 7.0, info);
    EXPECT_DOUBLE_EQ(7.0, p.getLastInput());

    // Drop below the negative band.
    p.calPIDOutput(10.0, 4.0, info);
    EXPECT_DOUBLE_EQ(4.0, p.getLastInput());
}

TEST(PidControllerTest, ProcessWiresSetpointInputAndOutput)
{
    TestPid p;
    auto* info = p.getPIDInfo();
    info->ts = 1.0;
    info->proportionalCoeff = 2.0;
    info->outLim.min = -100.0;
    info->outLim.max = 100.0;
    p.in = 3.0;
    p.sp = 8.0;

    p.process();

    ASSERT_EQ(1u, p.outputs.size());
    EXPECT_DOUBLE_EQ(10.0, p.outputs[0]);
    EXPECT_DOUBLE_EQ(10.0, info->lastOutput);
    EXPECT_EQ("testpid", p.getID());
}

} // namespace
} // namespace pid_control
