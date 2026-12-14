#include "conf.hpp"
#include "failsafeloggers/builder.hpp"
#include "interfaces.hpp"
#include "pid/pidcontroller.hpp"
#include "pid/tuning.hpp"
#include "pid/zone.hpp"
#include "pid/zone_interface.hpp"
#include "sensors/manager.hpp"
#include "sensors/sensor.hpp"
#include "test/controller_mock.hpp"
#include "test/helpers.hpp"
#include "test/sensor_mock.hpp"

#include <stdlib.h>
#include <systemd/sd-bus.h>

#include <sdbusplus/test/sdbus_mock.hpp>
#include <xyz/openbmc_project/Control/Mode/common.hpp>
#include <xyz/openbmc_project/Debug/Pid/Zone/common.hpp>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

bool allowThrottle(const std::chrono::steady_clock::time_point& now,
                   const std::chrono::seconds& pace);

namespace pid_control
{
namespace
{

using ::testing::_;
using ::testing::IsNull;
using ::testing::Return;
using ::testing::StrEq;

using ControlMode = sdbusplus::common::xyz::openbmc_project::control::Mode;
using DebugPidZone = sdbusplus::common::xyz::openbmc_project::debug::pid::Zone;

class PidZoneSetpointFailsafeTest : public ::testing::Test
{
  protected:
    PidZoneSetpointFailsafeTest()
    {
        EXPECT_CALL(sdbus_mock_host,
                    sd_bus_add_object_manager(
                        IsNull(), _, StrEq("/xyz/openbmc_project/extsensors")))
            .WillOnce(Return(0));

        auto bus_mock_passive = sdbusplus::get_mocked_new(&sdbus_mock_passive);
        auto bus_mock_host = sdbusplus::get_mocked_new(&sdbus_mock_host);

        mgr = SensorManager(bus_mock_passive, bus_mock_host);

        SetupDbusObject(&sdbus_mock_mode, defer, objPath,
                        ControlMode::interface, properties, &property_index);
        SetupDbusObject(&sdbus_mock_mode, defer, objPath,
                        DebugPidZone::interface, properties, &property_index);

        // Disable failsafe logger for the unit test.
        std::unordered_map<int64_t, std::shared_ptr<ZoneInterface>> empty;
        buildFailsafeLoggers(empty, 0);

        savedLoggingEnabled = loggingEnabled;
        savedLoggingPath = loggingPath;
        savedDebug = debugEnabled;
        savedTuning = tuningEnabled;
    }

    ~PidZoneSetpointFailsafeTest() override
    {
        loggingEnabled = savedLoggingEnabled;
        loggingPath = savedLoggingPath;
        debugEnabled = savedDebug;
        tuningEnabled = savedTuning;
    }

    void makeZone(bool acc = false)
    {
        auto bus_mock_mode = sdbusplus::get_mocked_new(&sdbus_mock_mode);
        zone = std::make_unique<DbusPidZone>(
            zoneId, minThermalOutput, failSafePercent, cycleTime, *mgr,
            bus_mock_mode, objPath, defer, std::vector<conf::OemCondition>{},
            acc);
    }

    SensorMock* addSensor(const std::string& name, int64_t timeout)
    {
        std::unique_ptr<Sensor> s = std::make_unique<SensorMock>(name, timeout);
        SensorMock* ptr = reinterpret_cast<SensorMock*>(s.get());
        mgr->addSensor("unchecked", name, std::move(s));
        return ptr;
    }

    double property_index{};
    std::vector<std::string> properties;

    sdbusplus::SdBusMock sdbus_mock_passive;
    sdbusplus::SdBusMock sdbus_mock_host;
    sdbusplus::SdBusMock sdbus_mock_mode;
    sdbusplus::SdBusMock sdbus_mock_enable;
    int64_t zoneId = 3;
    double minThermalOutput = 1000.0;
    double failSafePercent = 100;
    bool defer = true;
    const char* objPath = "/path/";
    std::optional<SensorManager> mgr;
    conf::CycleTime cycleTime;
    std::unique_ptr<DbusPidZone> zone;

    bool savedLoggingEnabled = false;
    std::string savedLoggingPath;
    bool savedDebug = false;
    bool savedTuning = false;
};

TEST_F(PidZoneSetpointFailsafeTest, CycleTimesReturnConfiguredValues)
{
    cycleTime.cycleIntervalTimeMS = 123;
    cycleTime.updateThermalsTimeMS = 4567;
    makeZone();
    EXPECT_EQ(123u, zone->getCycleIntervalTime());
    EXPECT_EQ(4567u, zone->getUpdateThermalsCycle());
}

TEST_F(PidZoneSetpointFailsafeTest,
       SetPointsKeepLargestPerNameWhenNotAccumulating)
{
    makeZone(false);
    EXPECT_FALSE(zone->getAccSetPoint());

    zone->addSetPoint(2000, "a");
    zone->addSetPoint(1500, "a");
    zone->addSetPoint(2500, "b");
    zone->addSetPoint(2200, "c");

    zone->determineMaxSetPointRequest();
    EXPECT_EQ(2500, zone->getMaxSetPointRequest());
    EXPECT_EQ("b", zone->leader());
}

TEST_F(PidZoneSetpointFailsafeTest, SetPointsAccumulateByProfileName)
{
    makeZone(true);
    EXPECT_TRUE(zone->getAccSetPoint());

    zone->addThermalPID(
        std::make_unique<ControllerMock>("Linear_Temp_CPU0", zone.get()));
    zone->addThermalPID(
        std::make_unique<ControllerMock>("Stepwise_Temp_CPU0", zone.get()));
    zone->addThermalPID(
        std::make_unique<ControllerMock>("Linear_Other", zone.get()));

    zone->addSetPoint(1500, "Linear_Temp_CPU0");
    zone->addSetPoint(2000, "Stepwise_Temp_CPU0");

    zone->determineMaxSetPointRequest();
    EXPECT_EQ(3500, zone->getMaxSetPointRequest());
    EXPECT_EQ("Linear_Temp_CPU0 + Stepwise_Temp_CPU0", zone->leader());
}

TEST_F(PidZoneSetpointFailsafeTest, RpmCeilingLimitsMaximumSetPoint)
{
    makeZone();
    zone->addSetPoint(5000, "a");
    zone->addRPMCeiling(4000);
    zone->addRPMCeiling(3000);

    zone->determineMaxSetPointRequest();
    EXPECT_EQ(3000, zone->getMaxSetPointRequest());
    EXPECT_EQ("Ceiling", zone->leader());

    zone->clearRPMCeilings();
    zone->clearSetPoints();
    zone->addSetPoint(5000, "a");
    zone->determineMaxSetPointRequest();
    EXPECT_EQ(5000, zone->getMaxSetPointRequest());
    EXPECT_EQ("a", zone->leader());
}

TEST_F(PidZoneSetpointFailsafeTest, CeilingAboveMaxDoesNotChangeMax)
{
    makeZone();
    zone->addSetPoint(2000, "a");
    zone->addRPMCeiling(9000);

    zone->determineMaxSetPointRequest();
    EXPECT_EQ(2000, zone->getMaxSetPointRequest());
    EXPECT_EQ("a", zone->leader());
}

TEST_F(PidZoneSetpointFailsafeTest, BelowMinimumReportsMinimumLeader)
{
    makeZone();
    zone->addSetPoint(500, "a");
    zone->determineMaxSetPointRequest();
    EXPECT_EQ(minThermalOutput, zone->getMaxSetPointRequest());
    EXPECT_EQ("Minimum", zone->leader());
}

TEST_F(PidZoneSetpointFailsafeTest, TuningModeWithoutFilesKeepsSetPoint)
{
    makeZone();
    tuningEnabled = true;
    zone->addSetPoint(3000, "a");
    zone->determineMaxSetPointRequest();
    EXPECT_EQ(3000, zone->getMaxSetPointRequest());
}

TEST_F(PidZoneSetpointFailsafeTest, ForceFailSafeToggles)
{
    makeZone();
    EXPECT_FALSE(zone->getFailSafeMode());
    EXPECT_TRUE(zone->forceFailSafe(true));
    EXPECT_TRUE(zone->getFailSafeMode());
    EXPECT_TRUE(zone->failSafe());
    EXPECT_TRUE(zone->forceFailSafe(false));
    EXPECT_FALSE(zone->getFailSafeMode());
}

TEST_F(PidZoneSetpointFailsafeTest, MissingAcceptableSensorDoesNotEnterFailSafe)
{
    makeZone();
    zone->addThermalInput("t1", true);
    zone->markSensorMissing("t1", "gone");
    EXPECT_FALSE(zone->getFailSafeMode());
    EXPECT_TRUE(zone->getFailSafeSensors().empty());

    zone->addFanInput("fan1", true);
    zone->markSensorMissing("fan1", "gone");
    EXPECT_FALSE(zone->getFailSafeMode());
}

TEST_F(PidZoneSetpointFailsafeTest, SensorFailSafePercentUsesMaxOfUpdates)
{
    makeZone();
    debugEnabled = true;

    zone->addPidFailSafePercent({"t1"}, 40);
    zone->addPidFailSafePercent({"t1"}, 60);
    zone->addPidFailSafePercent({"t1"}, 30);

    zone->markSensorMissing("t1", "bad");
    auto sensors = zone->getFailSafeSensors();
    ASSERT_EQ(1u, sensors.size());
    EXPECT_EQ("bad", sensors["t1"].first);
    EXPECT_EQ(60, sensors["t1"].second);
    EXPECT_EQ(60, zone->getFailSafePercent());

    // A sensor with no configured percentage uses the zone percentage
    zone->markSensorMissing("t2", "bad2");
    EXPECT_EQ(failSafePercent, zone->getFailSafeSensors()["t2"].second);
}

TEST_F(PidZoneSetpointFailsafeTest, ZoneFailSafePercentWhenNoFailures)
{
    makeZone();
    EXPECT_EQ(failSafePercent, zone->getFailSafePercent());
}

TEST_F(PidZoneSetpointFailsafeTest,
       ZeroPercentFailSafeSensorFallsBackToZonePercent)
{
    failSafePercent = 0;
    makeZone();
    zone->markSensorMissing("t1", "bad");
    ASSERT_EQ(1u, zone->getFailSafeSensors().size());
    EXPECT_EQ(0, zone->getFailSafeSensors()["t1"].second);
    EXPECT_EQ(0, zone->getFailSafePercent());
}

TEST_F(PidZoneSetpointFailsafeTest, ThermalInputsAreDeduplicated)
{
    makeZone();
    zone->addThermalInput("t1", false);
    zone->addThermalInput("t1", false);
    zone->addThermalInput("t2", false);
    EXPECT_EQ((std::vector<std::string>{"t1", "t2"}), zone->getSensorNames());
}

TEST_F(PidZoneSetpointFailsafeTest, InitializeCacheStartsFailSafeWithNaN)
{
    makeZone();
    zone->addFanInput("fan1", false);
    zone->addThermalInput("t1", false);
    zone->initializeCache();

    EXPECT_TRUE(zone->getFailSafeMode());
    EXPECT_EQ(2u, zone->getFailSafeSensors().size());

    ValueCacheEntry e = zone->getCachedValues("fan1");
    EXPECT_TRUE(std::isnan(e.scaled));
    EXPECT_TRUE(std::isnan(e.unscaled));
    EXPECT_TRUE(std::isnan(zone->getCachedValue("t1")));

    zone->setOutputCache("fan1", {0.5, 1500.0});
    zone->dumpCache();

    EXPECT_THROW(zone->getCachedValue("unknown"), std::out_of_range);
}

TEST_F(PidZoneSetpointFailsafeTest, ManualModeRestoresRedundantWrite)
{
    makeZone();
    zone->setManualMode(true);
    EXPECT_TRUE(zone->getManualMode());
    EXPECT_FALSE(zone->getRedundantWrite());
    zone->setManualMode(false);
    EXPECT_FALSE(zone->getManualMode());
    EXPECT_TRUE(zone->getRedundantWrite());
}

TEST_F(PidZoneSetpointFailsafeTest, AddPidControlProcessAllTypes)
{
    makeZone();
    auto bus_mock_enable = sdbusplus::get_mocked_new(&sdbus_mock_enable);

    for (const std::string type :
         {"temp", "margin", "power", "powersum", "other"})
    {
        std::string path =
            "/xyz/openbmc_project/settings/fanctrl/zone3/" + type;
        zone->addPidControlProcess(type, type, 10.0, bus_mock_enable, path,
                                   true);
        EXPECT_TRUE(zone->isPidProcessEnabled(type));
    }
}

TEST_F(PidZoneSetpointFailsafeTest,
       UpdateThermalPowerDebugInterfaceEmitsProperties)
{
    makeZone();
    auto bus_mock_enable = sdbusplus::get_mocked_new(&sdbus_mock_enable);
    std::string path = "/xyz/openbmc_project/settings/fanctrl/zone3/pid1";
    zone->addPidControlProcess("pid1", "temp", 10.0, bus_mock_enable, path,
                               true);

    int emitted = 0;
    EXPECT_CALL(sdbus_mock_enable,
                sd_bus_emit_properties_changed_strv(IsNull(), StrEq(path), _,
                                                    ::testing::NotNull()))
        .WillRepeatedly([&](sd_bus*, const char*, const char*, const char**) {
            ++emitted;
            return 0;
        });

    // Empty leader updates only the output
    zone->updateThermalPowerDebugInterface("pid1", "", 1.0, 42.0);
    EXPECT_EQ(1, emitted);

    // Non-empty leader updates leader and input
    zone->updateThermalPowerDebugInterface("pid1", "cpu0", 55.0, 0.0);
    EXPECT_EQ(3, emitted);
}

TEST_F(PidZoneSetpointFailsafeTest, ProcessThermalsAndGetSensor)
{
    makeZone();
    SensorMock* s = addSensor("temp9", 1);
    EXPECT_EQ(s, zone->getSensor("temp9"));
    EXPECT_THROW(zone->getSensor("nonexistent"), std::out_of_range);
}

TEST_F(PidZoneSetpointFailsafeTest, LoggingWritesHeaderAndTelemetry)
{
    char tmpl[] = "/tmp/pidzonelogXXXXXX";
    char* dir = mkdtemp(tmpl);
    ASSERT_NE(dir, nullptr);
    std::string dirPath = dir;

    loggingEnabled = true;
    loggingPath = dirPath;

    makeZone();
    SensorMock* fan = addSensor("fan1", 2);
    addSensor("t1", 2);
    zone->addFanInput("fan1", false);
    zone->addThermalInput("t1", false);
    zone->initializeCache();
    zone->initializeLog();

    ReadReturn r;
    r.value = 10.0;
    r.unscaled = 100.0;
    r.updated = std::chrono::steady_clock::now();
    EXPECT_CALL(*fan, read()).WillOnce(Return(r));

    zone->updateFanTelemetry();
    zone->writeLog("\nextra\n");
    zone.reset();

    std::ifstream in(dirPath + "/zone_3.log");
    ASSERT_TRUE(in.good());
    std::stringstream ss;
    ss << in.rdbuf();
    std::string content = ss.str();

    EXPECT_EQ(content.rfind("epoch_ms,setpt,requester,fan1,fan1_raw,"
                            "fan1_pwm,fan1_pwm_raw,t1,t1_raw,failsafe\n",
                            0),
              0u);
    EXPECT_NE(content.find(",10,100,"), std::string::npos);
    EXPECT_NE(content.find("extra\n"), std::string::npos);

    std::filesystem::remove_all(dirPath);
}

namespace
{
// Removes the setpoint files created by a test, even on assertion failure.
struct SetpointFileGuard
{
    static constexpr const char* base = "/etc/thermal.d/setpoint";
    static constexpr const char* zoneFile = "/etc/thermal.d/setpoint.zone3";

    bool usable = false;

    SetpointFileGuard()
    {
        std::error_code ec;
        if (std::filesystem::exists(base, ec) ||
            std::filesystem::exists(zoneFile, ec))
        {
            return;
        }
        std::filesystem::create_directories("/etc/thermal.d", ec);
        std::ofstream probe(base);
        usable = probe.good();
    }

    ~SetpointFileGuard()
    {
        if (usable)
        {
            std::error_code ec;
            std::filesystem::remove(base, ec);
            std::filesystem::remove(zoneFile, ec);
        }
    }

    static void write(const char* path, const std::string& text)
    {
        std::ofstream o(path, std::ios::trunc);
        o << text;
    }
};
} // namespace

TEST_F(PidZoneSetpointFailsafeTest, TuningSetpointFileOverridesMaximum)
{
    SetpointFileGuard g;
    if (!g.usable)
    {
        GTEST_SKIP() << "/etc/thermal.d is not writable";
    }
    makeZone();
    tuningEnabled = true;

    SetpointFileGuard::write(SetpointFileGuard::base, "3000\n");
    zone->addSetPoint(2000, "a");
    zone->determineMaxSetPointRequest();
    EXPECT_EQ(3000, zone->getMaxSetPointRequest());

    // The per-zone file wins over the global one.
    SetpointFileGuard::write(SetpointFileGuard::zoneFile, "3500\n");
    zone->determineMaxSetPointRequest();
    EXPECT_EQ(3500, zone->getMaxSetPointRequest());
}

TEST_F(PidZoneSetpointFailsafeTest, TuningSetpointFileWithBadContentIsIgnored)
{
    SetpointFileGuard g;
    if (!g.usable)
    {
        GTEST_SKIP() << "/etc/thermal.d is not writable";
    }
    makeZone();
    tuningEnabled = true;
    zone->addSetPoint(2000, "a");

    // Not a number, then a PWM-looking value: both are rejected.
    SetpointFileGuard::write(SetpointFileGuard::base, "junk\n");
    zone->determineMaxSetPointRequest();
    EXPECT_EQ(2000, zone->getMaxSetPointRequest());

    SetpointFileGuard::write(SetpointFileGuard::base, "80\n");
    zone->determineMaxSetPointRequest();
    EXPECT_EQ(2000, zone->getMaxSetPointRequest());
}

TEST(AllowThrottleTest, EnforcesMinimumPaceBetweenEvents)
{
    // The function keeps static state that earlier tests may have touched, so
    // start far in the future to guarantee the first event is allowed.
    const auto t0 = std::chrono::steady_clock::now() + std::chrono::hours(1);
    const std::chrono::seconds pace{3};

    EXPECT_TRUE(allowThrottle(t0, pace));
    EXPECT_FALSE(allowThrottle(t0 + std::chrono::seconds(1), pace));
    EXPECT_TRUE(allowThrottle(t0 + std::chrono::seconds(3), pace));
    // The window restarts from the last allowed event.
    EXPECT_FALSE(allowThrottle(t0 + std::chrono::seconds(4), pace));
}

} // namespace
} // namespace pid_control
