#include "hoststatemonitor.hpp"
#include "interfaces.hpp"
#include "sensors/host.hpp"
#include "sensors/sensor.hpp"
#include "test/helpers.hpp"

#include <systemd/sd-bus.h>

#include <sdbusplus/test/sdbus_mock.hpp>
#include <xyz/openbmc_project/Sensor/Value/common.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

using SensorValue = sdbusplus::common::xyz::openbmc_project::sensor::Value;

using ::testing::IsNull;
using ::testing::Return;
using ::testing::StrEq;

TEST(HostSensorTest, BoringConstructorTest)
{
    // WARN: The host sensor is not presently meant to be created this way,
    // TODO: Can I move the constructor into private?
}

TEST(HostSensorTest, CreateHostTempSensorTest)
{
    // The normal case for this sensor is to be a temperature sensor, where
    // the value is treated as a margin sensor.

    sdbusplus::SdBusMock sdbus_mock;
    auto bus_mock = sdbusplus::get_mocked_new(&sdbus_mock);
    std::string name = "fleeting0";
    int64_t timeout = 1;
    const char* objPath = "/asdf/asdf0";
    bool defer = false;

    std::vector<std::string> properties = {};
    double d;

    // The createTemp updates all the properties, however, only Scale is set
    // to non-default.
    SetupDbusObject(&sdbus_mock, defer, objPath, SensorValue::interface,
                    properties, &d);

    // This is called during object destruction.
    EXPECT_CALL(sdbus_mock,
                sd_bus_emit_object_removed(IsNull(), StrEq(objPath)))
        .WillOnce(Return(0));

    std::unique_ptr<Sensor> s =
        HostSensor::createTemp(name, timeout, bus_mock, objPath, defer);
}

TEST(HostSensorTest, VerifyWriteThenReadMatches)
{
    // Verify that when value is updated, the information matches
    // what we expect when read back.

    sdbusplus::SdBusMock sdbus_mock;
    auto bus_mock = sdbusplus::get_mocked_new(&sdbus_mock);
    std::string name = "fleeting0";
    int64_t timeout = 1;
    const char* objPath = "/asdf/asdf0";
    bool defer = false;

    std::vector<std::string> properties = {};
    double d;

    SetupDbusObject(&sdbus_mock, defer, objPath, SensorValue::interface,
                    properties, &d);

    EXPECT_CALL(sdbus_mock,
                sd_bus_emit_object_removed(IsNull(), StrEq(objPath)))
        .WillOnce(Return(0));

    std::unique_ptr<Sensor> s =
        HostSensor::createTemp(name, timeout, bus_mock, objPath, defer);

    // Value is updated from dbus calls only (normally).
    HostSensor* hs = static_cast<HostSensor*>(s.get());
    double new_value = 2;

    ReadReturn r = hs->read();
    EXPECT_EQ(r.value, 0);

    EXPECT_CALL(sdbus_mock, sd_bus_emit_properties_changed_strv(
                                IsNull(), StrEq(objPath),
                                StrEq(SensorValue::interface), NotNull()))
        .WillOnce(
            [=]([[maybe_unused]] sd_bus* bus, [[maybe_unused]] const char* path,
                [[maybe_unused]] const char* interface, const char** names) {
                EXPECT_STREQ("Value", names[0]);
                return 0;
            });

    std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();

    hs->value(new_value);
    r = hs->read();
    EXPECT_EQ(r.value, new_value);

    auto duration =
        std::chrono::duration_cast<std::chrono::seconds>(t1 - r.updated)
            .count();

    // Verify it was updated within the last second.
    EXPECT_TRUE(duration < 1);
}

TEST(HostSensorTest, GetFailedFalseForFiniteValue)
{
    sdbusplus::SdBusMock sdbus_mock;
    auto bus_mock = sdbusplus::get_mocked_new(&sdbus_mock);
    const char* objPath = "/asdf/asdf0";
    std::vector<std::string> properties = {};
    double d;

    SetupDbusObject(&sdbus_mock, false, objPath, SensorValue::interface,
                    properties, &d);
    EXPECT_CALL(sdbus_mock,
                sd_bus_emit_object_removed(IsNull(), StrEq(objPath)))
        .WillOnce(Return(0));

    std::unique_ptr<Sensor> s =
        HostSensor::createTemp("fleeting0", 1, bus_mock, objPath, false);
    EXPECT_FALSE(s->getFailed());
}

TEST(HostSensorTest, GetFailedTrueForNonFiniteValue)
{
    sdbusplus::SdBusMock sdbus_mock;
    auto bus_mock = sdbusplus::get_mocked_new(&sdbus_mock);
    const char* objPath = "/asdf/asdf0";
    std::vector<std::string> properties = {};
    double d;

    SetupDbusObject(&sdbus_mock, false, objPath, SensorValue::interface,
                    properties, &d);
    EXPECT_CALL(sdbus_mock,
                sd_bus_emit_object_removed(IsNull(), StrEq(objPath)))
        .WillOnce(Return(0));

    std::unique_ptr<Sensor> s =
        HostSensor::createTemp("fleeting0", 1, bus_mock, objPath, false);
    HostSensor* hs = static_cast<HostSensor*>(s.get());
    hs->value(std::numeric_limits<double>::quiet_NaN());
    EXPECT_TRUE(s->getFailed());
}

TEST(HostSensorTest, NonFiniteValueIgnoredOnlyWhileHostIsOff)
{
    sdbusplus::SdBusMock sdbus_mock;
    auto bus_mock = sdbusplus::get_mocked_new(&sdbus_mock);
    const char* objPath = "/asdf/asdf0";
    std::vector<std::string> properties = {};
    double d;

    SetupDbusObject(&sdbus_mock, false, objPath, SensorValue::interface,
                    properties, &d);
    EXPECT_CALL(sdbus_mock,
                sd_bus_emit_object_removed(IsNull(), StrEq(objPath)))
        .WillOnce(Return(0));

    std::unique_ptr<Sensor> s =
        HostSensor::createTemp("fleeting0", 1, bus_mock, objPath, false, true);
    HostSensor* hs = static_cast<HostSensor*>(s.get());
    hs->value(std::numeric_limits<double>::quiet_NaN());
    try
    {
        EXPECT_EQ(HostStateMonitor::getInstance().isPowerOn(), s->getFailed());
    }
    catch (const std::exception&)
    {
        GTEST_SKIP() << "no default D-Bus available";
    }
}

TEST(HostSensorTest, WriteIsNotImplemented)
{
    sdbusplus::SdBusMock sdbus_mock;
    auto bus_mock = sdbusplus::get_mocked_new(&sdbus_mock);
    const char* objPath = "/asdf/asdf0";
    std::vector<std::string> properties = {};
    double d;

    SetupDbusObject(&sdbus_mock, false, objPath, SensorValue::interface,
                    properties, &d);
    EXPECT_CALL(sdbus_mock,
                sd_bus_emit_object_removed(IsNull(), StrEq(objPath)))
        .WillOnce(Return(0));

    std::unique_ptr<Sensor> s =
        HostSensor::createTemp("fleeting0", 1, bus_mock, objPath, false);
    EXPECT_THROW(s->write(1.0), std::runtime_error);
}

} // namespace
} // namespace pid_control
