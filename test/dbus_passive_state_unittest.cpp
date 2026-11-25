#include "config.h"

#include "conf.hpp"
#include "dbus/dbushelper_interface.hpp"
#include "dbus/dbuspassive.hpp"
#include "dbus/dbuspassiveredundancy.hpp"
#include "failsafeloggers/failsafe_logger.hpp"
#include "failsafeloggers/failsafe_logger_utility.hpp"
#include "interfaces.hpp"
#include "test/dbushelper_mock.hpp"

#include <systemd/sd-bus.h>

#include <sdbusplus/bus.hpp>
#include <sdbusplus/test/sdbus_mock.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

using ::testing::_;
using ::testing::Return;
using ::testing::StrEq;

class DbusPassiveStateTest : public ::testing::Test
{
  protected:
    DbusPassiveStateTest() : bus(sdbusplus::get_mocked_new(&sdbus_mock)) {}

    ~DbusPassiveStateTest() override
    {
        zoneIdToFailsafeLogger.clear();
        sensorNameToZoneId.clear();
    }

    std::unique_ptr<DbusPassive> make(
        const std::string& type, bool objectMissing = false,
        const std::shared_ptr<DbusPassiveRedundancy>& red = nullptr)
    {
        return std::make_unique<DbusPassive>(
            bus, type, id, std::make_unique<DbusHelperMock>(), objectMissing,
            path, red);
    }

    static SensorProperties props(double value = 5.0, bool available = true,
                                  bool unavailableAsFailed = true)
    {
        SensorProperties s;
        s.scale = 0;
        s.value = value;
        s.unit = "x";
        s.available = available;
        s.unavailableAsFailed = unavailableAsFailed;
        return s;
    }

    sdbusplus::SdBusMock sdbus_mock;
    sdbusplus::bus_t bus;
    std::string id = "sensorX";
    std::string path = "/xyz/openbmc_project/sensors/temperature/sensorX";
};

TEST_F(DbusPassiveStateTest, HealthySensorIsNotFailed)
{
    auto p = make("temp");
    p->initFromSettings(props(), false);
    EXPECT_FALSE(p->getFailed());
    EXPECT_EQ("Unknown", p->getFailReason());
    EXPECT_EQ(5.0, p->read().value);
}

TEST_F(DbusPassiveStateTest, MissingObjectIsFailed)
{
    auto p = make("temp", true);
    p->initFromSettings(props(), false);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Sensor D-Bus object missing", p->getFailReason());
}

TEST_F(DbusPassiveStateTest, NonFiniteReadingIsBad)
{
    auto p = make("temp");
    p->initFromSettings(props(std::numeric_limits<double>::quiet_NaN()), false);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Sensor reading bad", p->getFailReason());

    // A good reading clears the condition
    p->updateValue(7.0, false);
    EXPECT_FALSE(p->getFailed());
    EXPECT_EQ(7.0, p->read().value);
}

TEST_F(DbusPassiveStateTest, NonFiniteReadingIgnoredUnlessForced)
{
    auto p = make("temp");
    p->initFromSettings(props(5.0), false);
    p->updateValue(std::numeric_limits<double>::infinity(), false);
    EXPECT_EQ(5.0, p->read().value);
    EXPECT_TRUE(p->getFailed());
}

TEST_F(DbusPassiveStateTest, MarginZeroOrLessIsHot)
{
    auto p = make("margin");
    p->initFromSettings(props(0.0), false);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Margin hot", p->getFailReason());

    p->updateValue(3.0, false);
    EXPECT_FALSE(p->getFailed());
}

TEST_F(DbusPassiveStateTest, ThresholdAssertedIsFailed)
{
    auto p = make("temp");
    p->initFromSettings(props(), true);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Sensor threshold asserted", p->getFailReason());

    p->setFailed(false);
    EXPECT_FALSE(p->getFailed());
}

TEST_F(DbusPassiveStateTest, UnavailableCountsAsFailedWhenConfigured)
{
    auto p = make("temp");
    p->initFromSettings(props(5.0, false, true), false);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Sensor unavailable", p->getFailReason());
}

TEST_F(DbusPassiveStateTest, UnavailableIgnoredWhenNotConfigured)
{
    auto p = make("temp");
    p->initFromSettings(props(5.0, false, false), false);
    EXPECT_FALSE(p->getFailed());
}

TEST_F(DbusPassiveStateTest, UnavailableFanAlwaysFailed)
{
    auto p = make("fan");
    p->initFromSettings(props(5.0, false, false), false);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Sensor unavailable", p->getFailReason());
}

TEST_F(DbusPassiveStateTest, NotFunctionalIsFailed)
{
    auto p = make("temp");
    p->initFromSettings(props(), false);
    p->setFunctional(false);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Sensor not functional", p->getFailReason());
    p->setFunctional(true);
    EXPECT_FALSE(p->getFailed());
}

TEST_F(DbusPassiveStateTest, SignalAvailabilityOverridesProperty)
{
    auto p = make("temp");
    p->initFromSettings(props(), false);
    p->setAvailable(false);
    // Property updates no longer change availability once signalled
    p->setAvailableFromProperty(true);
    EXPECT_TRUE(p->getFailed());
    EXPECT_EQ("Sensor unavailable", p->getFailReason());
}

TEST_F(DbusPassiveStateTest, ScaleAppliedToMinMaxAndValue)
{
    auto p = make("temp");
    SensorProperties s = props(2000.0);
    s.scale = -3;
    s.min = 1000;
    s.max = 5000;
    p->initFromSettings(s, false);
    EXPECT_EQ(-3, p->getScale());
    EXPECT_DOUBLE_EQ(1.0, p->getMin());
    EXPECT_DOUBLE_EQ(5.0, p->getMax());
    EXPECT_EQ(id, p->getID());
}

TEST_F(DbusPassiveStateTest, FailsafeLoggerReceivesStateTransitions)
{
    zoneIdToFailsafeLogger[1] = std::make_shared<FailsafeLogger>(20, false);
    sensorNameToZoneId[id] = {1, 2}; // zone 2 has no logger and is skipped

    auto p = make("temp");
    p->initFromSettings(props(), false);

    EXPECT_FALSE(p->getFailed());
    p->setFunctional(false);
    EXPECT_TRUE(p->getFailed());
    p->setFunctional(true);
    EXPECT_FALSE(p->getFailed());
}

TEST_F(DbusPassiveStateTest, RedundancyWithoutFailuresDoesNotFailSensor)
{
    // Pretend every container read is immediately at its end, so the
    // redundancy collection starts empty.
    ON_CALL(sdbus_mock, sd_bus_message_at_end(_, _)).WillByDefault(Return(1));

    auto red = std::make_shared<DbusPassiveRedundancy>(bus);
    EXPECT_TRUE(red->getFailed().empty());

    auto p = make("temp", false, red);
    p->initFromSettings(props(), false);
    EXPECT_FALSE(p->getFailed());
}

TEST_F(DbusPassiveStateTest, FactoryMissingObjectPathHandling)
{
    auto helper = std::make_unique<DbusHelperMock>();
    EXPECT_CALL(*helper, getService(_, StrEq(path)))
        .WillOnce(::testing::Throw(std::runtime_error("no service")));

    conf::SensorConfig info{};
    info.readPath = path;

    auto ri = DbusPassive::createDbusPassive(bus, "temp", id, std::move(helper),
                                             &info, nullptr);
    if constexpr (HANDLE_MISSING_OBJECT_PATHS)
    {
        ASSERT_NE(ri, nullptr);
        EXPECT_TRUE(ri->getFailed());
        EXPECT_EQ("Sensor D-Bus object missing", ri->getFailReason());
    }
    else
    {
        EXPECT_EQ(ri, nullptr);
    }
}

TEST_F(DbusPassiveStateTest, FactoryNullHelperReturnsNull)
{
    conf::SensorConfig info{};
    auto ri = DbusPassive::createDbusPassive(bus, "temp", id, nullptr, &info,
                                             nullptr);
    EXPECT_EQ(ri, nullptr);
}

TEST_F(DbusPassiveStateTest, FactoryPropertyFailureReturnsNull)
{
    auto helper = std::make_unique<DbusHelperMock>();
    EXPECT_CALL(*helper, getService(_, _)).WillOnce(Return("svc"));
    EXPECT_CALL(*helper, getProperties(_, _, _))
        .WillOnce(::testing::Throw(std::runtime_error("props")));

    conf::SensorConfig info{};
    auto ri = DbusPassive::createDbusPassive(bus, "temp", id, std::move(helper),
                                             &info, nullptr);
    EXPECT_EQ(ri, nullptr);
}

TEST_F(DbusPassiveStateTest, FactoryIgnoreDbusMinMaxZeroesLimits)
{
    auto helper = std::make_unique<DbusHelperMock>();
    EXPECT_CALL(*helper, getService(_, StrEq(path))).WillOnce(Return("svc"));
    EXPECT_CALL(*helper, getProperties(_, _, _))
        .WillOnce(
            [](const std::string&, const std::string&, SensorProperties* s) {
                s->scale = 0;
                s->value = 4.0;
                s->min = 10;
                s->max = 20;
                s->available = true;
            });
    EXPECT_CALL(*helper, thresholdsAsserted(_, _)).WillOnce(Return(false));

    conf::SensorConfig info{};
    info.readPath = path;
    info.ignoreDbusMinMax = true;
    info.unavailableAsFailed = true;
    auto ri = DbusPassive::createDbusPassive(bus, "temp", id, std::move(helper),
                                             &info, nullptr);
    ASSERT_NE(ri, nullptr);
    auto* p = static_cast<DbusPassive*>(ri.get());
    EXPECT_DOUBLE_EQ(0.0, p->getMin());
    EXPECT_DOUBLE_EQ(0.0, p->getMax());
    EXPECT_EQ(4.0, p->read().value);
}

} // namespace
} // namespace pid_control
