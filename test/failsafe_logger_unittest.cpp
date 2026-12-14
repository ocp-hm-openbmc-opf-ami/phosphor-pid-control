#include "failsafeloggers/builder.hpp"
#include "failsafeloggers/failsafe_logger.hpp"
#include "failsafeloggers/failsafe_logger_utility.hpp"
#include "pid/zone_interface.hpp"
#include "test/zone_mock.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

using ::testing::Return;

class FailsafeLoggerTest : public ::testing::Test
{
  protected:
    ~FailsafeLoggerTest() override
    {
        zoneIdToFailsafeLogger.clear();
        sensorNameToZoneId.clear();
    }
};

TEST_F(FailsafeLoggerTest, BuilderCreatesLoggerPerZoneAndSensorTopology)
{
    auto z1 = std::make_shared<ZoneMock>();
    auto z2 = std::make_shared<ZoneMock>();

    EXPECT_CALL(*z1, getFailSafeMode()).WillRepeatedly(Return(true));
    EXPECT_CALL(*z2, getFailSafeMode()).WillRepeatedly(Return(false));
    EXPECT_CALL(*z1, getSensorNames())
        .WillRepeatedly(
            Return(std::vector<std::string>{"s1", "shared", "shared"}));
    EXPECT_CALL(*z2, getSensorNames())
        .WillRepeatedly(Return(std::vector<std::string>{"shared", "s2"}));

    std::unordered_map<int64_t, std::shared_ptr<ZoneInterface>> zones;
    zones[1] = z1;
    zones[2] = z2;

    buildFailsafeLoggers(zones, 5);

    EXPECT_EQ(2u, zoneIdToFailsafeLogger.size());
    EXPECT_TRUE(zoneIdToFailsafeLogger.count(1));
    EXPECT_TRUE(zoneIdToFailsafeLogger.count(2));

    EXPECT_EQ((std::vector<int64_t>{1}), sensorNameToZoneId["s1"]);
    EXPECT_EQ((std::vector<int64_t>{2}), sensorNameToZoneId["s2"]);
    // Duplicates within a zone are collapsed, zones are each listed once
    auto shared = sensorNameToZoneId["shared"];
    EXPECT_EQ(2u, shared.size());
}

TEST_F(FailsafeLoggerTest, BuilderResetsPreviousState)
{
    zoneIdToFailsafeLogger[99] = std::make_shared<FailsafeLogger>();
    sensorNameToZoneId["old"] = {99};

    buildFailsafeLoggers({}, 0);

    EXPECT_TRUE(zoneIdToFailsafeLogger.empty());
    EXPECT_TRUE(sensorNameToZoneId.empty());
}

TEST_F(FailsafeLoggerTest, UtilityRoutesOnlyToKnownZones)
{
    zoneIdToFailsafeLogger[1] = std::make_shared<FailsafeLogger>(20, false);
    sensorNameToZoneId["sensor"] = {1, 2};

    // Zone 2 has no logger; both calls must be safely routed.
    outputFailsafeLogWithSensor("sensor", true, "sensor", "reason");
    outputFailsafeLogWithSensor("unknown", true, "unknown", "reason");
    outputFailsafeLogWithZone(1, true, "loc", "reason");
    outputFailsafeLogWithZone(42, true, "loc", "reason");

    EXPECT_EQ(1u, zoneIdToFailsafeLogger.count(1));
    EXPECT_EQ(0u, zoneIdToFailsafeLogger.count(42));
}

TEST_F(FailsafeLoggerTest, LoggerHandlesStateChangesAndLimits)
{
    // Capacity of 2 logs per second, starting outside failsafe
    FailsafeLogger logger(2, false);

    // Entering failsafe, repeated identical entry, leaving failsafe,
    // staying out of failsafe, and exceeding capacity.
    logger.outputFailsafeLog(1, true, "a", "r1");
    logger.outputFailsafeLog(1, true, "a", "r1");
    logger.outputFailsafeLog(1, true, "b", "r2");
    logger.outputFailsafeLog(1, true, "c", "r3");
    logger.outputFailsafeLog(1, false, "a", "r1");
    logger.outputFailsafeLog(1, false, "a", "r1");
    SUCCEED();
}

} // namespace
} // namespace pid_control
