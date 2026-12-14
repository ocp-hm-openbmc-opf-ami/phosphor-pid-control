#include "conf.hpp"
#include "util.hpp"

#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

TEST(UtilSpliceInputs, NamesOnlyDefaultsToDisabledFlags)
{
    auto r = spliceInputs({"a", "b"}, {}, {});
    ASSERT_EQ(2u, r.size());
    EXPECT_EQ("a", r[0].name);
    EXPECT_FALSE(r[0].convertTempToMargin);
    EXPECT_FALSE(r[0].missingIsAcceptable);
    EXPECT_TRUE(std::isnan(r[0].convertMarginZero));
    EXPECT_EQ("b", r[1].name);
}

TEST(UtilSpliceInputs, MarginsAppliedByIndexAndRemainderIgnored)
{
    auto r = spliceInputs({"a", "b", "c"}, {10.0, 20.0}, {});
    ASSERT_EQ(3u, r.size());
    EXPECT_TRUE(r[0].convertTempToMargin);
    EXPECT_EQ(10.0, r[0].convertMarginZero);
    EXPECT_TRUE(r[1].convertTempToMargin);
    EXPECT_EQ(20.0, r[1].convertMarginZero);
    EXPECT_FALSE(r[2].convertTempToMargin);

    auto extra = spliceInputs({"a"}, {1.0, 2.0, 3.0}, {});
    ASSERT_EQ(1u, extra.size());
    EXPECT_EQ(1.0, extra[0].convertMarginZero);
}

TEST(UtilSpliceInputs, MissingAcceptableMatchedByName)
{
    auto r = spliceInputs({"a", "b"}, {}, {"b", "zzz"});
    ASSERT_EQ(2u, r.size());
    EXPECT_FALSE(r[0].missingIsAcceptable);
    EXPECT_TRUE(r[1].missingIsAcceptable);
}

TEST(UtilSplitNames, RoundTripsNames)
{
    auto inputs = spliceInputs({"x", "y", "z"}, {1.0}, {"y"});
    EXPECT_EQ((std::vector<std::string>{"x", "y", "z"}), splitNames(inputs));
    EXPECT_TRUE(splitNames({}).empty());
}

TEST(UtilDebugPrint, PrintsAllSections)
{
    std::map<std::string, conf::SensorConfig> sensors;
    conf::SensorConfig sc{};
    sc.type = "temp";
    sc.readPath = "/read/path";
    sc.writePath = "/write/path";
    sc.min = 1;
    sc.max = 2;
    sc.timeout = 3;
    sensors["sensorA"] = sc;

    std::map<int64_t, conf::ZoneConfig> zoneDetails;
    conf::ZoneConfig zc{};
    zc.minThermalOutput = 1200.0;
    zc.failsafePercent = 75.0;
    zoneDetails[7] = zc;

    conf::ControllerInfo ci{};
    ci.type = "fan";
    ci.inputs = {{"inA", 5.0, true, false}, {"inB"}};
    ci.setpoint = 42.0;
    ci.pidInfo.ts = 0.5;
    conf::PIDConf pidconf;
    pidconf["pidName"] = ci;
    std::map<int64_t, conf::PIDConf> zones;
    zones[7] = pidconf;

    testing::internal::CaptureStdout();
    debugPrint(sensors, zones, zoneDetails);
    std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("sensor config:"), std::string::npos);
    EXPECT_NE(out.find("sensorA"), std::string::npos);
    EXPECT_NE(out.find("/read/path"), std::string::npos);
    EXPECT_NE(out.find("/write/path"), std::string::npos);
    EXPECT_NE(out.find("ZoneDetailsConfig"), std::string::npos);
    EXPECT_NE(out.find("{1200, 75}"), std::string::npos);
    EXPECT_NE(out.find("ZoneConfig"), std::string::npos);
    EXPECT_NE(out.find("pidName"), std::string::npos);
    // Only the input converting temperature to margin shows its zero point
    EXPECT_NE(out.find("inA[5]"), std::string::npos);
    EXPECT_EQ(out.find("inB["), std::string::npos);
    EXPECT_NE(out.find("inB"), std::string::npos);
}

TEST(UtilDebugPrint, EmptyConfigsPrintOnlyHeaders)
{
    testing::internal::CaptureStdout();
    debugPrint({}, {}, {});
    std::string out = testing::internal::GetCapturedStdout();
    EXPECT_NE(out.find("sensor config:"), std::string::npos);
    EXPECT_NE(out.find("ZoneDetailsConfig"), std::string::npos);
    EXPECT_NE(out.find("ZoneConfig"), std::string::npos);
    EXPECT_EQ(out.find("pidName"), std::string::npos);
}

} // namespace
} // namespace pid_control
