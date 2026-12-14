#include "sensors/sensor.hpp"

#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

// Overrides only the pure virtuals so the base-class defaults are exercised.
class MinimalSensor : public Sensor
{
  public:
    using Sensor::Sensor;
    using Sensor::write;

    ReadReturn read(void) override
    {
        return ReadReturn{};
    }

    void write(double value) override
    {
        lastWritten = value;
        writes++;
    }

    double lastWritten = -1;
    int writes = 0;
};

TEST(SensorBaseTest, DefaultTimeoutDependsOnType)
{
    EXPECT_EQ(0, Sensor::getDefaultTimeout("fan"));
    EXPECT_EQ(2, Sensor::getDefaultTimeout("temp"));
    EXPECT_EQ(2, Sensor::getDefaultTimeout("margin"));
}

TEST(SensorBaseTest, AccessorsReturnConstructorValues)
{
    MinimalSensor s("name1", 9, true);
    EXPECT_EQ("name1", s.getName());
    EXPECT_EQ(9, s.getTimeout());
    EXPECT_TRUE(s.getIgnoreFailIfHostOff());

    MinimalSensor d("name2", 1);
    EXPECT_FALSE(d.getIgnoreFailIfHostOff());
}

TEST(SensorBaseTest, DefaultFailureStateAndReason)
{
    MinimalSensor s("s", 0);
    EXPECT_FALSE(s.getFailed());
    EXPECT_EQ("Unimplemented", s.getFailReason());
}

TEST(SensorBaseTest, ForcedWriteDelegatesToPlainWrite)
{
    MinimalSensor s("s", 0);
    int64_t written = 0;
    s.write(42.5, true, &written);
    EXPECT_EQ(1, s.writes);
    EXPECT_DOUBLE_EQ(42.5, s.lastWritten);
}

TEST(SensorBaseTest, FailedSensorReportsFailure)
{
    FailedSensor f("bad", 3);
    EXPECT_TRUE(f.getFailed());
    EXPECT_EQ("Unimplemented", f.getFailReason());
    EXPECT_EQ("bad", f.getName());
    EXPECT_EQ(3, f.getTimeout());
    f.write(10.0);
    ReadReturn r = f.read();
    EXPECT_TRUE(std::isnan(r.value));
}

} // namespace
} // namespace pid_control
