#include "hoststatemonitor.hpp"
#include "interfaces.hpp"
#include "sensors/pluggable.hpp"
#include "test/readinterface_mock.hpp"
#include "test/writeinterface_mock.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

TEST(PluggableSensorTest, BoringConstructorTest)
{
    // Build a boring Pluggable Sensor.

    int64_t min = 0;
    int64_t max = 255;

    std::unique_ptr<ReadInterface> ri = std::make_unique<ReadInterfaceMock>();
    std::unique_ptr<WriteInterface> wi =
        std::make_unique<WriteInterfaceMock>(min, max);

    std::string name = "name";
    int64_t timeout = 1;

    PluggableSensor p(name, timeout, std::move(ri), std::move(wi));
    // Successfully created it.
}

TEST(PluggableSensorTest, TryReadingTest)
{
    // Verify calling read, calls the ReadInterface.

    int64_t min = 0;
    int64_t max = 255;

    std::unique_ptr<ReadInterface> ri = std::make_unique<ReadInterfaceMock>();
    std::unique_ptr<WriteInterface> wi =
        std::make_unique<WriteInterfaceMock>(min, max);

    std::string name = "name";
    int64_t timeout = 1;

    ReadInterfaceMock* rip = reinterpret_cast<ReadInterfaceMock*>(ri.get());

    PluggableSensor p(name, timeout, std::move(ri), std::move(wi));

    ReadReturn r;
    r.value = 0.1;
    r.updated = std::chrono::steady_clock::now();

    EXPECT_CALL(*rip, read()).WillOnce([&](void) { return r; });

    // TODO(venture): Implement comparison operator for ReadReturn.
    ReadReturn v = p.read();
    EXPECT_EQ(r.value, v.value);
    EXPECT_EQ(r.updated, v.updated);
}

TEST(PluggableSensorTest, TryWritingTest)
{
    // Verify calling write, calls the WriteInterface.

    int64_t min = 0;
    int64_t max = 255;

    std::unique_ptr<ReadInterface> ri = std::make_unique<ReadInterfaceMock>();
    std::unique_ptr<WriteInterface> wi =
        std::make_unique<WriteInterfaceMock>(min, max);

    std::string name = "name";
    int64_t timeout = 1;

    WriteInterfaceMock* wip = reinterpret_cast<WriteInterfaceMock*>(wi.get());

    PluggableSensor p(name, timeout, std::move(ri), std::move(wi));

    double value = 0.303;

    EXPECT_CALL(*wip, write(value));
    p.write(value);
}

TEST(PluggableSensorTest, ForcedWriteForwardsToWriteInterface)
{
    // The default 3-argument WriteInterface::write forwards to write(value).
    std::unique_ptr<ReadInterface> ri = std::make_unique<ReadInterfaceMock>();
    std::unique_ptr<WriteInterface> wi =
        std::make_unique<WriteInterfaceMock>(0, 255);
    WriteInterfaceMock* wip = reinterpret_cast<WriteInterfaceMock*>(wi.get());

    PluggableSensor p("name", 1, std::move(ri), std::move(wi));

    int64_t written = -1;
    EXPECT_CALL(*wip, write(0.75));
    p.write(0.75, true, &written);
}

TEST(PluggableSensorTest, GetFailedDefaultsToFalse)
{
    std::unique_ptr<ReadInterface> ri = std::make_unique<ReadInterfaceMock>();
    std::unique_ptr<WriteInterface> wi =
        std::make_unique<WriteInterfaceMock>(0, 255);

    PluggableSensor p("name", 1, std::move(ri), std::move(wi));
    EXPECT_FALSE(p.getFailed());
}

TEST(PluggableSensorTest, GetFailReasonComesFromReader)
{
    std::unique_ptr<ReadInterface> ri = std::make_unique<ReadInterfaceMock>();
    std::unique_ptr<WriteInterface> wi =
        std::make_unique<WriteInterfaceMock>(0, 255);

    PluggableSensor p("name", 1, std::move(ri), std::move(wi));
    EXPECT_EQ("Unimplemented", p.getFailReason());
}

class FailingReader : public ReadInterface
{
  public:
    ReadReturn read() override
    {
        return ReadReturn{};
    }
    bool getFailed() const override
    {
        return true;
    }
    std::string getFailReason() const override
    {
        return "reader failed";
    }
};

TEST(PluggableSensorTest, FailedReaderIsReportedWhenHostOffNotIgnored)
{
    PluggableSensor p("name", 1, std::make_unique<FailingReader>(),
                      std::make_unique<WriteInterfaceMock>(0, 255), false);
    EXPECT_TRUE(p.getFailed());
    EXPECT_EQ("reader failed", p.getFailReason());
}

TEST(PluggableSensorTest, FailedReaderIgnoredOnlyWhileHostIsOff)
{
    PluggableSensor p("name", 1, std::make_unique<FailingReader>(),
                      std::make_unique<WriteInterfaceMock>(0, 255), true);
    try
    {
        auto& host = HostStateMonitor::getInstance();
        EXPECT_EQ(host.isPowerOn(), p.getFailed());
    }
    catch (const std::exception&)
    {
        GTEST_SKIP() << "no default D-Bus available";
    }
}

} // namespace
} // namespace pid_control
