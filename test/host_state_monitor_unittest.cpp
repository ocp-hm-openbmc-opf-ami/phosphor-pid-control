#include "hoststatemonitor.hpp"

#include <systemd/sd-bus.h>

#include <sdbusplus/bus.hpp>
#include <sdbusplus/test/sdbus_mock.hpp>

#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace
{

using ::testing::_;
using ::testing::IsNull;
using ::testing::NotNull;
using ::testing::Return;
using ::testing::StrEq;

// HostStateMonitor is a process-wide singleton bound to the first bus it is
// given, so the mock and bus must outlive every test in this executable.
sdbusplus::SdBusMock& sharedMock()
{
    static sdbusplus::SdBusMock mock;
    return mock;
}

sdbusplus::bus_t& sharedBus()
{
    static sdbusplus::bus_t bus = sdbusplus::get_mocked_new(&sharedMock());
    return bus;
}

TEST(HostStateMonitorTest, InitialStateRunningThenStartStopMonitoring)
{
    auto& mock = sharedMock();

    // Script the Properties.Get reply: variant<string>
    // "...Host.HostState.Running"
    EXPECT_CALL(mock, sd_bus_message_verify_type(IsNull(), 'v', StrEq("s")))
        .WillRepeatedly(Return(1));
    EXPECT_CALL(mock, sd_bus_message_enter_container(IsNull(), 'v', StrEq("s")))
        .WillRepeatedly(Return(0));
    EXPECT_CALL(mock, sd_bus_message_read_basic(IsNull(), 's', NotNull()))
        .WillRepeatedly([]([[maybe_unused]] sd_bus_message* m,
                           [[maybe_unused]] char type, void* p) {
            *static_cast<const char**>(p) =
                "xyz.openbmc_project.State.Host.HostState.Running";
            return 0;
        });
    EXPECT_CALL(mock, sd_bus_message_exit_container(IsNull()))
        .WillRepeatedly(Return(0));

    HostStateMonitor& monitor = HostStateMonitor::getInstance(sharedBus());
    EXPECT_TRUE(monitor.isPowerOn());

    // The singleton is returned on every later call.
    EXPECT_EQ(&monitor, &HostStateMonitor::getInstance(sharedBus()));

    // startMonitoring registers exactly one match; a second call is a no-op.
    EXPECT_CALL(mock, sd_bus_add_match(_, NotNull(), _, _, _))
        .Times(1)
        .WillOnce(Return(0));
    monitor.startMonitoring();
    monitor.startMonitoring();

    // stopMonitoring drops the match and is safe to repeat.
    monitor.stopMonitoring();
    monitor.stopMonitoring();
    EXPECT_TRUE(monitor.isPowerOn());
}

} // namespace
