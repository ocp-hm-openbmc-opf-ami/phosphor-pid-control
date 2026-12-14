#include "ipmi/dbus_mode.hpp"

#include <ipmid/api-types.hpp>

#include <cstdint>
#include <exception>

#include <gtest/gtest.h>

namespace pid_control::ipmi
{
namespace
{

// The fan-control service is never present on the test bus, so the D-Bus call
// fails and the handler maps it to ccInvalidCommand. When no system bus is
// reachable at all, new_system() throws and the test is skipped.
TEST(DbusZoneControlTest, GetPropertyFailsWhenServiceIsAbsent)
{
    DbusZoneControl control;
    bool value = true;
    try
    {
        EXPECT_EQ(::ipmi::ccInvalidCommand,
                  control.getFanCtrlProperty(1, &value, "Manual"));
        EXPECT_TRUE(value);
    }
    catch (const std::exception& e)
    {
        GTEST_SKIP() << "no system bus: " << e.what();
    }
}

TEST(DbusZoneControlTest, SetPropertyFailsWhenServiceIsAbsent)
{
    DbusZoneControl control;
    try
    {
        EXPECT_EQ(::ipmi::ccInvalidCommand,
                  control.setFanCtrlProperty(1, true, "Manual"));
    }
    catch (const std::exception& e)
    {
        GTEST_SKIP() << "no system bus: " << e.what();
    }
}

} // namespace
} // namespace pid_control::ipmi
