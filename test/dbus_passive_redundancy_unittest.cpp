#include "dbus/dbuspassiveredundancy.hpp"

#include <systemd/sd-bus.h>

#include <sdbusplus/bus.hpp>
#include <sdbusplus/test/sdbus_mock.hpp>
#include <xyz/openbmc_project/Control/FanRedundancy/common.hpp>

#include <cerrno>
#include <deque>
#include <set>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

using ::testing::_;
using ::testing::NiceMock;
using ::testing::Return;

class RedundancyTest : public ::testing::Test
{
  protected:
    RedundancyTest() : bus(sdbusplus::get_mocked_new(&mock))
    {
        ON_CALL(mock, sd_bus_message_verify_type(_, 'v', _))
            .WillByDefault(Return(1));
        ON_CALL(mock, sd_bus_message_at_end(_, _))
            .WillByDefault([this](sd_bus_message*, int) {
                // Before the Get call the status dictionary entry is pending
                // while three strings remain; in the Get reply the collection
                // element is pending while one string remains.
                if (inReply)
                {
                    return strings.size() == 1 ? 0 : 1;
                }
                return strings.size() == 3 ? 0 : 1;
            });
        ON_CALL(mock, sd_bus_call(_, _, _, _, _))
            .WillByDefault([this](sd_bus*, sd_bus_message*, uint64_t,
                                  sd_bus_error*, sd_bus_message**) {
                inReply = true;
                return 0;
            });
        ON_CALL(mock, sd_bus_message_read_basic(_, 's', _))
            .WillByDefault([this](sd_bus_message*, char, void* p) {
                if (strings.empty())
                {
                    return -EINVAL;
                }
                current = strings.front();
                strings.pop_front();
                *static_cast<const char**>(p) = current.c_str();
                return 0;
            });
        ON_CALL(mock, sd_bus_add_match(_, _, _, _, _))
            .WillByDefault([this](sd_bus*, sd_bus_slot**, const char*,
                                  sd_bus_message_handler_t c, void* u) {
                cb = c;
                ud = u;
                return 0;
            });
    }

    void signal(const std::string& key, const std::string& status,
                const std::string& fan)
    {
        strings = {"xyz.openbmc_project.Control.FanRedundancy", key, status,
                   fan};
        inReply = false;
        ASSERT_NE(nullptr, cb);
        cb(nullptr, ud, nullptr);
    }

    NiceMock<sdbusplus::SdBusMock> mock;
    sdbusplus::bus_t bus;
    std::deque<std::string> strings;
    std::deque<int> atEnd;
    bool inReply = false;
    std::string current;
    sd_bus_message_handler_t cb = nullptr;
    void* ud = nullptr;
};

TEST_F(RedundancyTest, StartsWithNoFailuresWhenSubtreeEmpty)
{
    DbusPassiveRedundancy red(bus);
    EXPECT_TRUE(red.getFailed().empty());
}

TEST_F(RedundancyTest, MapperCallErrorIsHandled)
{
    ON_CALL(mock, sd_bus_call(_, _, _, _, _)).WillByDefault(Return(-EIO));
    DbusPassiveRedundancy red(bus);
    EXPECT_TRUE(red.getFailed().empty());
}

TEST_F(RedundancyTest, SignalWithoutStatusIsIgnored)
{
    DbusPassiveRedundancy red(bus);
    signal("Other", "Failed", "fan0");
    EXPECT_TRUE(red.getFailed().empty());
}

TEST_F(RedundancyTest, SignalReadErrorIsIgnored)
{
    DbusPassiveRedundancy red(bus);
    strings.clear();
    atEnd.clear();
    ASSERT_NE(nullptr, cb);
    cb(nullptr, ud, nullptr);
    EXPECT_TRUE(red.getFailed().empty());
}

TEST_F(RedundancyTest, SignalCollectionCallErrorIsIgnored)
{
    DbusPassiveRedundancy red(bus);
    ON_CALL(mock, sd_bus_call(_, _, _, _, _)).WillByDefault(Return(-EIO));
    signal("Status", "Failed", "fan0");
    EXPECT_TRUE(red.getFailed().empty());
}

class ScriptedRedundancyTest : public ::testing::Test
{
  protected:
    using Fr = sdbusplus::common::xyz::openbmc_project::control::FanRedundancy;

    ScriptedRedundancyTest() : bus(sdbusplus::get_mocked_new(&mock))
    {
        // Variant contents are chosen from the next scripted string: names
        // starting with "fan" are array elements, everything else is a string.
        ON_CALL(mock, sd_bus_message_verify_type(_, 'v', _))
            .WillByDefault([this](sd_bus_message*, char, const char* contents) {
                bool fan = !strings.empty() &&
                           strings.front().rfind("fan", 0) == 0;
                std::string c = contents ? contents : "";
                return (c == "as") == fan ? 1 : 0;
            });
        ON_CALL(mock, sd_bus_message_at_end(_, _))
            .WillByDefault([this](sd_bus_message*, int) {
                if (atEnd.empty())
                {
                    return 1;
                }
                int v = atEnd.front();
                atEnd.pop_front();
                return v;
            });
        ON_CALL(mock, sd_bus_message_read_basic(_, 's', _))
            .WillByDefault([this](sd_bus_message*, char, void* p) {
                if (strings.empty())
                {
                    return -EINVAL;
                }
                current = strings.front();
                strings.pop_front();
                *static_cast<const char**>(p) = current.c_str();
                return 0;
            });
        ON_CALL(mock, sd_bus_add_match(_, _, _, _, _))
            .WillByDefault([this](sd_bus*, sd_bus_slot**, const char*,
                                  sd_bus_message_handler_t c, void* u) {
                cb = c;
                ud = u;
                return 0;
            });
    }

    NiceMock<sdbusplus::SdBusMock> mock;
    sdbusplus::bus_t bus;
    std::deque<std::string> strings;
    std::deque<int> atEnd;
    std::string current;
    sd_bus_message_handler_t cb = nullptr;
    void* ud = nullptr;
};

TEST_F(ScriptedRedundancyTest, PopulateFailuresLoadsFailedCollection)
{
    // path -> owner -> interfaces, then GetAll with Status and Collection
    strings = {"/xyz/openbmc_project/control/fanredundancy",
               "xyz.openbmc_project.FanService",
               Fr::interface,
               Fr::property_names::status,
               "xyz.openbmc_project.Control.FanRedundancy.Status.Failed",
               Fr::property_names::collection,
               "fan0"};
    atEnd = {0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1};

    DbusPassiveRedundancy red(bus);
    EXPECT_EQ(std::set<std::string>{"fan0"}, red.getFailed());
}

TEST_F(ScriptedRedundancyTest, PopulateFailuresSkipsHealthyStatus)
{
    strings = {"/xyz/openbmc_project/control/fanredundancy",
               "xyz.openbmc_project.FanService",
               Fr::interface,
               Fr::property_names::status,
               "xyz.openbmc_project.Control.FanRedundancy.Status.Full",
               Fr::property_names::collection,
               "fan0"};
    atEnd = {0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1};

    DbusPassiveRedundancy red(bus);
    EXPECT_TRUE(red.getFailed().empty());
}

TEST_F(ScriptedRedundancyTest, PopulateFailuresStopsOnGetAllError)
{
    strings = {"/xyz/openbmc_project/control/fanredundancy",
               "xyz.openbmc_project.FanService", Fr::interface};
    atEnd = {0, 0, 0, 1, 1, 1};
    int calls = 0;
    ON_CALL(mock, sd_bus_call(_, _, _, _, _))
        .WillByDefault(
            [&](sd_bus*, sd_bus_message*, uint64_t, sd_bus_error*,
                sd_bus_message**) { return ++calls == 1 ? 0 : -EIO; });

    DbusPassiveRedundancy red(bus);
    EXPECT_EQ(2, calls);
    EXPECT_TRUE(red.getFailed().empty());
}

} // namespace
} // namespace pid_control
