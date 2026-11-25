#include "ipmi/manual_messages.hpp"
#include "ipmi/manualcmds.hpp"

#include <ipmid/api-types.hpp>
#include <ipmid/oemrouter.hpp>

#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

namespace pid_control::ipmi
{
// Defined in ipmi/main_ipmi.cpp; its static constructor registers the OEM
// handler when this test binary starts.
extern ZoneControlIpmiHandler handler;

namespace
{

TEST(MainIpmiTest, GlobalHandlerRejectsShortManualRequest)
{
    uint8_t req[1] = {getControlState};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              manualModeControl(&handler, 0, req, &reply, &len));
}

TEST(MainIpmiTest, GlobalHandlerRejectsUnknownSubCommand)
{
    uint8_t req[2] = {0x7f, 0};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              manualModeControl(&handler, 0, req, &reply, &len));
}

TEST(MainIpmiTest, OemRouterExistsAfterRegistration)
{
    EXPECT_NE(nullptr, ::oem::mutableRouter());
}

} // namespace
} // namespace pid_control::ipmi
