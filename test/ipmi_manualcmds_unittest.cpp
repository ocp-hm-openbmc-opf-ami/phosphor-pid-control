#include "ipmi/control.hpp"
#include "ipmi/manual_messages.hpp"
#include "ipmi/manualcmds.hpp"

#include <ipmid/api-types.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace pid_control::ipmi
{
namespace
{

using ::testing::_;
using ::testing::DoAll;
using ::testing::Return;
using ::testing::SetArgPointee;
using ::testing::StrEq;

class ZoneControlMock : public ZoneControlInterface
{
  public:
    MOCK_METHOD(uint8_t, getFanCtrlProperty,
                (uint8_t zoneId, bool* value, const std::string& property),
                (override));
    MOCK_METHOD(uint8_t, setFanCtrlProperty,
                (uint8_t zoneId, bool value, const std::string& property),
                (override));
};

class ManualCmdsTest : public ::testing::Test
{
  protected:
    ManualCmdsTest()
    {
        auto m = std::make_unique<ZoneControlMock>();
        control = m.get();
        handler = std::make_unique<ZoneControlIpmiHandler>(std::move(m));
    }

    ZoneControlMock* control;
    std::unique_ptr<ZoneControlIpmiHandler> handler;
};

TEST_F(ManualCmdsTest, GetManualRejectsShortRequest)
{
    uint8_t req[1] = {getControlState};
    uint8_t reply = 0xff;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, getFanCtrlProperty(_, _, _)).Times(0);
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              handler->getManualModeState(req, &reply, &len));
}

TEST_F(ManualCmdsTest, GetManualReturnsPropertyValue)
{
    uint8_t req[2] = {getControlState, 3};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, getFanCtrlProperty(3, _, StrEq("Manual")))
        .WillOnce(DoAll(SetArgPointee<1>(true), Return(::ipmi::ccSuccess)));
    EXPECT_EQ(::ipmi::ccSuccess,
              handler->getManualModeState(req, &reply, &len));
    EXPECT_EQ(1, reply);
    EXPECT_EQ(sizeof(uint8_t), len);
}

TEST_F(ManualCmdsTest, GetManualPropagatesControlError)
{
    uint8_t req[2] = {getControlState, 1};
    uint8_t reply = 0x55;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, getFanCtrlProperty(1, _, StrEq("Manual")))
        .WillOnce(Return(::ipmi::ccInvalidCommand));
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              handler->getManualModeState(req, &reply, &len));
    EXPECT_EQ(0x55, reply);
    EXPECT_EQ(sizeof(req), len);
}

TEST_F(ManualCmdsTest, GetFailsafeRejectsShortRequest)
{
    uint8_t req[1] = {getFailsafeState};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              handler->getFailsafeModeState(req, &reply, &len));
}

TEST_F(ManualCmdsTest, GetFailsafeReturnsPropertyValue)
{
    uint8_t req[2] = {getFailsafeState, 2};
    uint8_t reply = 0xff;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, getFanCtrlProperty(2, _, StrEq("FailSafe")))
        .WillOnce(DoAll(SetArgPointee<1>(false), Return(::ipmi::ccSuccess)));
    EXPECT_EQ(::ipmi::ccSuccess,
              handler->getFailsafeModeState(req, &reply, &len));
    EXPECT_EQ(0, reply);
    EXPECT_EQ(sizeof(uint8_t), len);
}

TEST_F(ManualCmdsTest, GetFailsafePropagatesControlError)
{
    uint8_t req[2] = {getFailsafeState, 2};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, getFanCtrlProperty(2, _, StrEq("FailSafe")))
        .WillOnce(Return(::ipmi::ccUnspecifiedError));
    EXPECT_EQ(::ipmi::ccUnspecifiedError,
              handler->getFailsafeModeState(req, &reply, &len));
}

TEST_F(ManualCmdsTest, SetManualRejectsShortRequest)
{
    uint8_t req[2] = {setControlState, 1};
    size_t len = sizeof(req);
    EXPECT_CALL(*control, setFanCtrlProperty(_, _, _)).Times(0);
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              handler->setManualModeState(req, nullptr, &len));
}

TEST_F(ManualCmdsTest, SetManualPassesValueAsBool)
{
    uint8_t req[3] = {setControlState, 4, 1};
    size_t len = sizeof(req);
    EXPECT_CALL(*control, setFanCtrlProperty(4, true, StrEq("Manual")))
        .WillOnce(Return(::ipmi::ccSuccess));
    EXPECT_EQ(::ipmi::ccSuccess,
              handler->setManualModeState(req, nullptr, &len));

    req[2] = 0;
    EXPECT_CALL(*control, setFanCtrlProperty(4, false, StrEq("Manual")))
        .WillOnce(Return(::ipmi::ccParmOutOfRange));
    EXPECT_EQ(::ipmi::ccParmOutOfRange,
              handler->setManualModeState(req, nullptr, &len));
}

TEST_F(ManualCmdsTest, ManualModeControlRejectsShortRequest)
{
    uint8_t req[1] = {0};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              manualModeControl(handler.get(), 0, req, &reply, &len));
}

TEST_F(ManualCmdsTest, ManualModeControlDispatchesGet)
{
    uint8_t req[2] = {getControlState, 5};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, getFanCtrlProperty(5, _, StrEq("Manual")))
        .WillOnce(DoAll(SetArgPointee<1>(true), Return(::ipmi::ccSuccess)));
    EXPECT_EQ(::ipmi::ccSuccess,
              manualModeControl(handler.get(), 0, req, &reply, &len));
    EXPECT_EQ(1, reply);
}

TEST_F(ManualCmdsTest, ManualModeControlDispatchesSet)
{
    uint8_t req[3] = {setControlState, 6, 1};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, setFanCtrlProperty(6, true, StrEq("Manual")))
        .WillOnce(Return(::ipmi::ccSuccess));
    EXPECT_EQ(::ipmi::ccSuccess,
              manualModeControl(handler.get(), 0, req, &reply, &len));
}

TEST_F(ManualCmdsTest, ManualModeControlDispatchesFailsafe)
{
    uint8_t req[2] = {getFailsafeState, 7};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_CALL(*control, getFanCtrlProperty(7, _, StrEq("FailSafe")))
        .WillOnce(DoAll(SetArgPointee<1>(true), Return(::ipmi::ccSuccess)));
    EXPECT_EQ(::ipmi::ccSuccess,
              manualModeControl(handler.get(), 0, req, &reply, &len));
    EXPECT_EQ(1, reply);
}

TEST_F(ManualCmdsTest, ManualModeControlRejectsUnknownSubCommand)
{
    uint8_t req[2] = {0x7f, 0};
    uint8_t reply = 0;
    size_t len = sizeof(req);
    EXPECT_EQ(::ipmi::ccInvalidCommand,
              manualModeControl(handler.get(), 0, req, &reply, &len));
}

} // namespace
} // namespace pid_control::ipmi
