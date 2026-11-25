#include "errors/exception.hpp"

#include <exception>
#include <string>

#include <gtest/gtest.h>

namespace
{

TEST(ErrorsExceptionTest, SensorBuildExceptionCarriesMessage)
{
    try
    {
        throw SensorBuildException("sensor failed");
    }
    catch (const std::exception& e)
    {
        EXPECT_STREQ("sensor failed", e.what());
    }
}

TEST(ErrorsExceptionTest, ControllerBuildExceptionCarriesMessage)
{
    ControllerBuildException ex("controller failed");
    const std::exception& base = ex;
    EXPECT_STREQ("controller failed", base.what());
}

TEST(ErrorsExceptionTest, ConfigurationExceptionCarriesMessage)
{
    EXPECT_THROW(throw ConfigurationException("bad config"),
                 ConfigurationException);
    ConfigurationException ex("bad config");
    EXPECT_EQ(std::string("bad config"), ex.what());
}

TEST(ErrorsExceptionTest, EmptyMessageIsPreserved)
{
    SensorBuildException ex("");
    EXPECT_STREQ("", ex.what());
}

} // namespace
