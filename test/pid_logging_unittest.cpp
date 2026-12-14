#include "pid/ec/logging.hpp"
#include "pid/ec/pid.hpp"
#include "pid/tuning.hpp"

#include <stdlib.h>
#include <sys/stat.h>

#include <chrono>
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

namespace pid_control
{
namespace
{

std::string slurp(const std::string& path)
{
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

class PidLoggingTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        char tmpl[] = "/tmp/pidlogtestXXXXXX";
        char* dir = mkdtemp(tmpl);
        ASSERT_NE(dir, nullptr);
        dirPath = dir;
        savedPath = loggingPath;
        savedEnabled = coreLoggingEnabled;
        loggingPath = dirPath;
        coreLoggingEnabled = true;
    }

    void TearDown() override
    {
        loggingPath = savedPath;
        coreLoggingEnabled = savedEnabled;
    }

    std::string dirPath;
    std::string savedPath;
    bool savedEnabled = false;
};

TEST_F(PidLoggingTest, DisabledDoesNothing)
{
    coreLoggingEnabled = false;
    ec::pid_info_t info;
    ec::LogInit("disabledPid", &info);
    EXPECT_EQ(ec::LogPeek("disabledPid"), nullptr);
}

TEST_F(PidLoggingTest, EmptyNameRejected)
{
    ec::pid_info_t info;
    ec::LogInit("", &info);
    EXPECT_EQ(ec::LogPeek(""), nullptr);
}

TEST_F(PidLoggingTest, UnusableNameRejected)
{
    ec::pid_info_t info;
    ec::LogInit("!!!---", &info);
    EXPECT_EQ(ec::LogPeek("!!!---"), nullptr);
}

TEST_F(PidLoggingTest, UnopenableDirectoryRejected)
{
    loggingPath = dirPath + "/does/not/exist";
    ec::pid_info_t info;
    ec::LogInit("nodirPid", &info);
    EXPECT_EQ(ec::LogPeek("nodirPid"), nullptr);
}

TEST_F(PidLoggingTest, UnopenableCoeffsFileRejected)
{
    // A directory squatting on the coeffs file name makes only that open fail.
    ASSERT_EQ(0, mkdir((dirPath + "/pidcoeffs.BlockedPid").c_str(), 0755));
    ec::pid_info_t info;
    ec::LogInit("BlockedPid", &info);
    EXPECT_EQ(ec::LogPeek("BlockedPid"), nullptr);
}

TEST_F(PidLoggingTest, InitWritesHeadersAndCoeffs)
{
    ec::pid_info_t info;
    info.ts = 1.5;
    info.proportionalCoeff = 2.25;
    ec::LogInit("init pid_A", &info);

    auto* log = ec::LogPeek("init pid_A");
    ASSERT_NE(log, nullptr);
    EXPECT_EQ(log->nameOriginal, "init pid_A");
    EXPECT_EQ(log->nameClean, "initpidA");
    EXPECT_EQ(log->lastLog, std::chrono::milliseconds::zero());

    log->fileContext.flush();
    log->fileCoeffs.flush();

    std::string ctx = slurp(dirPath + "/pidcore.initpidA");
    EXPECT_EQ(ctx.rfind("epoch_ms,input,setpoint,error", 0), 0u);
    std::string coeffs = slurp(dirPath + "/pidcoeffs.initpidA");
    EXPECT_EQ(coeffs.rfind("epoch_ms,ts,integral,lastOutput", 0), 0u);
    EXPECT_NE(coeffs.find(",1.5,"), std::string::npos);
    EXPECT_NE(coeffs.find(",2.25,"), std::string::npos);
}

TEST_F(PidLoggingTest, ReinitReusesExistingFile)
{
    ec::pid_info_t info;
    ec::LogInit("reusePid", &info);
    auto* first = ec::LogPeek("reusePid");
    ASSERT_NE(first, nullptr);

    info.ts = 7.0;
    ec::LogInit("reusePid", &info);
    auto* second = ec::LogPeek("reusePid");
    EXPECT_EQ(first, second);

    second->fileCoeffs.flush();
    std::string coeffs = slurp(dirPath + "/pidcoeffs.reusePid");
    // header + two data rows
    size_t lines = 0;
    for (char c : coeffs)
    {
        lines += (c == '\n');
    }
    EXPECT_EQ(lines, 3u);
}

TEST_F(PidLoggingTest, NameCollisionRejected)
{
    ec::pid_info_t info;
    ec::LogInit("coll-ision", &info);
    ASSERT_NE(ec::LogPeek("coll-ision"), nullptr);

    ec::LogInit("coll_ision", &info);
    EXPECT_EQ(ec::LogPeek("coll_ision"), nullptr);
}

TEST_F(PidLoggingTest, LogContextThrottling)
{
    ec::pid_info_t info;
    ec::LogInit("ctxPid", &info);
    auto* log = ec::LogPeek("ctxPid");
    ASSERT_NE(log, nullptr);

    ec::PidCoreContext c{};
    c.input = 1.0;
    c.output = 5.0;

    // First call always logs
    ec::LogContext(*log, std::chrono::milliseconds(1000), c);
    EXPECT_EQ(log->lastLog, std::chrono::milliseconds(1000));

    // Same context, soon after: skipped
    ec::LogContext(*log, std::chrono::milliseconds(2000), c);
    EXPECT_EQ(log->lastLog, std::chrono::milliseconds(1000));

    // Different context: logged
    c.input = 2.0;
    ec::LogContext(*log, std::chrono::milliseconds(3000), c);
    EXPECT_EQ(log->lastLog, std::chrono::milliseconds(3000));
    EXPECT_TRUE(log->lastContext == c);

    // Same context after the throttle interval: logged
    ec::LogContext(*log, std::chrono::milliseconds(3000 + 60 * 1000), c);
    EXPECT_EQ(log->lastLog, std::chrono::milliseconds(3000 + 60 * 1000));

    log->fileContext.flush();
    std::string ctx = slurp(dirPath + "/pidcore.ctxPid");
    size_t lines = 0;
    for (char ch : ctx)
    {
        lines += (ch == '\n');
    }
    EXPECT_EQ(lines, 4u); // header + 3 data rows
}

TEST_F(PidLoggingTest, NamesWithDigitsAndUppercaseAreKeptInCleanName)
{
    ec::pid_info_t info;
    ec::LogInit("FAN 42/zone-Z9", &info);
    auto* log = ec::LogPeek("FAN 42/zone-Z9");
    ASSERT_NE(log, nullptr);
    EXPECT_EQ(log->nameClean, "FAN42zoneZ9");
}

TEST_F(PidLoggingTest, UnopenableContextFileRejected)
{
    ASSERT_EQ(0, mkdir((dirPath + "/pidcore.BlockedCore").c_str(), 0755));
    ec::pid_info_t info;
    ec::LogInit("BlockedCore", &info);
    EXPECT_EQ(ec::LogPeek("BlockedCore"), nullptr);
}

TEST_F(PidLoggingTest, TimestampMonotonic)
{
    auto a = ec::LogTimestamp();
    auto b = ec::LogTimestamp();
    EXPECT_GE(b, a);
}

TEST_F(PidLoggingTest, PidWithNameLogsAndAppliesSlew)
{
    ec::pid_info_t info;
    info.ts = 1.0;
    info.proportionalCoeff = 1.0;
    info.integralCoeff = 1.0;
    info.derivativeCoeff = 0.5;
    info.integralLimit.min = -100.0;
    info.integralLimit.max = 100.0;
    info.outLim.min = 0.0;
    info.outLim.max = 100.0;
    info.slewNeg = -2.0;
    info.slewPos = 3.0;

    std::string name = "pidFnPid";

    // First call initializes logging; no slew yet
    double out1 = ec::pid(&info, 0.0, 10.0, &name);
    EXPECT_TRUE(info.initialized);
    EXPECT_DOUBLE_EQ(out1, 25.0);
    ASSERT_NE(ec::LogPeek(name), nullptr);

    // Large increase is limited by slewPos (lastOutput + 3)
    double out2 = ec::pid(&info, 0.0, 50.0, &name);
    EXPECT_DOUBLE_EQ(out2, 28.0);

    // Large decrease is limited by slewNeg (lastOutput - 2)
    double out3 = ec::pid(&info, 100.0, 0.0, &name);
    EXPECT_DOUBLE_EQ(out3, 26.0);

    auto* log = ec::LogPeek(name);
    log->fileContext.flush();
    std::string ctx = slurp(dirPath + "/pidcore.pidFnPid");
    size_t lines = 0;
    for (char ch : ctx)
    {
        lines += (ch == '\n');
    }
    EXPECT_EQ(lines, 4u);
}

TEST_F(PidLoggingTest, PidClampsIntegralAndOutput)
{
    ec::pid_info_t info;
    info.ts = 1.0;
    info.proportionalCoeff = 1.0;
    info.integralCoeff = 1.0;
    info.integralLimit.min = -5.0;
    info.integralLimit.max = 5.0;
    info.outLim.min = 0.0;
    info.outLim.max = 8.0;

    double out = ec::pid(&info, 0.0, 100.0);
    EXPECT_DOUBLE_EQ(out, 8.0);
    EXPECT_DOUBLE_EQ(info.integral, 5.0);

    out = ec::pid(&info, 100.0, 0.0);
    EXPECT_DOUBLE_EQ(out, 0.0);
}

} // namespace
} // namespace pid_control
