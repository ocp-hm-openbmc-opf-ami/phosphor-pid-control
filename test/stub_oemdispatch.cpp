// SPDX-License-Identifier: Apache-2.0
//
// Hermetic stub of the OEM seam for unit tests. The real implementation
// (pid/oemdispatch.cpp) bridges into the platform PDK hook; tests must not
// depend on that, so they link this no-op instead.

#include "pid/oemdispatch.hpp"

namespace pid_control
{
namespace oem
{

bool getPowerStatus()
{
    return true;
}

double onFanSensor(int64_t /*zoneId*/, const std::string& /*sensorName*/,
                   double /*reading*/, bool /*powerStatus*/,
                   PassState& /*state*/,
                   const std::vector<conf::OemCondition>& /*conditions*/)
{
    return 0;
}

double onThermalSensor(int64_t /*zoneId*/, const std::string& /*sensorName*/,
                       bool /*powerStatus*/,
                       const std::vector<conf::OemCondition>& /*conditions*/,
                       bool& floor)
{
    floor = false;
    return 0;
}

} // namespace oem
} // namespace pid_control
