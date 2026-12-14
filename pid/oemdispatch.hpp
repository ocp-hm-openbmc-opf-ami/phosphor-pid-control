// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "conf.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace pid_control
{
namespace oem
{

/*
 * Opaque per-pass state threaded through fan-sensor processing so the platform
 * hook can accumulate a fan-failure count across a single zone pass. One
 * instance lives for the duration of one processSensorInputs() call.
 */
struct PassState
{
    uint8_t readFailureCnt = 0;
};

/*
 * Returns true when chassis power is on. This is generic OpenBMC chassis state
 * (not platform policy); the real implementation queries D-Bus and the
 * unit-test stub returns a fixed value.
 */
bool getPowerStatus();

/*
 * Invoked for every fan-pass sensor. Returns a PWM setpoint (>0 to apply,
 * 0 = no action). The platform-specific policy (thresholds, actions) is
 * delegated to the PDK hook. When `conditions` is empty this is a no-op that
 * returns 0.
 */
double onFanSensor(int64_t zoneId, const std::string& sensorName,
                   double reading, bool powerStatus, PassState& state,
                   const std::vector<conf::OemCondition>& conditions);

/*
 * Invoked for every thermal-pass sensor. Returns a PWM setpoint (>0 to apply,
 * 0 = no action). Sets `floor` true when the returned setpoint must act as a
 * minimum (ceiling-immune) value. Policy is delegated to the PDK hook. When
 * `conditions` is empty this is a no-op that returns 0.
 */
double onThermalSensor(int64_t zoneId, const std::string& sensorName,
                       bool powerStatus,
                       const std::vector<conf::OemCondition>& conditions,
                       bool& floor);

} // namespace oem
} // namespace pid_control
