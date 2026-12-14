// SPDX-License-Identifier: Apache-2.0
//
// Real implementation of the OEM seam. This is the single, thin bridge between
// the generic thermal core and the platform-specific policy that lives in the
// PDK hook library (libpdkhook). Unit tests link stub_oemdispatch.cpp instead,
// so the core stays free of any hook/platform dependency.

#include "oemdispatch.hpp"

#include <PDKThermal.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/exception.hpp>

#include <string>
#include <variant>
#include <vector>

namespace pid_control
{
namespace oem
{

namespace
{

/* Translate core OEM conditions into the PDK-facing representation so the hook
 * library carries no dependency on phosphor-pid-control's headers. */
std::vector<pdk::OemCondition> toPdk(
    const std::vector<conf::OemCondition>& conditions)
{
    std::vector<pdk::OemCondition> out;
    out.reserve(conditions.size());
    for (const auto& c : conditions)
    {
        out.push_back(pdk::OemCondition{c.actionFunc, c.name, c.params});
    }
    return out;
}

// One system-bus connection reused across getPowerStatus() calls to avoid a
// fresh connect/handshake every PID cycle. File-local (internal linkage).
sdbusplus::bus_t& sharedBus()
{
    static sdbusplus::bus_t bus = sdbusplus::bus::new_default_system();
    return bus;
}

} // namespace

bool getPowerStatus()
{
    bool powerOn = false;
    try
    {
        auto& bus = sharedBus();
        auto method =
            bus.new_method_call("xyz.openbmc_project.State.Chassis",
                                "/xyz/openbmc_project/state/chassis0",
                                "org.freedesktop.DBus.Properties", "Get");
        method.append("xyz.openbmc_project.State.Chassis", "CurrentPowerState");
        auto reply = bus.call(method);
        std::variant<std::string> value;
        reply.read(value);
        powerOn = std::get<std::string>(value) ==
                  "xyz.openbmc_project.State.Chassis.PowerState.On";
    }
    catch (const std::exception& e)
    {
        lg2::error("Failed to read chassis power state: {ERROR}", "ERROR",
                   e.what());
    }
    return powerOn;
}

double onFanSensor(int64_t zoneId, const std::string& sensorName,
                   double reading, bool powerStatus, PassState& state,
                   const std::vector<conf::OemCondition>& conditions)
{
    if (conditions.empty())
    {
        return 0;
    }

    pdk::FanContext ctx{zoneId, sensorName, reading, powerStatus,
                        &state.readFailureCnt};
    auto pdkConditions = toPdk(conditions);
    return pdk::processFanOem(ctx, pdkConditions);
}

double onThermalSensor(int64_t zoneId, const std::string& sensorName,
                       bool powerStatus,
                       const std::vector<conf::OemCondition>& conditions,
                       bool& floor)
{
    floor = false;
    if (conditions.empty())
    {
        return 0;
    }

    auto pdkConditions = toPdk(conditions);
    return pdk::processThermalOem(zoneId, sensorName, powerStatus,
                                  pdkConditions, floor);
}

} // namespace oem
} // namespace pid_control
