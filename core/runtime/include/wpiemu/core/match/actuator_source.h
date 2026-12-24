#pragma once

// Local actuator source abstraction for a RobotInstance inside MatchWorld.
// Used when a local robot is driven programmatically (e.g. ManualBrain from keyboard/gamepad inputs)
// instead of via IPC DeviceHub frames. Remote proxy buffering lives directly inside MatchWorld.

#include <utility>
#include <vector>

#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/interface.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/devices/slot.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/mechanisms/mechanism.h"
#include "wpiemu/sdk/physics/drivetrain.h"

namespace wpiemu::core::match {

struct RobotActuationContext {
    const sdk::RobotConfig& config;
    const sdk::proto::DsState& ds;
    sdk::Pose3 chassisPose;
    const sdk::IDrivetrain* drivetrain = nullptr;
    const sdk::IMechanismDirectory* mechanisms = nullptr;
    double dtSeconds = 0.005;
    sdk::SimTimeUs simTimeUs = 0;
    sdk::SimTimeUs netTimeUs = 0;
    bool connected = true;
};

struct RobotActuatorOutput {
    // When non-empty (size == drivetrain wheel count), drives the drivetrain directly (ManualBrain).
    std::vector<sdk::WheelCommand> wheelCommands;
    // Direct slot voltage overrides applied into DeviceHub before mechanism/drivetrain ticks (ManualBrain).
    std::vector<std::pair<sdk::SlotAddress, double>> slotVoltages;
    bool neutral = false;  // true => zero all direct slot voltages and wheel outputs
};

class IActuatorSource {
    WPIEMU_INTERFACE(IActuatorSource)
public:
    virtual void produce(const RobotActuationContext& ctx, RobotActuatorOutput& out) = 0;
    virtual void reset() {}
};

}  // namespace wpiemu::core::match
