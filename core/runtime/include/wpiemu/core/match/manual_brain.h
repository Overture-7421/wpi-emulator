#pragma once

// Manual robot brain: converts driver joystick/keyboard inputs into drivetrain wheel voltages
// and mechanism slot voltages for any robot.json without running robot code.

#include <array>
#include <cstdint>
#include <mutex>
#include <span>
#include <string>
#include <vector>

#include "wpiemu/core/match/actuator_source.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/value.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/physics/drive_kinematics.h"

namespace wpiemu::core::match {

struct ManualAxisBinding {
    int joystick = 0;
    int axis = 0;
    double deadband = 0.08;
    double scale = 1.0;
    bool invert = false;
};

struct ManualButtonBinding {
    int joystick = 0;
    int button = 0;  // 1-based WPILib button index; 0 = unbound
};

struct ManualMechanismBinding {
    std::string mechanismId;
    std::string motorSlot = "motor";  // slot name on `mechanismId`
    ManualButtonBinding forwardButton;
    ManualButtonBinding reverseButton;
    double forwardVoltageV = 10.0;
    double reverseVoltageV = -10.0;
    bool toggle = false;
};

struct ManualInputMap {
    bool fieldRelative = true;
    double maxLinearSpeedMps = 4.5;
    double maxOmegaRadPerS = 6.0;
    ManualAxisBinding forwardAxis{0, 1, 0.08, 1.0, true};
    ManualAxisBinding strafeAxis{0, 0, 0.08, 1.0, true};
    ManualAxisBinding turnAxis{0, 4, 0.08, 1.0, true};
    std::vector<ManualMechanismBinding> mechanisms;

    // Generates a usable default mapping for any robot.json (auto-binds buttons 1..N to mechanisms).
    static ManualInputMap defaultFor(const sdk::RobotConfig& config);
    // Serializes/deserializes through sdk::Value for JSON persistence.
    sdk::Value toValue() const;
    static ManualInputMap fromValue(const sdk::Value& v, const sdk::RobotConfig& fallbackConfig);
};

// Feed-forward + proportional wheel speed controller and wrapped PD swerve steer controller
// derived from the drivetrain's physical motor/gearing parameters.
class WheelSetpointController {
public:
    static std::vector<sdk::WheelCommand> compute(const sdk::DrivetrainSpec& spec,
                                                  std::span<const sdk::WheelSetpoint> setpoints,
                                                  std::span<const sdk::WheelState> states,
                                                  double nominalVoltageV = 12.0);
};

// IActuatorSource implementation turning ManualInputMap + live JoystickState into robot actuation.
class ManualBrain final : public IActuatorSource {
public:
    explicit ManualBrain(ManualInputMap map);

    void setInputMap(ManualInputMap map);
    ManualInputMap inputMap() const;

    // Optional external joystick feed (used when inputs arrive from a simplified client over the network).
    // When `useExternal` is true, produce() reads these joysticks instead of ctx.ds.joysticks.
    void setExternalJoysticks(const std::array<sdk::proto::JoystickState, 6>& joysticks);
    void clearExternalJoysticks();

    void produce(const RobotActuationContext& ctx, RobotActuatorOutput& out) override;
    void reset() override;

private:
    mutable std::mutex mutex_;
    ManualInputMap map_;
    bool useExternal_ = false;
    std::array<sdk::proto::JoystickState, 6> externalJoysticks_{};
    std::vector<bool> toggleLatched_;
    std::vector<bool> prevButton_;
};

}  // namespace wpiemu::core::match
