#pragma once

// Slots: the typed "sockets" a model (mechanism, drivetrain module, robot IMU) exposes. The user
// maps a discovered device onto each required slot (editor / robot.json). The editor renders the
// slot list generically from SlotSpec; models read/write slots through IDeviceHub.

#include <string>
#include <string_view>
#include <vector>

#include "wpiemu/sdk/devices/device_descriptor.h"
#include "wpiemu/sdk/dynamics/motor_model.h"

namespace wpiemu::sdk {

enum class SlotType {
    Motor,           // consumes MotorOutput; may also receive rotor feedback (integrated encoder)
    PositionSensor,  // model writes position (rot) [+velocity]
    VelocitySensor,
    LimitSwitch,  // model writes a boolean
    BeamBreak,    // model writes a boolean
    Imu,          // model writes yaw/pitch/roll/rates
    AnalogSensor,
    Solenoid,        // consumes a boolean
    DigitalOutput,   // consumes a boolean
    DistanceSensor,  // model writes distance (m)
};

// Metadata for one SlotType: short diagnostic noun (`shortName`), inspector label (`displayName`) and required capability set.
struct SlotTypeInfo {
    SlotType type = SlotType::Motor;
    const char* shortName = "device";
    const char* displayName = "Device";
    CapabilitySet required{};
};

inline constexpr SlotTypeInfo slotTypeInfo(SlotType t) {
    switch (t) {
        case SlotType::Motor: return {t, "motor", "Motor controller", Capability::MotorOutput};
        case SlotType::PositionSensor: return {t, "position sensor", "Position sensor", Capability::PositionSensor};
        case SlotType::VelocitySensor: return {t, "velocity sensor", "Velocity sensor", Capability::VelocitySensor};
        case SlotType::LimitSwitch: return {t, "limit switch", "Limit switch", Capability::DigitalInput};
        case SlotType::BeamBreak: return {t, "beam break", "Beam break", Capability::DigitalInput};
        case SlotType::Imu: return {t, "IMU", "IMU", Capability::Imu};
        case SlotType::AnalogSensor: return {t, "analog sensor", "Analog sensor", Capability::AnalogInput};
        case SlotType::DistanceSensor: return {t, "distance sensor", "Distance sensor", Capability::Distance};
        case SlotType::Solenoid: return {t, "solenoid", "Solenoid", Capability::Solenoid};
        case SlotType::DigitalOutput: return {t, "digital output", "Digital output", Capability::DigitalOutput};
    }
    return {};
}

// Capabilities a device must have to be mappable onto a slot of this type.
inline constexpr CapabilitySet requiredCapabilities(SlotType t) { return slotTypeInfo(t).required; }

// Most motors one gearbox (a mechanism axis or a drivetrain wheel) can have.
inline constexpr int kMaxMotorsPerAxis = 8;

// Static calibration declared for a motor or encoder slot so IDeviceHub converts output-shaft SI state
// into device-frame rotations once.
struct SlotFeedbackSpec {
    double ratio = 1.0;                       // rotor or sensor rotations per output-shaft rotation
    bool inverted = false;                    // encoder mounting inversion (motor reversal comes from SlotMapping::reversed)
    double offsetRot = 0.0;                   // encoder mounting offset (rotations)
    MotorFamily family = MotorFamily::Unknown;  // attached motor family for firmware sim metadata

    bool operator==(const SlotFeedbackSpec&) const = default;
};

struct SlotSpec {
    std::string name;         // unique within the owner, e.g. "motor", "encoder", "forwardLimit"
    std::string label;        // UI text
    SlotType type = SlotType::Motor;
    bool required = true;     // unmapped required slot => validation error; optional => loopback/neutral
    std::string description;
    // Extra motors: the slot only exists while the owner's integer property `countKey` is >= `ordinal`
    // (1-based motor number). Empty `countKey` = always present.
    std::string countKey;
    int ordinal = 0;
    SlotFeedbackSpec feedback{};
};

// Where a slot lives. `owner` is a mechanism instance id, or one of the reserved owners below.
struct SlotAddress {
    std::string owner;
    std::string slot;

    auto operator<=>(const SlotAddress&) const = default;
    std::string toString() const { return owner + "." + slot; }
};

namespace slot_owner {
inline constexpr const char* kDrivetrain =
    "drivetrain";  // "<wheel>.drive[N]", ".steer", ".steerEncoder"
inline constexpr const char* kRobot = "robot";            // robot-level slots, e.g. "imu"
inline constexpr const char* kRobotImuSlot = "imu";       // the gyro slot of slot_owner::kRobot
}  // namespace slot_owner

// Drive slot `index` (0-based) of a drivetrain wheel: "<wheel>.drive", "<wheel>.drive2", ...
inline std::string driveSlotName(const std::string& wheel, int index) {
    return wheel + ".drive" + (index > 0 ? std::to_string(index + 1) : std::string());
}

// The slots of a steered wheel: the azimuth motor "<wheel>.steer" and its optional position sensor "<wheel>.steerEncoder".
inline constexpr std::string_view kSteerSlot = "steer";
inline constexpr std::string_view kSteerEncoderSlot = "steerEncoder";
inline std::string steerSlotName(const std::string& wheel) { return wheel + "." + std::string(kSteerSlot); }
inline std::string steerEncoderSlotName(const std::string& wheel) { return wheel + "." + std::string(kSteerEncoderSlot); }

// The robot-level slots (owner slot_owner::kRobot).
inline std::vector<SlotSpec> robotSlotSpecs() {
    SlotSpec imu;
    imu.name = slot_owner::kRobotImuSlot;
    imu.label = "IMU (gyro)";
    imu.type = SlotType::Imu;
    imu.required = false;
    imu.description = "Pigeon 2 / navX the robot code uses as its gyro.";
    return {imu};
}

struct SlotMapping {
    SlotAddress slot;
    DeviceKey device;
    // Motor slots only: the controller spins against the mechanism's positive direction (it is mounted
    // mirrored, or robot code inverted it). The hub negates its command and the rotor feedback.
    bool reversed = false;

    bool operator==(const SlotMapping&) const = default;
};

// True when `device` has everything `spec` needs.
inline bool isCompatible(const SlotSpec& spec, const DeviceDescriptor& device) {
    return device.capabilities.containsAll(requiredCapabilities(spec.type));
}

// True when at least one slot type could take `device`. Infrastructure such as the roboRIO or the power
// distribution hub is detected but has nothing to map to, so it is never reported as unmapped.
inline bool isMappable(const DeviceDescriptor& device) {
    for (const SlotType t :
         {SlotType::Motor, SlotType::PositionSensor, SlotType::VelocitySensor,
          SlotType::LimitSwitch, SlotType::BeamBreak, SlotType::Imu, SlotType::AnalogSensor,
          SlotType::Solenoid, SlotType::DigitalOutput, SlotType::DistanceSensor})
        if (device.capabilities.containsAll(requiredCapabilities(t))) return true;
    return false;
}

}  // namespace wpiemu::sdk
