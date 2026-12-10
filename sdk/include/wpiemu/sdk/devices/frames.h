#pragma once

// Typed, vendor-neutral per-slot data frames exchanged between models (mechanisms, drivetrain)
// and the device hub. The hub translates between these and the raw per-device signals of the
// IPC frames (see devices/signals.h for canonical names/units).

#include <optional>

#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/dynamics/motor_model.h"

namespace wpiemu::sdk {

// What the robot commanded a motor controller to do this tick (robot -> sim).
struct MotorOutput {
    bool valid = false;           // false: slot unmapped or no data yet; use neutral (0 V)
    double dutyCycle = 0.0;       // [-1, 1]
    double voltageV = 0.0;        // voltage across the motor; the hub derives duty * battery V if the device only reports duty
    double torqueCurrentA = 0.0;  // TorqueCurrentFOC request, 0 otherwise
    bool hasTorqueCurrent = false;
    bool neutralCoast = false;    // false = Brake (shorted terminals at 0 V), true = Coast (open terminals)
};

// Output-shaft angular state written by mechanisms and drivetrains for a motor's integrated sensor (SI units).
// IDeviceHub converts to rotor rotations using the slot's declared gear ratio, reversal flag and motor family
// BEFORE any firmware-side SensorToMechanismRatio (docs/reference/bridges.md).
struct MotorFeedback {
    double shaftPositionRad = 0.0;
    double shaftVelocityRadPerS = 0.0;
    double shaftAccelerationRadPerS2 = 0.0;
    std::optional<bool> forwardLimit;
    std::optional<bool> reverseLimit;
};

// Output-shaft angular state written for a position or velocity sensor (SI units).
// IDeviceHub applies the slot's declared sensor ratio, inversion and offset in rotations.
struct EncoderFeedback {
    double shaftPositionRad = 0.0;
    double shaftVelocityRadPerS = 0.0;
};

struct ImuFeedback {
    double yawRad = 0.0;   // CCW+ about +Z, absolute (the device's own zeroing is applied by the robot-side firmware sim)
    double pitchRad = 0.0;
    double rollRad = 0.0;
    Vec3 angularVelocityRadPerSec;
    Vec3 accelerationMps2;
};

}  // namespace wpiemu::sdk
