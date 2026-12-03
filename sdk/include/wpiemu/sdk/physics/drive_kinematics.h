#pragma once

// Pure inverse kinematics for swerve, tank, and mecanum drivetrains in simulator NWU coordinates
// (+X forward, +Y left, +Z up, positive yaw CCW). Used by the manual robot brain and tests.

#include <algorithm>
#include <cmath>
#include <span>
#include <vector>

#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/physics/chassis_spec.h"

namespace wpiemu::sdk {

struct ChassisSpeeds {
    double vxMps = 0.0;        // +X forward
    double vyMps = 0.0;        // +Y left (ignored by tank)
    double omegaRadPerS = 0.0; // +Z CCW
};

struct WheelSetpoint {
    double linearSpeedMps = 0.0;
    double wheelOmegaRadPerS = 0.0;
    double steerAngleRad = 0.0;  // swerve module azimuth relative to chassis
};

// Converts field-relative speeds into robot-relative speeds given robot yaw in field NWU frame.
inline ChassisSpeeds fieldToRobotSpeeds(const ChassisSpeeds& field, double robotYawRad) {
    const double c = std::cos(robotYawRad);
    const double s = std::sin(robotYawRad);
    return {
        field.vxMps * c + field.vyMps * s,
        -field.vxMps * s + field.vyMps * c,
        field.omegaRadPerS,
    };
}

// Computes target wheel speeds and swerve azimuths matching TractionDrivetrain's exact conventions.
// `currentSteerRad` (optional, same size as spec.wheels) enables swerve 90-degree flip & cosine scaling
// and holds module headings when commanded speed is near zero.
inline std::vector<WheelSetpoint> computeWheelSetpoints(const DrivetrainSpec& spec,
                                                        const ChassisSpeeds& robotSpeeds,
                                                        double maxWheelSpeedMps,
                                                        std::span<const double> currentSteerRad = {}) {
    const std::size_t n = spec.wheels.size();
    std::vector<WheelSetpoint> out(n);
    if (n == 0) return out;

    const double maxSpeed = maxWheelSpeedMps > 1e-6 ? maxWheelSpeedMps : 4.5;
    double peakSpeed = 0.0;

    if (spec.kind == drivetrain_kind::kSwerve) {
        for (std::size_t i = 0; i < n; ++i) {
            const WheelSpec& w = spec.wheels[i];
            const double vwx = robotSpeeds.vxMps - robotSpeeds.omegaRadPerS * static_cast<double>(w.positionM.y);
            const double vwy = robotSpeeds.vyMps + robotSpeeds.omegaRadPerS * static_cast<double>(w.positionM.x);
            const double speed = std::hypot(vwx, vwy);
            double angle = (speed > 1e-4) ? std::atan2(vwy, vwx)
                                          : (i < currentSteerRad.size() ? currentSteerRad[i] : 0.0);
            out[i].linearSpeedMps = speed;
            out[i].steerAngleRad = angle;
            peakSpeed = std::max(peakSpeed, speed);
        }
    } else if (spec.kind == drivetrain_kind::kMecanum) {
        for (std::size_t i = 0; i < n; ++i) {
            const WheelSpec& w = spec.wheels[i];
            float alpha = w.tire.tractionAngleRad;
            if (alpha == 0.f) {
                const float handedness = w.positionM.x * w.positionM.y;
                if (handedness > 0.f) alpha = -0.25f * kPiF;
                else if (handedness < 0.f) alpha = 0.25f * kPiF;
            }
            const double t = std::tan(static_cast<double>(alpha));
            const double vwx = robotSpeeds.vxMps - robotSpeeds.omegaRadPerS * static_cast<double>(w.positionM.y);
            const double vwy = robotSpeeds.vyMps + robotSpeeds.omegaRadPerS * static_cast<double>(w.positionM.x);
            const double speed = vwx + t * vwy;
            out[i].linearSpeedMps = speed;
            peakSpeed = std::max(peakSpeed, std::abs(speed));
        }
    } else {
        // Tank / differential: left wheels (y > 0) = vx - omega * |y|, right wheels (y < 0) = vx + omega * |y|.
        double halfTrack = 0.0;
        for (const WheelSpec& w : spec.wheels) halfTrack = std::max(halfTrack, std::abs(static_cast<double>(w.positionM.y)));
        if (halfTrack < 1e-4) halfTrack = 0.30;
        for (std::size_t i = 0; i < n; ++i) {
            const WheelSpec& w = spec.wheels[i];
            const double sign = w.positionM.y >= 0.f ? -1.0 : 1.0;
            const double speed = robotSpeeds.vxMps + sign * robotSpeeds.omegaRadPerS * halfTrack;
            out[i].linearSpeedMps = speed;
            peakSpeed = std::max(peakSpeed, std::abs(speed));
        }
    }

    if (peakSpeed > maxSpeed) {
        const double scale = maxSpeed / peakSpeed;
        for (WheelSetpoint& sp : out) sp.linearSpeedMps *= scale;
    }

    // Swerve shortest-turn optimization + cosine compensation when current steer angles are provided.
    if (spec.kind == drivetrain_kind::kSwerve && currentSteerRad.size() == n) {
        for (std::size_t i = 0; i < n; ++i) {
            const double delta = wrapAngleRad(out[i].steerAngleRad - currentSteerRad[i]);
            if (std::abs(delta) > 0.5 * kPi) {
                out[i].steerAngleRad = wrapAngleRad(out[i].steerAngleRad + kPi);
                out[i].linearSpeedMps = -out[i].linearSpeedMps;
            }
            const double err = wrapAngleRad(out[i].steerAngleRad - currentSteerRad[i]);
            out[i].linearSpeedMps *= std::cos(err);
        }
    }

    for (std::size_t i = 0; i < n; ++i) {
        const double r = std::max(static_cast<double>(spec.wheels[i].radiusM), 1e-4);
        out[i].wheelOmegaRadPerS = out[i].linearSpeedMps / r;
    }
    return out;
}

}  // namespace wpiemu::sdk
