#pragma once

// Plausible FRC robot specification bounds shared by the match host (to reject or clamp
// out-of-bounds remote robot configs) and the simplified client (to pre-check before join).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "wpiemu/sdk/config/robot_config.h"

namespace wpiemu::sdk {

struct RemoteSpecLimits {
    float minMassKg = 10.f;
    float maxMassKg = 80.f;
    float minDimensionM = 0.25f;
    float maxDimensionM = 1.25f;
    float minHeightM = 0.08f;
    float maxHeightM = 1.60f;
    float minComHeightM = 0.04f;
    float maxComHeightM = 0.80f;
    float minWheelRadiusM = 0.02f;
    float maxWheelRadiusM = 0.15f;
    float minGearRatio = 1.0f;
    float maxGearRatio = 100.0f;
    float maxTireFriction = 2.0f;
    std::size_t maxWheels = 8;
    std::size_t maxMechanisms = 12;
    std::size_t maxPrimitives = 32;
    std::size_t maxZones = 12;
    int maxMotorsPerWheel = 3;
    double minBatteryVoltageV = 10.0;
    double maxBatteryVoltageV = 13.5;
};

struct RemoteSpecViolation {
    std::string field;
    std::string reason;
};

inline std::vector<RemoteSpecViolation> validateRemoteRobotSpec(const RobotConfig& cfg,
                                                                const RemoteSpecLimits& lim = {}) {
    std::vector<RemoteSpecViolation> out;
    auto checkFinite = [&](const char* field, double v, double lo, double hi) {
        if (!std::isfinite(v) || v < lo || v > hi)
            out.push_back({field, "out of plausible FRC range"});
    };

    checkFinite("chassis.massKg", cfg.chassis.massKg, lim.minMassKg, lim.maxMassKg);
    checkFinite("chassis.sizeM.x", cfg.chassis.sizeM.x, lim.minDimensionM, lim.maxDimensionM);
    checkFinite("chassis.sizeM.y", cfg.chassis.sizeM.y, lim.minDimensionM, lim.maxDimensionM);
    checkFinite("chassis.sizeM.z", cfg.chassis.sizeM.z, lim.minHeightM, lim.maxHeightM);
    checkFinite("chassis.comHeightM", cfg.chassis.comHeightM, lim.minComHeightM, lim.maxComHeightM);
    checkFinite("battery.nominalVoltageV", cfg.battery.nominalVoltageV, lim.minBatteryVoltageV, lim.maxBatteryVoltageV);

    if (cfg.chassis.primitives.size() > lim.maxPrimitives)
        out.push_back({"chassis.primitives", "too many chassis primitives"});
    if (cfg.drivetrain.spec.wheels.size() > lim.maxWheels)
        out.push_back({"drivetrain.wheels", "too many wheels"});
    if (cfg.mechanisms.size() > lim.maxMechanisms)
        out.push_back({"mechanisms", "too many mechanisms"});
    if (cfg.zones.size() > lim.maxZones)
        out.push_back({"zones", "too many zones"});

    for (std::size_t i = 0; i < cfg.drivetrain.spec.wheels.size(); ++i) {
        const WheelSpec& w = cfg.drivetrain.spec.wheels[i];
        const std::string pfx = "drivetrain.wheels[" + std::to_string(i) + "].";
        if (!std::isfinite(w.radiusM) || w.radiusM < lim.minWheelRadiusM || w.radiusM > lim.maxWheelRadiusM)
            out.push_back({pfx + "radiusM", "wheel radius out of range"});
        if (!std::isfinite(w.driveGearRatio) || w.driveGearRatio < lim.minGearRatio || w.driveGearRatio > lim.maxGearRatio)
            out.push_back({pfx + "driveGearRatio", "drive gear ratio out of range"});
        if (w.driveMotorCount < 1 || w.driveMotorCount > lim.maxMotorsPerWheel)
            out.push_back({pfx + "driveMotorCount", "motor count out of range"});
        if (!std::isfinite(w.tire.mu) || w.tire.mu <= 0.f || w.tire.mu > lim.maxTireFriction)
            out.push_back({pfx + "tire.mu", "tire friction out of range"});
    }
    return out;
}

// Clamps numeric fields and truncates oversized collections so a remote robot remains physically safe.
inline void clampRemoteRobotSpec(RobotConfig& cfg, const RemoteSpecLimits& lim = {}) {
    auto clampF = [](float v, float lo, float hi, float fallback) {
        if (!std::isfinite(v)) return fallback;
        return std::clamp(v, lo, hi);
    };
    cfg.chassis.massKg = clampF(cfg.chassis.massKg, lim.minMassKg, lim.maxMassKg, 50.f);
    cfg.chassis.sizeM.x = clampF(cfg.chassis.sizeM.x, lim.minDimensionM, lim.maxDimensionM, 0.7f);
    cfg.chassis.sizeM.y = clampF(cfg.chassis.sizeM.y, lim.minDimensionM, lim.maxDimensionM, 0.7f);
    cfg.chassis.sizeM.z = clampF(cfg.chassis.sizeM.z, lim.minHeightM, lim.maxHeightM, 0.15f);
    cfg.chassis.comHeightM = clampF(cfg.chassis.comHeightM, lim.minComHeightM, lim.maxComHeightM, 0.20f);
    if (!std::isfinite(cfg.battery.nominalVoltageV)) cfg.battery.nominalVoltageV = kNominalBatteryVoltageV;
    cfg.battery.nominalVoltageV =
        std::clamp(cfg.battery.nominalVoltageV, lim.minBatteryVoltageV, lim.maxBatteryVoltageV);

    if (cfg.chassis.primitives.size() > lim.maxPrimitives) cfg.chassis.primitives.resize(lim.maxPrimitives);
    if (cfg.drivetrain.spec.wheels.size() > lim.maxWheels) cfg.drivetrain.spec.wheels.resize(lim.maxWheels);
    if (cfg.mechanisms.size() > lim.maxMechanisms) cfg.mechanisms.resize(lim.maxMechanisms);
    if (cfg.zones.size() > lim.maxZones) cfg.zones.resize(lim.maxZones);

    for (WheelSpec& w : cfg.drivetrain.spec.wheels) {
        w.radiusM = clampF(w.radiusM, lim.minWheelRadiusM, lim.maxWheelRadiusM, static_cast<float>(kDefaultWheelRadiusM));
        w.driveGearRatio = clampF(w.driveGearRatio, lim.minGearRatio, lim.maxGearRatio, 6.75f);
        w.driveMotorCount = std::clamp(w.driveMotorCount, 1, lim.maxMotorsPerWheel);
        w.tire.mu = clampF(w.tire.mu, 0.1f, lim.maxTireFriction, 1.0f);
    }
}

}  // namespace wpiemu::sdk
