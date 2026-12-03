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

// Clamps numeric fields and sanitizes collections so a remote robot proxy is guaranteed physically safe
// and always constructible in MatchWorld without failing validation.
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
    cfg.chassis.groundClearanceM = clampF(cfg.chassis.groundClearanceM, 0.0f, 0.30f, 0.04f);
    cfg.chassis.comOffsetM.x = clampF(cfg.chassis.comOffsetM.x, -0.35f, 0.35f, 0.f);
    cfg.chassis.comOffsetM.y = clampF(cfg.chassis.comOffsetM.y, -0.35f, 0.35f, 0.f);
    if (!std::isfinite(cfg.chassis.inertiaDiagKgM2.x) || !std::isfinite(cfg.chassis.inertiaDiagKgM2.y) ||
        !std::isfinite(cfg.chassis.inertiaDiagKgM2.z) || cfg.chassis.inertiaDiagKgM2.x < 0.f ||
        cfg.chassis.inertiaDiagKgM2.y < 0.f || cfg.chassis.inertiaDiagKgM2.z < 0.f) {
        cfg.chassis.inertiaDiagKgM2 = {};
    }
    if (!std::isfinite(cfg.battery.nominalVoltageV)) cfg.battery.nominalVoltageV = kNominalBatteryVoltageV;
    cfg.battery.nominalVoltageV =
        std::clamp(cfg.battery.nominalVoltageV, lim.minBatteryVoltageV, lim.maxBatteryVoltageV);

    if (cfg.chassis.primitives.size() > lim.maxPrimitives) cfg.chassis.primitives.resize(lim.maxPrimitives);
    for (PrimitiveSpec& p : cfg.chassis.primitives) {
        if (!finite(p.local)) p.local = Pose3{};
        p.sizeM.x = clampF(p.sizeM.x, 0.01f, 2.0f, 0.1f);
        p.sizeM.y = clampF(p.sizeM.y, 0.01f, 2.0f, 0.1f);
        p.sizeM.z = clampF(p.sizeM.z, 0.01f, 2.0f, 0.1f);
        p.radiusM = clampF(p.radiusM, 0.01f, 1.0f, 0.05f);
        p.heightM = clampF(p.heightM, 0.01f, 2.0f, 0.1f);
    }

    if (cfg.drivetrain.spec.wheels.size() > lim.maxWheels) cfg.drivetrain.spec.wheels.resize(lim.maxWheels);
    if (cfg.mechanisms.size() > lim.maxMechanisms) cfg.mechanisms.resize(lim.maxMechanisms);
    if (cfg.zones.size() > lim.maxZones) cfg.zones.resize(lim.maxZones);

    for (WheelSpec& w : cfg.drivetrain.spec.wheels) {
        w.radiusM = clampF(w.radiusM, lim.minWheelRadiusM, lim.maxWheelRadiusM, static_cast<float>(kDefaultWheelRadiusM));
        w.widthM = clampF(w.widthM, 0.01f, 0.20f, 0.038f);
        w.positionM.x = clampF(w.positionM.x, -0.75f, 0.75f, 0.f);
        w.positionM.y = clampF(w.positionM.y, -0.75f, 0.75f, 0.f);
        w.positionM.z = clampF(w.positionM.z, 0.0f, 0.40f, w.radiusM);
        w.driveGearRatio = clampF(w.driveGearRatio, lim.minGearRatio, lim.maxGearRatio, 6.75f);
        w.steerGearRatio = clampF(w.steerGearRatio, lim.minGearRatio, lim.maxGearRatio, 12.8f);
        w.driveMotorCount = std::clamp(w.driveMotorCount, 1, lim.maxMotorsPerWheel);
        w.tire.mu = clampF(w.tire.mu, 0.1f, lim.maxTireFriction, 1.0f);
    }

    // Prune any motion links whose endpoints no longer exist after truncation.
    std::erase_if(cfg.motionLinks, [&](const MotionLink& link) {
        auto validOwner = [&](const SlotAddress& addr) {
            if (addr.owner == slot_owner::kDrivetrain) return !cfg.drivetrain.spec.wheels.empty();
            return cfg.findMechanism(addr.owner) != nullptr;
        };
        return !validOwner(link.source) || !validOwner(link.target) || !std::isfinite(link.ratio);
    });
}

// Produces a compact, self-contained RobotConfig for network replication (RobotSpecSync):
// strips local-only metadata (mappings, cameras, sensors, startPositions, motionLinks) that remote
// proxies never need, keeping wire payloads small (~1-3 KiB) and immune to motion-link build errors.
inline RobotConfig stripConfigForRemoteProxy(RobotConfig cfg, const RemoteSpecLimits& lim = {}) {
    cfg.robotMappings.clear();
    cfg.drivetrain.mappings.clear();
    for (MechanismConfig& m : cfg.mechanisms) m.mappings.clear();
    cfg.motionLinks.clear();
    cfg.cameras.clear();
    cfg.sensors.clear();
    cfg.startPositions.clear();
    cfg.startPose.reset();
    clampRemoteRobotSpec(cfg, lim);
    return cfg;
}

}  // namespace wpiemu::sdk
