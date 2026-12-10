#include <cmath>
#include <string>

#include "config_validator_steps.h"
#include "wpiemu/sdk/config/config_checks.h"

namespace wpiemu::core::config::detail {

using namespace wpiemu::sdk;

void validateDrivetrain(const RobotConfig& c, const DrivetrainRegistry& drivetrains, const TireModelRegistry* tires,
                        std::vector<Issue>& out) {
    const DrivetrainSpec& spec = c.drivetrain.spec;
    if (!drivetrains.contains(spec.kind))
        add(out, Severity::Error, "drivetrain.kind", "unknown drivetrain kind '" + spec.kind + "'", issue_code::kDrivetrainKindUnknown);
    if (tires != nullptr && !tires->contains(spec.tireModel))
        add(out, Severity::Error, "drivetrain.tireModel", "unknown tire model '" + spec.tireModel + "'", issue_code::kTireModelUnknown);
    sdk::validateWheelSpecs(spec, out);
}

void validateSimSettings(const RobotConfig& c, std::vector<Issue>& out) {
    if (c.sim.stepUs <= 0 || kRobotPeriodUs % c.sim.stepUs != 0)
        add(out, Severity::Error, "sim.stepUs", "step must be positive and divide the 20 ms robot period evenly", issue_code::kSimInvalid);
    if (c.sim.physics.subSteps < 1) add(out, Severity::Error, "sim.physics.subSteps", "at least 1 sub-step", issue_code::kSimInvalid);
    const BatteryConfig& b = c.battery;
    if (!(b.nominalVoltageV > 0.0) || !std::isfinite(b.nominalVoltageV))
        add(out, Severity::Error, "battery.nominalVoltageV", "nominal voltage must be positive", issue_code::kBatteryInvalid);
    if (!(b.internalResistanceOhm >= 0.0) || !std::isfinite(b.internalResistanceOhm))
        add(out, Severity::Error, "battery.internalResistanceOhm", "resistance must be >= 0", issue_code::kBatteryInvalid);
    if (!(b.brownoutVoltageV >= 0.0) || b.brownoutVoltageV >= b.nominalVoltageV)
        add(out, Severity::Error, "battery.brownoutVoltageV", "brownout voltage must be in [0, nominal)", issue_code::kBatteryInvalid);
    if (!(b.mainBreakerRatingA > 0.0) || !std::isfinite(b.mainBreakerRatingA))
        add(out, Severity::Error, "battery.mainBreakerRatingA", "main breaker rating must be positive", issue_code::kBatteryInvalid);
    for (std::size_t i = 0; i < c.sim.terrainPatches.size(); ++i) {
        const TerrainPatch& p = c.sim.terrainPatches[i];
        const std::string base = "sim.terrainPatches[" + std::to_string(i) + "]";
        if (!finite(p.centerM) || !std::isfinite(p.yawRad))
            add(out, Severity::Error, base, "patch center and yaw must be finite", issue_code::kSimInvalid);
        if (!(p.lengthM > 0.f) || !std::isfinite(p.lengthM) || !(p.widthM > 0.f) || !std::isfinite(p.widthM) ||
            !(p.ridgeHeightM > 0.f) || !std::isfinite(p.ridgeHeightM))
            add(out, Severity::Error, base, "patch lengthM, widthM, and ridgeHeightM must be positive", issue_code::kSimInvalid);
        if (!(p.plateauLengthM >= 0.f) || !std::isfinite(p.plateauLengthM) || p.plateauLengthM >= p.lengthM)
            add(out, Severity::Error, base + ".plateauLengthM", "plateauLengthM must be in [0, lengthM)", issue_code::kSimInvalid);
        if (!(p.frictionScale > 0.f) || !std::isfinite(p.frictionScale))
            add(out, Severity::Error, base + ".frictionScale", "frictionScale must be positive", issue_code::kSimInvalid);
    }
}

}  // namespace wpiemu::core::config::detail
