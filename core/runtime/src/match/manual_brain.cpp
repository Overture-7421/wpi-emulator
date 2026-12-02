#include "wpiemu/core/match/manual_brain.h"

#include <algorithm>
#include <cmath>

#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/dynamics/motor_model.h"

namespace wpiemu::core::match {
namespace {

using namespace wpiemu::sdk;

double readAxis(const std::array<proto::JoystickState, 6>& sticks, const ManualAxisBinding& b) {
    if (b.joystick < 0 || b.joystick >= 6 || b.axis < 0) return 0.0;
    const proto::JoystickState& js = sticks[static_cast<std::size_t>(b.joystick)];
    if (!js.present || static_cast<std::size_t>(b.axis) >= js.axes.size()) return 0.0;
    double raw = static_cast<double>(js.axes[static_cast<std::size_t>(b.axis)]);
    if (!std::isfinite(raw)) return 0.0;
    raw = std::clamp(raw, -1.0, 1.0);
    if (b.invert) raw = -raw;
    const double db = std::clamp(b.deadband, 0.0, 0.9);
    if (std::abs(raw) <= db) return 0.0;
    const double scaled = (std::abs(raw) - db) / (1.0 - db);
    return std::copysign(scaled, raw) * b.scale;
}

bool readButton(const std::array<proto::JoystickState, 6>& sticks, const ManualButtonBinding& b) {
    if (b.joystick < 0 || b.joystick >= 6 || b.button <= 0 || b.button > 32) return false;
    const proto::JoystickState& js = sticks[static_cast<std::size_t>(b.joystick)];
    if (!js.present) return false;
    return (js.buttons & (1u << static_cast<unsigned>(b.button - 1))) != 0u;
}

Value axisToValue(const ManualAxisBinding& a) {
    Value o = Value::makeObject();
    o["joystick"] = a.joystick;
    o["axis"] = a.axis;
    o["deadband"] = a.deadband;
    o["scale"] = a.scale;
    o["invert"] = a.invert;
    return o;
}

ManualAxisBinding axisFromValue(const Value* v, ManualAxisBinding def) {
    if (!v || !v->isObject()) return def;
    def.joystick = static_cast<int>(getDouble(*v, "joystick", def.joystick));
    def.axis = static_cast<int>(getDouble(*v, "axis", def.axis));
    def.deadband = getDouble(*v, "deadband", def.deadband);
    def.scale = getDouble(*v, "scale", def.scale);
    if (const Value* inv = v->find("invert"); inv && inv->isBool()) def.invert = inv->asBool(def.invert);
    return def;
}

}  // namespace

ManualInputMap ManualInputMap::defaultFor(const RobotConfig& config) {
    ManualInputMap map;
    int nextBtn = 1;
    for (const MechanismConfig& m : config.mechanisms) {
        if (m.id.empty()) continue;
        ManualMechanismBinding b;
        b.mechanismId = m.id;
        b.motorSlot = "motor";
        b.forwardButton = {0, nextBtn <= 10 ? nextBtn++ : 0};
        b.reverseButton = {0, nextBtn <= 10 ? nextBtn++ : 0};
        map.mechanisms.push_back(std::move(b));
    }
    return map;
}

Value ManualInputMap::toValue() const {
    Value root = Value::makeObject();
    root["fieldRelative"] = fieldRelative;
    root["maxLinearSpeedMps"] = maxLinearSpeedMps;
    root["maxOmegaRadPerS"] = maxOmegaRadPerS;
    root["forwardAxis"] = axisToValue(forwardAxis);
    root["strafeAxis"] = axisToValue(strafeAxis);
    root["turnAxis"] = axisToValue(turnAxis);
    Value mechs = Value::makeArray();
    for (const ManualMechanismBinding& m : mechanisms) {
        Value o = Value::makeObject();
        o["mechanismId"] = m.mechanismId;
        o["motorSlot"] = m.motorSlot;
        o["forwardJoystick"] = m.forwardButton.joystick;
        o["forwardButton"] = m.forwardButton.button;
        o["reverseJoystick"] = m.reverseButton.joystick;
        o["reverseButton"] = m.reverseButton.button;
        o["forwardVoltageV"] = m.forwardVoltageV;
        o["reverseVoltageV"] = m.reverseVoltageV;
        o["toggle"] = m.toggle;
        mechs.push_back(std::move(o));
    }
    root["mechanisms"] = std::move(mechs);
    return root;
}

ManualInputMap ManualInputMap::fromValue(const Value& v, const RobotConfig& fallbackConfig) {
    ManualInputMap out = defaultFor(fallbackConfig);
    if (!v.isObject()) return out;
    if (const Value* fr = v.find("fieldRelative"); fr && fr->isBool()) out.fieldRelative = fr->asBool(true);
    out.maxLinearSpeedMps = std::clamp(getDouble(v, "maxLinearSpeedMps", out.maxLinearSpeedMps), 0.5, 8.0);
    out.maxOmegaRadPerS = std::clamp(getDouble(v, "maxOmegaRadPerS", out.maxOmegaRadPerS), 0.5, 16.0);
    out.forwardAxis = axisFromValue(v.find("forwardAxis"), out.forwardAxis);
    out.strafeAxis = axisFromValue(v.find("strafeAxis"), out.strafeAxis);
    out.turnAxis = axisFromValue(v.find("turnAxis"), out.turnAxis);
    if (const Value* mechs = v.find("mechanisms"); mechs && mechs->isArray()) {
        out.mechanisms.clear();
        for (const Value& item : mechs->array()) {
            if (!item.isObject()) continue;
            ManualMechanismBinding b;
            if (const Value* id = item.find("mechanismId"); id && id->isString()) b.mechanismId = id->asString();
            if (b.mechanismId.empty()) continue;
            if (const Value* sl = item.find("motorSlot"); sl && sl->isString() && !sl->asString().empty())
                b.motorSlot = sl->asString();
            b.forwardButton.joystick = static_cast<int>(getDouble(item, "forwardJoystick", 0));
            b.forwardButton.button = static_cast<int>(getDouble(item, "forwardButton", 0));
            b.reverseButton.joystick = static_cast<int>(getDouble(item, "reverseJoystick", 0));
            b.reverseButton.button = static_cast<int>(getDouble(item, "reverseButton", 0));
            b.forwardVoltageV = std::clamp(getDouble(item, "forwardVoltageV", 10.0), -12.0, 12.0);
            b.reverseVoltageV = std::clamp(getDouble(item, "reverseVoltageV", -10.0), -12.0, 12.0);
            if (const Value* t = item.find("toggle"); t && t->isBool()) b.toggle = t->asBool(false);
            out.mechanisms.push_back(std::move(b));
        }
    }
    return out;
}

std::vector<WheelCommand> WheelSetpointController::compute(const DrivetrainSpec& spec,
                                                           std::span<const WheelSetpoint> setpoints,
                                                           std::span<const WheelState> states,
                                                           double nominalVoltageV) {
    const std::size_t n = spec.wheels.size();
    std::vector<WheelCommand> out(n);
    const double vMax = std::clamp(nominalVoltageV, 6.0, 13.0);

    for (std::size_t i = 0; i < n && i < setpoints.size(); ++i) {
        const WheelSpec& w = spec.wheels[i];
        const WheelSetpoint& sp = setpoints[i];
        const double curOmega = i < states.size() ? states[i].driveWheelOmegaRadPerSec : 0.0;
        const double gear = std::max(static_cast<double>(w.driveGearRatio), 1e-3);
        const double freeSpeedRadS = std::max(w.driveMotor.freeSpeedRadPerSec, 1.0);
        const double kv = w.driveMotor.nominalVoltageV / (freeSpeedRadS / gear);
        const double errOmega = sp.wheelOmegaRadPerS - curOmega;
        const double driveV = std::clamp(kv * sp.wheelOmegaRadPerS + 0.12 * kv * errOmega, -vMax, vMax);
        out[i].driveVoltageV = driveV;

        if (spec.kind == drivetrain_kind::kSwerve && isSteered(w)) {
            const double curAngle = i < states.size() ? states[i].steerAngleRad : 0.0;
            const double curSteerOmega = i < states.size() ? states[i].steerOmegaRadPerSec : 0.0;
            const double angleErr = wrapAngleRad(sp.steerAngleRad - curAngle);
            const double steerV = std::clamp(14.0 * angleErr - 0.35 * curSteerOmega, -vMax, vMax);
            out[i].steerVoltageV = steerV;
        }
    }
    return out;
}

ManualBrain::ManualBrain(ManualInputMap map) : map_(std::move(map)) {}

void ManualBrain::setInputMap(ManualInputMap map) {
    std::lock_guard lock(mutex_);
    map_ = std::move(map);
    toggleLatched_.assign(map_.mechanisms.size(), false);
    prevButton_.assign(map_.mechanisms.size(), false);
}

ManualInputMap ManualBrain::inputMap() const {
    std::lock_guard lock(mutex_);
    return map_;
}

void ManualBrain::setExternalJoysticks(const std::array<proto::JoystickState, 6>& joysticks) {
    std::lock_guard lock(mutex_);
    externalJoysticks_ = joysticks;
    useExternal_ = true;
}

void ManualBrain::clearExternalJoysticks() {
    std::lock_guard lock(mutex_);
    useExternal_ = false;
    externalJoysticks_ = {};
}

void ManualBrain::reset() {
    std::lock_guard lock(mutex_);
    std::fill(toggleLatched_.begin(), toggleLatched_.end(), false);
    std::fill(prevButton_.begin(), prevButton_.end(), false);
}

void ManualBrain::produce(const RobotActuationContext& ctx, RobotActuatorOutput& out) {
    out.wheelCommands.clear();
    out.slotVoltages.clear();
    if (!ctx.connected || !ctx.ds.enabled || ctx.ds.eStop) {
        out.neutral = true;
        return;
    }

    ManualInputMap localMap;
    std::array<proto::JoystickState, 6> sticks;
    {
        std::lock_guard lock(mutex_);
        localMap = map_;
        sticks = useExternal_ ? externalJoysticks_ : ctx.ds.joysticks;
        if (toggleLatched_.size() != map_.mechanisms.size()) {
            toggleLatched_.assign(map_.mechanisms.size(), false);
            prevButton_.assign(map_.mechanisms.size(), false);
        }
    }

    out.neutral = false;

    // 1. Drivetrain kinematics -> WheelSetpointController
    if (ctx.drivetrain != nullptr && !ctx.config.drivetrain.spec.wheels.empty()) {
        double fwd = readAxis(sticks, localMap.forwardAxis);
        double strafe = readAxis(sticks, localMap.strafeAxis);
        const double turn = readAxis(sticks, localMap.turnAxis);
        // On Red alliance facing -X from the Red driver station, flip driver perspective when field-relative.
        if (localMap.fieldRelative && proto::allianceOf(ctx.ds.station) == Alliance::Red) {
            fwd = -fwd;
            strafe = -strafe;
        }
        ChassisSpeeds cmd{fwd * localMap.maxLinearSpeedMps, strafe * localMap.maxLinearSpeedMps,
                          turn * localMap.maxOmegaRadPerS};
        if (localMap.fieldRelative) cmd = fieldToRobotSpeeds(cmd, static_cast<double>(ctx.chassisPose.rotation.yaw()));

        const auto states = ctx.drivetrain->wheelStates();
        std::vector<double> currentSteer;
        currentSteer.reserve(states.size());
        for (const WheelState& ws : states) currentSteer.push_back(ws.steerAngleRad);

        const auto setpoints =
            computeWheelSetpoints(ctx.config.drivetrain.spec, cmd, localMap.maxLinearSpeedMps, currentSteer);
        out.wheelCommands = WheelSetpointController::compute(
            ctx.config.drivetrain.spec, setpoints, states, ctx.config.battery.nominalVoltageV);
    }

    // 2. Mechanisms -> direct slot voltages
    std::lock_guard lock(mutex_);
    for (std::size_t i = 0; i < localMap.mechanisms.size(); ++i) {
        const ManualMechanismBinding& b = localMap.mechanisms[i];
        const bool fwdPressed = readButton(sticks, b.forwardButton);
        const bool revPressed = readButton(sticks, b.reverseButton);
        double volts = 0.0;
        if (b.toggle) {
            if (fwdPressed && !prevButton_[i]) toggleLatched_[i] = !toggleLatched_[i];
            prevButton_[i] = fwdPressed;
            volts = toggleLatched_[i] ? b.forwardVoltageV : (revPressed ? b.reverseVoltageV : 0.0);
        } else {
            if (fwdPressed) volts = b.forwardVoltageV;
            else if (revPressed) volts = b.reverseVoltageV;
        }
        out.slotVoltages.emplace_back(SlotAddress{b.mechanismId, b.motorSlot}, volts);
    }
}

}  // namespace wpiemu::core::match
