#include "host/match_runner_scenario.h"

#include <algorithm>
#include <cmath>

#include "wpiemu/core/config/config_store.h"

namespace wpiemu::app::host {

namespace fs = std::filesystem;

namespace {

std::string readString(const sdk::Value& obj, const char* key, std::string def = "") {
    const auto* v = obj.find(key);
    return (v && v->isString()) ? v->asString() : std::move(def);
}

double readNumber(const sdk::Value& obj, const char* key, double def) {
    const auto* v = obj.find(key);
    return (v && v->isNumber()) ? v->asDouble(def) : def;
}

void parseWorldOverrides(const sdk::Value& w, MatchScenario& out) {
    out.tireMu = readNumber(w, "tireMu", -1.0);
    out.massKg = readNumber(w, "massKg", -1.0);
    out.comHeightM = readNumber(w, "comHeightM", -1.0);
    out.batteryResistanceOhm = readNumber(w, "batteryResistanceOhm", -1.0);
    out.batteryNominalV = readNumber(w, "batteryNominalV", -1.0);
    out.cameraPosNoiseM = readNumber(w, "cameraPosNoiseM", -1.0);
    out.cameraYawNoiseDeg = readNumber(w, "cameraYawNoiseDeg", -1.0);
    if (const auto* gp = w.find("gamePluginId"); gp && gp->isString()) {
        out.gamePluginIdOverride = gp->asString();
    }
}

}  // namespace

bool parseMatchScenario(const sdk::Value& root, MatchScenario& out, std::string& err) {
    if (!root.isObject()) {
        err = "Invalid scenario JSON";
        return false;
    }
    out = MatchScenario{};
    out.projectDir = fs::path(readString(root, "projectDir"));
    out.outputDir = fs::path(readString(root, "outputDir"));
    out.variant = readString(root, "variant", out.variant);
    out.name = readString(root, "name", out.name);
    out.mode = readString(root, "mode", out.mode);
    out.alliance = readString(root, "alliance", out.alliance);
    out.seed = static_cast<std::uint64_t>(std::max(1.0, readNumber(root, "seed", 1.0)));
    out.firstInactiveHub = readString(root, "firstInactiveHub", out.firstInactiveHub);
    out.launchMode = readString(root, "launchMode", out.launchMode);
    if (const std::string rf = readString(root, "readyFile"); !rf.empty()) out.readyFile = fs::path(rf);
    if (const std::string sf = readString(root, "startedFile"); !sf.empty()) out.startedFile = fs::path(sf);

    if (const auto* ts = root.find("timeScale"); ts != nullptr) {
        if (!ts->isNumber()) {
            err = "Scenario timeScale must be a number";
            return false;
        }
        const double val = ts->asDouble(-1.0);
        if (!std::isfinite(val) || val < 0.0) {
            err = "Scenario timeScale must be finite and >= 0";
            return false;
        }
        out.timeScale = val;
    }
    if (const auto* rc = root.find("realtimeClock"); rc != nullptr) {
        if (!rc->isBool()) {
            err = "Scenario realtimeClock must be a boolean";
            return false;
        }
        out.realtimeClock = rc->asBool(false);
    }

    if (const auto* sp = root.find("startPose"); sp && sp->isObject()) {
        out.startPose = sdk::RobotStartPose{
            static_cast<float>(readNumber(*sp, "xM", 0.0)),
            static_cast<float>(readNumber(*sp, "yM", 0.0)),
            static_cast<float>(readNumber(*sp, "headingRad", 0.0)),
        };
        out.hasStartPose = true;
    }
    if (const auto* w = root.find("worldOverrides"); w && w->isObject()) {
        parseWorldOverrides(*w, out);
    }
    if (const auto* envObj = root.find("extraEnv"); envObj && envObj->isObject()) {
        const auto& eo = envObj->object();
        for (std::size_t i = 0; i < eo.size(); ++i) {
            if (eo.valueAt(i).isString()) {
                out.extraEnv[std::string(eo.keyAt(i))] = eo.valueAt(i).asString();
            }
        }
    }
    if (out.projectDir.empty() || out.outputDir.empty()) {
        err = "Scenario requires projectDir and outputDir";
        return false;
    }
    return true;
}

bool loadMatchScenario(const fs::path& file, const sdk::IValueTextCodec& json, MatchScenario& out, std::string& err) {
    auto text = core::config::readTextFile(file);
    if (!text.ok()) {
        err = "Failed to read scenario: " + text.error().message;
        return false;
    }
    auto parsed = json.parse(text.value());
    if (!parsed.ok()) {
        err = "Invalid scenario JSON";
        return false;
    }
    return parseMatchScenario(parsed.value(), out, err);
}

void applyScenarioWorldOverrides(sdk::RobotConfig& cfg, const MatchScenario& sc) {
    if (sc.mode == "benchmark") {
        // Pure open carpet (no hubs/fuel/obstacles) for clean driveability maneuvers.
        cfg.gamePluginId = "__open_carpet__";
        cfg.zones.clear();
        cfg.sensors.clear();
    }
    if (!sc.gamePluginIdOverride.empty()) cfg.gamePluginId = sc.gamePluginIdOverride;
    if (sc.massKg > 0.0) cfg.chassis.massKg = static_cast<float>(sc.massKg);
    if (sc.comHeightM > 0.0) cfg.chassis.comHeightM = static_cast<float>(sc.comHeightM);
    if (sc.tireMu > 0.0) {
        for (auto& w : cfg.drivetrain.spec.wheels) w.tire.mu = static_cast<float>(sc.tireMu);
    }
    if (sc.batteryResistanceOhm > 0.0) cfg.battery.internalResistanceOhm = sc.batteryResistanceOhm;
    if (sc.batteryNominalV > 0.0) cfg.battery.nominalVoltageV = sc.batteryNominalV;
    if (sc.cameraPosNoiseM >= 0.0 || sc.cameraYawNoiseDeg >= 0.0) {
        for (auto& cam : cfg.cameras) {
            if (sc.cameraPosNoiseM >= 0.0) cam.positionNoiseM = static_cast<float>(sc.cameraPosNoiseM);
            if (sc.cameraYawNoiseDeg >= 0.0) cam.yawNoiseDeg = static_cast<float>(sc.cameraYawNoiseDeg);
        }
    }
    if (!sc.firstInactiveHub.empty()) {
        auto& sec = cfg.pluginSection("game_2026");
        if (!sec.data.isObject()) sec.data = sdk::Value::makeObject();
        sec.data.object()["firstInactiveHub"] = sdk::Value(sc.firstInactiveHub);
    }
}

}  // namespace wpiemu::app::host
