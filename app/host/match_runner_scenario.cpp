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

bool readBool(const sdk::Value& obj, const char* key, bool def) {
    const auto* v = obj.find(key);
    return (v && v->isBool()) ? v->asBool(def) : def;
}

sdk::Vec3 readVec3(const sdk::Value& obj, const char* key) {
    const auto* v = obj.find(key);
    if (!v) return {};
    if (v->isArray()) {
        const auto& a = v->array();
        const float x = (a.size() > 0 && a[0].isNumber()) ? static_cast<float>(a[0].asDouble(0.0)) : 0.f;
        const float y = (a.size() > 1 && a[1].isNumber()) ? static_cast<float>(a[1].asDouble(0.0)) : 0.f;
        const float z = (a.size() > 2 && a[2].isNumber()) ? static_cast<float>(a[2].asDouble(0.0)) : 0.f;
        return {x, y, z};
    }
    if (v->isObject()) {
        return {
            static_cast<float>(readNumber(*v, "x", 0.0)),
            static_cast<float>(readNumber(*v, "y", 0.0)),
            static_cast<float>(readNumber(*v, "z", 0.0)),
        };
    }
    return {};
}

bool parseDriver(const sdk::Value& drv, MatchScenario& out, std::string& err) {
    if (!drv.isObject()) {
        err = "Scenario driver must be an object";
        return false;
    }
    const std::string type = readString(drv, "type", "synthetic");
    if (type == "synthetic") out.driverType = DriverType::Synthetic;
    else if (type == "script") out.driverType = DriverType::Script;
    else if (type == "none") out.driverType = DriverType::None;
    else {
        err = "Unknown driver.type: " + type;
        return false;
    }
    if (const auto* segs = drv.find("segments"); segs != nullptr) {
        if (!segs->isArray()) {
            err = "Scenario driver.segments must be an array";
            return false;
        }
        for (const auto& item : segs->array()) {
            if (!item.isObject()) {
                err = "Each driver.segments entry must be an object";
                return false;
            }
            DriverScriptSegment s;
            s.startS = readNumber(item, "startS", 0.0);
            s.endS = readNumber(item, "endS", s.startS);
            s.lx = readNumber(item, "lx", 0.0);
            s.ly = readNumber(item, "ly", 0.0);
            s.rx = readNumber(item, "rx", 0.0);
            s.lt = readNumber(item, "lt", 0.0);
            s.rt = readNumber(item, "rt", 0.0);
            s.lb = readBool(item, "lb", false);
            s.rb = readBool(item, "rb", false);
            s.btnA = readBool(item, "btnA", false);
            s.btnB = readBool(item, "btnB", false);
            s.btnX = readBool(item, "btnX", false);
            s.btnY = readBool(item, "btnY", false);
            s.view = readBool(item, "view", false);
            s.menu = readBool(item, "menu", false);
            s.phaseLabel = readString(item, "phaseLabel", "SCRIPT");
            if (!std::isfinite(s.startS) || !std::isfinite(s.endS) || s.endS < s.startS) {
                err = "Scenario driver.segments entry has invalid startS/endS";
                return false;
            }
            out.driverScript.push_back(std::move(s));
        }
    }
    return true;
}

bool parseDisturbances(const sdk::Value& arr, MatchScenario& out, std::string& err) {
    if (!arr.isArray()) {
        err = "Scenario disturbances must be an array";
        return false;
    }
    for (const auto& item : arr.array()) {
        if (!item.isObject()) {
            err = "Each disturbances entry must be an object";
            return false;
        }
        ChassisDisturbance d;
        d.startS = readNumber(item, "startS", 0.0);
        d.durationS = readNumber(item, "durationS", 0.0);
        d.forceN = readVec3(item, "forceN");
        d.torqueNm = readVec3(item, "torqueNm");
        d.robotRelative = readBool(item, "robotRelative", false);
        if (!std::isfinite(d.startS) || !std::isfinite(d.durationS) || d.startS < 0.0 || d.durationS < 0.0) {
            err = "Scenario disturbance has invalid startS/durationS";
            return false;
        }
        out.disturbances.push_back(d);
    }
    return true;
}

void parseWorldOverrides(const sdk::Value& w, MatchScenario& out) {
    out.tireMu = readNumber(w, "tireMu", -1.0);
    out.massKg = readNumber(w, "massKg", -1.0);
    out.comHeightM = readNumber(w, "comHeightM", -1.0);
    out.batteryResistanceOhm = readNumber(w, "batteryResistanceOhm", -1.0);
    out.batteryNominalV = readNumber(w, "batteryNominalV", -1.0);
    if (const auto* mbe = w.find("mainBreakerEnabled"); mbe && mbe->isBool()) {
        out.mainBreakerEnabled = mbe->asBool(false);
    }
    out.mainBreakerRatingA = readNumber(w, "mainBreakerRatingA", -1.0);
    out.cameraPosNoiseM = readNumber(w, "cameraPosNoiseM", -1.0);
    out.cameraYawNoiseDeg = readNumber(w, "cameraYawNoiseDeg", -1.0);
    if (const auto* cr = w.find("couplingGearRatio"); cr && cr->isNumber() && std::isfinite(cr->asDouble(0.0))) {
        out.couplingGearRatio = cr->asDouble(0.0);
    }
    if (const auto* tp = w.find("terrainPatches"); tp && tp->isArray()) {
        for (const auto& item : tp->array()) {
            if (!item.isObject()) continue;
            sdk::TerrainPatch p;
            p.name = readString(item, "name", "patch");
            p.centerM = readVec3(item, "centerM");
            p.lengthM = static_cast<float>(readNumber(item, "lengthM", 1.0));
            p.widthM = static_cast<float>(readNumber(item, "widthM", 2.0));
            p.ridgeHeightM = static_cast<float>(readNumber(item, "ridgeHeightM", 0.15));
            p.plateauLengthM = static_cast<float>(readNumber(item, "plateauLengthM", 0.0));
            p.yawRad = static_cast<float>(readNumber(item, "yawRad", 0.0));
            p.frictionScale = static_cast<float>(readNumber(item, "frictionScale", 1.0));
            out.terrainPatches.push_back(std::move(p));
        }
    }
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
    if (const auto* dur = root.find("durationS"); dur != nullptr) {
        if (!dur->isNumber() || !std::isfinite(dur->asDouble(-1.0)) || dur->asDouble(-1.0) <= 0.0) {
            err = "Scenario durationS must be a finite positive number";
            return false;
        }
        out.durationS = dur->asDouble(-1.0);
    }
    if (const auto* tail = root.find("tailDisabledS"); tail != nullptr) {
        if (!tail->isNumber() || !std::isfinite(tail->asDouble(-1.0)) || tail->asDouble(-1.0) < 0.0) {
            err = "Scenario tailDisabledS must be finite and >= 0";
            return false;
        }
        out.tailDisabledS = tail->asDouble(0.0);
    }
    if (const auto* drv = root.find("driver"); drv != nullptr) {
        if (!parseDriver(*drv, out, err)) return false;
    } else if (out.mode == "script") {
        out.driverType = DriverType::Script;
    }
    if (const auto* dist = root.find("disturbances"); dist != nullptr) {
        if (!parseDisturbances(*dist, out, err)) return false;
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
    if (sc.mode == "benchmark" || sc.mode == "script") {
        // Pure open carpet (no hubs/fuel/obstacles) for clean driveability / scripted maneuvers.
        cfg.gamePluginId = "__open_carpet__";
        cfg.zones.clear();
        cfg.sensors.clear();
    }
    if (!sc.gamePluginIdOverride.empty()) {
        cfg.gamePluginId = sc.gamePluginIdOverride;
        if (cfg.gamePluginId == "__open_carpet__") {
            cfg.zones.clear();
            cfg.sensors.clear();
        }
    }
    if (sc.massKg > 0.0) cfg.chassis.massKg = static_cast<float>(sc.massKg);
    if (sc.comHeightM > 0.0) cfg.chassis.comHeightM = static_cast<float>(sc.comHeightM);
    if (sc.tireMu > 0.0) {
        for (auto& w : cfg.drivetrain.spec.wheels) w.tire.mu = static_cast<float>(sc.tireMu);
    }
    if (sc.couplingGearRatio.has_value()) {
        for (auto& w : cfg.drivetrain.spec.wheels) w.couplingGearRatio = static_cast<float>(*sc.couplingGearRatio);
    }
    if (!sc.terrainPatches.empty()) {
        cfg.sim.terrainPatches = sc.terrainPatches;
    }
    if (sc.batteryResistanceOhm > 0.0) cfg.battery.internalResistanceOhm = sc.batteryResistanceOhm;
    if (sc.batteryNominalV > 0.0) cfg.battery.nominalVoltageV = sc.batteryNominalV;
    if (sc.mainBreakerEnabled.has_value()) cfg.battery.mainBreakerEnabled = *sc.mainBreakerEnabled;
    if (sc.mainBreakerRatingA > 0.0) cfg.battery.mainBreakerRatingA = sc.mainBreakerRatingA;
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
