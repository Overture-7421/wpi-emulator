#include "host/match_runner_telemetry.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "wpiemu/core/config/config_store.h"

namespace wpiemu::app::host {

namespace {

constexpr std::string_view kTruthHeader =
    "sim_t_abs,sim_t,phase,mode,enabled,x,y,yaw,vx,vy,omega,batt_v,batt_i,drive_i,mech_i,browned_out,"
    "fuel_count,score_blue,score_red,shots,hub_own_active,"
    "fl_load,fr_load,bl_load,br_load,fl_slip,fr_slip,bl_slip,br_slip,"
    "fl_lat,fr_lat,bl_lat,br_lat,fl_fx,fl_fy,fr_fx,fr_fy,bl_fx,bl_fy,br_fx,br_fy,"
    "fl_di,fr_di,bl_di,br_di,stick_lx,stick_ly,stick_rx,lt,rt,lb,"
    "pitch_rad,roll_rad,wx,wy,pdh_total_a,breaker_heat,breaker_tripped,wheels_coasting,"
    "fl_steer_rad,fr_steer_rad,bl_steer_rad,br_steer_rad\n";

}  // namespace

double hudNumber(const sdk::ISimSnapshot& snap, std::string_view key, double fallback) {
    const sdk::Value* v = snap.hudValue(key);
    if (!v) return fallback;
    if (v->isNumber()) return v->asDouble(fallback);
    if (v->isBool()) return v->asBool(false) ? 1.0 : 0.0;
    return fallback;
}

bool hudBool(const sdk::ISimSnapshot& snap, std::string_view key, bool fallback) {
    const sdk::Value* v = snap.hudValue(key);
    if (!v) return fallback;
    if (v->isBool()) return v->asBool(fallback);
    if (v->isNumber()) return v->asDouble(0.0) != 0.0;
    return fallback;
}

TruthWriter::TruthWriter(const std::filesystem::path& filePath) : out_(filePath) {
    if (out_.is_open()) out_ << kTruthHeader;
}

std::string_view TruthWriter::header() { return kTruthHeader; }

void TruthWriter::writeRow(double simS, double simRelS, std::string_view modeStr, bool enabled,
                           const sdk::ISimSnapshot& snap, const DriverInput& drvIn) {
    if (!out_.is_open()) return;
    const auto& ch = snap.chassis();
    const sdk::Euler euler = ch.pose.rotation.toEuler();
    const auto wheels = snap.wheels();
    auto wVal = [&](std::size_t idx, auto fn) -> double {
        return idx < wheels.size() ? static_cast<double>(fn(wheels[idx])) : 0.0;
    };
    int coastingWheels = 0;
    for (const auto& w : wheels) {
        if (w.driveCoast) ++coastingWheels;
    }

    char line[1400];
    std::snprintf(
        line, sizeof(line),
        "%.4f,%.4f,%s,%.*s,%d,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%d,"
        "%.0f,%.0f,%.0f,%.0f,%d,"
        "%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
        "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
        "%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%d,"
        "%.5f,%.5f,%.4f,%.4f,%.3f,%.4f,%d,%d,%.5f,%.5f,%.5f,%.5f\n",
        simS, simRelS, drvIn.phaseLabel.c_str(), static_cast<int>(modeStr.size()), modeStr.data(), enabled ? 1 : 0,
        static_cast<double>(ch.pose.position.x), static_cast<double>(ch.pose.position.y),
        static_cast<double>(euler.yawRad), static_cast<double>(ch.linearVelocity.x),
        static_cast<double>(ch.linearVelocity.y), static_cast<double>(ch.angularVelocity.z),
        snap.batteryVoltageV(), snap.batteryCurrentA(), snap.drivetrainCurrentA(), snap.mechanismCurrentA(),
        snap.brownedOut() ? 1 : 0, hudNumber(snap, "game_2026.fuel.count"), hudNumber(snap, "game_2026.score.blue"),
        hudNumber(snap, "game_2026.score.red"), hudNumber(snap, "game_2026.fuel.shots"),
        hudBool(snap, "game_2026.hub.own.active", true) ? 1 : 0,
        wVal(0, [](const auto& w) { return w.normalLoadN; }), wVal(1, [](const auto& w) { return w.normalLoadN; }),
        wVal(2, [](const auto& w) { return w.normalLoadN; }), wVal(3, [](const auto& w) { return w.normalLoadN; }),
        wVal(0, [](const auto& w) { return w.slipRatio; }), wVal(1, [](const auto& w) { return w.slipRatio; }),
        wVal(2, [](const auto& w) { return w.slipRatio; }), wVal(3, [](const auto& w) { return w.slipRatio; }),
        wVal(0, [](const auto& w) { return w.slipAngleTan; }), wVal(1, [](const auto& w) { return w.slipAngleTan; }),
        wVal(2, [](const auto& w) { return w.slipAngleTan; }), wVal(3, [](const auto& w) { return w.slipAngleTan; }),
        wVal(0, [](const auto& w) { return w.force.x; }), wVal(0, [](const auto& w) { return w.force.y; }),
        wVal(1, [](const auto& w) { return w.force.x; }), wVal(1, [](const auto& w) { return w.force.y; }),
        wVal(2, [](const auto& w) { return w.force.x; }), wVal(2, [](const auto& w) { return w.force.y; }),
        wVal(3, [](const auto& w) { return w.force.x; }), wVal(3, [](const auto& w) { return w.force.y; }),
        wVal(0, [](const auto& w) { return w.driveMotorCurrentA; }),
        wVal(1, [](const auto& w) { return w.driveMotorCurrentA; }),
        wVal(2, [](const auto& w) { return w.driveMotorCurrentA; }),
        wVal(3, [](const auto& w) { return w.driveMotorCurrentA; }), drvIn.lx, drvIn.ly, drvIn.rx, drvIn.lt, drvIn.rt,
        drvIn.lb ? 1 : 0, static_cast<double>(euler.pitchRad), static_cast<double>(euler.rollRad),
        static_cast<double>(ch.angularVelocity.x), static_cast<double>(ch.angularVelocity.y), snap.pdhTotalCurrentA(),
        snap.breakerHeat(), snap.breakerTripped() ? 1 : 0, coastingWheels,
        wVal(0, [](const auto& w) { return w.steerAngleRad; }),
        wVal(1, [](const auto& w) { return w.steerAngleRad; }),
        wVal(2, [](const auto& w) { return w.steerAngleRad; }),
        wVal(3, [](const auto& w) { return w.steerAngleRad; }));
    out_ << line;
}

void HudWriter::sample(double simS, double simRelS, const sdk::ISimSnapshot& snap) {
    const auto hud = snap.hud();
    for (const auto& h : hud) {
        if (!h.value.isNumber() && !h.value.isBool()) continue;
        if (std::find(keys_.begin(), keys_.end(), h.key) == keys_.end()) {
            keys_.push_back(h.key);
        }
    }
    if (keys_.empty()) return;
    Row row;
    row.simS = simS;
    row.simRelS = simRelS;
    row.values.reserve(keys_.size());
    for (const auto& k : keys_) row.values.push_back(hudNumber(snap, k, 0.0));
    rows_.push_back(std::move(row));
}

bool HudWriter::writeCsv(const std::filesystem::path& csvPath) const {
    if (keys_.empty()) return true;
    std::ofstream out(csvPath);
    if (!out.is_open()) return false;
    out << "sim_t_abs,sim_t";
    for (const auto& k : keys_) out << "," << k;
    out << "\n";
    char numBuf[64];
    for (const auto& row : rows_) {
        std::snprintf(numBuf, sizeof(numBuf), "%.4f,%.4f", row.simS, row.simRelS);
        out << numBuf;
        for (std::size_t i = 0; i < keys_.size(); ++i) {
            const double val = i < row.values.size() ? row.values[i] : 0.0;
            std::snprintf(numBuf, sizeof(numBuf), ",%.4f", val);
            out << numBuf;
        }
        out << "\n";
    }
    return out.good();
}

sdk::Value HudWriter::toValue(const sdk::ISimSnapshot* snapEnd) {
    sdk::Value obj = sdk::Value::makeObject();
    if (!snapEnd) return obj;
    for (const auto& h : snapEnd->hud()) {
        obj.object()[h.key] = h.value;
    }
    return obj;
}

bool HudWriter::writeFinalJson(const std::filesystem::path& jsonPath, const sdk::ISimSnapshot* snapEnd,
                               const sdk::IValueTextCodec& json) {
    const sdk::Value obj = toValue(snapEnd);
    return core::config::atomicWriteFile(jsonPath, json.dump(obj, true)).ok();
}

void RunMetricsAccumulator::resetPose(const sdk::ISimSnapshot* snap0) {
    if (!snap0) return;
    lastX_ = static_cast<double>(snap0->chassis().pose.position.x);
    lastY_ = static_cast<double>(snap0->chassis().pose.position.y);
    hasLastPos_ = true;
}

void RunMetricsAccumulator::observe(double dt, const sdk::ISimSnapshot& snap) {
    if (dt <= 0.0) return;
    const double battV = snap.batteryVoltageV();
    const double battI = snap.batteryCurrentA();
    const double drvI = snap.drivetrainCurrentA();
    totalAh_ += battI * dt / 3600.0;
    driveAh_ += drvI * dt / 3600.0;
    totalWh_ += battV * battI * dt / 3600.0;
    driveWh_ += battV * drvI * dt / 3600.0;
    minBattV_ = std::min(minBattV_, battV);
    peakTotalI_ = std::max(peakTotalI_, battI);
    peakDriveI_ = std::max(peakDriveI_, drvI);
    sumSqTotalI_ += battI * battI * dt;
    sumSqDriveI_ += drvI * drvI * dt;
    if (battV < 11.0) timeBelow11V_ += dt;
    sumDt_ += dt;
    brownouts_ = std::max(brownouts_, snap.brownoutCount());
    peakBreakerHeat_ = std::max(peakBreakerHeat_, snap.breakerHeat());
    breakerTripped_ = breakerTripped_ || snap.breakerTripped();

    const auto& pos = snap.chassis().pose.position;
    if (hasLastPos_) {
        distM_ += std::hypot(static_cast<double>(pos.x) - lastX_, static_cast<double>(pos.y) - lastY_);
    }
    lastX_ = static_cast<double>(pos.x);
    lastY_ = static_cast<double>(pos.y);
    hasLastPos_ = true;
}

sdk::Value RunMetricsAccumulator::buildMeta(const MatchScenario& sc, int wpilibYear, const std::string& activePlugin,
                                            double simDurationS, double startupWallS, double runWallS,
                                            const sdk::ISimSnapshot* snapEnd) const {
    const bool isRed = (sc.alliance == "red");
    const double scoreBlue = snapEnd ? hudNumber(*snapEnd, activePlugin + ".score.blue") : 0.0;
    const double scoreRed = snapEnd ? hudNumber(*snapEnd, activePlugin + ".score.red") : 0.0;
    const double shots = snapEnd ? hudNumber(*snapEnd, activePlugin + ".fuel.shots") : 0.0;
    const double rmsTotalI = sumDt_ > 0.0 ? std::sqrt(sumSqTotalI_ / sumDt_) : 0.0;
    const double rmsDriveI = sumDt_ > 0.0 ? std::sqrt(sumSqDriveI_ / sumDt_) : 0.0;

    sdk::Value meta = sdk::Value::makeObject();
    auto& m = meta.object();
    m["variant"] = sdk::Value(sc.variant);
    m["scenario"] = sdk::Value(sc.name);
    m["mode"] = sdk::Value(sc.mode);
    m["alliance"] = sdk::Value(sc.alliance);
    m["seed"] = sdk::Value(static_cast<std::int64_t>(sc.seed));
    m["year"] = sdk::Value(static_cast<std::int64_t>(wpilibYear));
    m["activePlugin"] = sdk::Value(activePlugin);
    m["timeScale"] = sdk::Value(sc.timeScale);
    m["realtimeClock"] = sdk::Value(sc.realtimeClock);
    m["tailDisabledS"] = sdk::Value(sc.tailDisabledS);
    m["simDurationS"] = sdk::Value(simDurationS);
    m["startupWallS"] = sdk::Value(startupWallS);
    m["runWallS"] = sdk::Value(runWallS);
    m["speedup"] = sdk::Value(simDurationS / std::max(runWallS, 1e-6));
    m["totalAh"] = sdk::Value(totalAh_);
    m["driveAh"] = sdk::Value(driveAh_);
    m["totalWh"] = sdk::Value(totalWh_);
    m["driveWh"] = sdk::Value(driveWh_);
    m["distanceM"] = sdk::Value(distM_);
    m["whPerMeter"] = sdk::Value(distM_ > 1e-3 ? driveWh_ / distM_ : 0.0);
    m["minBattV"] = sdk::Value(minBattV_);
    m["timeBelow11V"] = sdk::Value(timeBelow11V_);
    m["brownouts"] = sdk::Value(static_cast<std::int64_t>(brownouts_));
    m["peakTotalI"] = sdk::Value(peakTotalI_);
    m["peakDriveI"] = sdk::Value(peakDriveI_);
    m["rmsTotalI"] = sdk::Value(rmsTotalI);
    m["rmsDriveI"] = sdk::Value(rmsDriveI);
    m["peakBreakerHeat"] = sdk::Value(peakBreakerHeat_);
    m["breakerTripped"] = sdk::Value(breakerTripped_);
    m["scoreBlue"] = sdk::Value(scoreBlue);
    m["scoreRed"] = sdk::Value(scoreRed);
    m["scoreOwn"] = sdk::Value(isRed ? scoreRed : scoreBlue);
    m["scoreOpponent"] = sdk::Value(isRed ? scoreBlue : scoreRed);
    m["shots"] = sdk::Value(shots);
    m["hud"] = HudWriter::toValue(snapEnd);
    return meta;
}

}  // namespace wpiemu::app::host
