#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "host/robot_session.h"
#include "wpiemu/core/config/config_store.h"
#include "wpiemu/core/config/config_validator.h"
#include "wpiemu/core/config/json_codec.h"
#include "wpiemu/core/config/robot_config_codec.h"
#include "wpiemu/core/mechanisms/mechanism_templates.h"
#include "wpiemu/core/physics/chassis_simulator.h"
#include "wpiemu/sdk/core/environment.h"
#include "wpiemu/sdk/game/builtin_plugins.h"
#include "wpiemu/sdk/season/builtin_seasons.h"

namespace fs = std::filesystem;
using namespace wpiemu;
using Clock = std::chrono::steady_clock;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFieldLengthM = 16.54;
constexpr double kFieldWidthM = 8.07;

struct HeadlessRegistries {
    sdk::GamePluginRegistry plugins;
    sdk::SeasonRegistry seasons;
    sdk::MechanismFactory mechanisms;
    sdk::DrivetrainRegistry drivetrains;
    sdk::TireModelRegistry tireModels;
    core::config::PluginRegistrar registrar{mechanisms};
    core::config::JsonValueCodec json;
    core::config::RobotConfigCodec codec;
    core::config::ConfigValidator validator{&tireModels, {}};
    core::config::ConfigPipeline pipeline{codec, validator, registrar, drivetrains, plugins};

    HeadlessRegistries() {
        (void)sdk::registerBuiltinGamePlugins(plugins);
        (void)sdk::registerBuiltinSeasons(seasons);
        (void)core::physics::registerPhysicsComponents(drivetrains, tireModels);
        (void)core::mechanisms::registerGenericMechanisms(mechanisms);
    }

    app::host::Registries view() {
        app::host::Registries r;
        r.plugins = &plugins;
        r.seasons = &seasons;
        r.mechanisms = &mechanisms;
        r.drivetrains = &drivetrains;
        r.tireModels = &tireModels;
        r.registrar = &registrar;
        r.pipeline = &pipeline;
        r.json = &json;
        return r;
    }
};

double elapsedS(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double>(b - a).count();
}

double wrapAngle(double rad) {
    while (rad > kPi) rad -= 2.0 * kPi;
    while (rad < -kPi) rad += 2.0 * kPi;
    return rad;
}

double hudNumber(const sdk::ISimSnapshot& snap, std::string_view key, double fallback = 0.0) {
    const sdk::Value* v = snap.hudValue(key);
    if (!v) return fallback;
    if (v->isNumber()) return v->asDouble(fallback);
    if (v->isBool()) return v->asBool(false) ? 1.0 : 0.0;
    return fallback;
}

bool hudBool(const sdk::ISimSnapshot& snap, std::string_view key, bool fallback = false) {
    const sdk::Value* v = snap.hudValue(key);
    if (!v) return fallback;
    if (v->isBool()) return v->asBool(fallback);
    if (v->isNumber()) return v->asDouble(0.0) != 0.0;
    return fallback;
}

struct Scenario {
    fs::path projectDir;
    fs::path outputDir;
    std::string variant = "default";
    std::string name = "default";
    std::string mode = "practice";  // practice | auto_only | benchmark
    std::string alliance = "blue";  // blue | red
    std::uint64_t seed = 1;
    std::string firstInactiveHub = "blue";
    bool hasStartPose = false;
    sdk::RobotStartPose startPose{4.51f, 0.52654f, 0.0f};
    std::string launchMode = "direct";  // direct | gradle
    fs::path readyFile;                 // if non-empty, wait paused until file appears (for NT auto selection)
    fs::path startedFile;               // if non-empty, create once robot connected & paused

    // Optional in-memory world overrides (never modify the project's robot.json)
    double tireMu = -1.0;
    double massKg = -1.0;
    double comHeightM = -1.0;
    double batteryResistanceOhm = -1.0;
    double batteryNominalV = -1.0;
    double cameraPosNoiseM = -1.0;
    double cameraYawNoiseDeg = -1.0;
    std::string gamePluginIdOverride;
    std::map<std::string, std::string> extraEnv;
};

bool loadScenario(const fs::path& file, const core::config::JsonValueCodec& json, Scenario& out, std::string& err) {
    auto text = core::config::readTextFile(file);
    if (!text.ok()) {
        err = "Failed to read scenario: " + text.error().message;
        return false;
    }
    auto parsed = json.parse(text.value());
    if (!parsed.ok() || !parsed.value().isObject()) {
        err = "Invalid scenario JSON";
        return false;
    }
    const auto& root = parsed.value();
    auto str = [&](const char* k, std::string def = "") -> std::string {
        const auto* v = root.find(k);
        return (v && v->isString()) ? v->asString() : def;
    };
    auto num = [&](const char* k, double def) -> double {
        const auto* v = root.find(k);
        return (v && v->isNumber()) ? v->asDouble(def) : def;
    };
    out.projectDir = fs::path(str("projectDir"));
    out.outputDir = fs::path(str("outputDir"));
    out.variant = str("variant", out.variant);
    out.name = str("name", out.name);
    out.mode = str("mode", out.mode);
    out.alliance = str("alliance", out.alliance);
    out.seed = static_cast<std::uint64_t>(std::max(1.0, num("seed", 1.0)));
    out.firstInactiveHub = str("firstInactiveHub", out.firstInactiveHub);
    out.launchMode = str("launchMode", out.launchMode);
    if (const std::string rf = str("readyFile"); !rf.empty()) out.readyFile = fs::path(rf);
    if (const std::string sf = str("startedFile"); !sf.empty()) out.startedFile = fs::path(sf);
    if (const auto* sp = root.find("startPose"); sp && sp->isObject()) {
        auto spNum = [&](const char* k) -> float {
            const auto* s = sp->find(k);
            return (s && s->isNumber()) ? static_cast<float>(s->asDouble(0.0)) : 0.f;
        };
        out.startPose = sdk::RobotStartPose{spNum("xM"), spNum("yM"), spNum("headingRad")};
        out.hasStartPose = true;
    }
    if (const auto* w = root.find("worldOverrides"); w && w->isObject()) {
        auto wn = [&](const char* k) -> double {
            const auto* f = w->find(k);
            return (f && f->isNumber()) ? f->asDouble(-1.0) : -1.0;
        };
        out.tireMu = wn("tireMu");
        out.massKg = wn("massKg");
        out.comHeightM = wn("comHeightM");
        out.batteryResistanceOhm = wn("batteryResistanceOhm");
        out.batteryNominalV = wn("batteryNominalV");
        out.cameraPosNoiseM = wn("cameraPosNoiseM");
        out.cameraYawNoiseDeg = wn("cameraYawNoiseDeg");
        if (const auto* gp = w->find("gamePluginId"); gp && gp->isString()) {
            out.gamePluginIdOverride = gp->asString();
        }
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

void applyWorldOverrides(sdk::RobotConfig& cfg, const Scenario& sc) {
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

// Synthetic closed-loop driver bot with human-like delay, stick smoothing, and seeded noise.
struct DriverInput {
    double lx = 0.0;  // Canonical axis 0 (-fieldY * allianceSign)
    double ly = 0.0;  // Canonical axis 1 (-fieldX * allianceSign)
    double rx = 0.0;  // Canonical axis 4 (-omega)
    double lt = 0.0;  // Canonical axis 2 (intake)
    double rt = 0.0;  // Canonical axis 3 (hub launch)
    bool lb = false;  // Canonical button 4 (left bumper)
    bool btnX = false;
    std::string phaseLabel = "IDLE";
};

class SyntheticDriver {
public:
    SyntheticDriver(bool isRed, std::uint64_t seed, bool benchmarkMode)
        : isRed_(isRed), allianceSign_(isRed ? -1.0 : 1.0), rng_(seed * 2654435761ULL + 17),
          noise_(0.0, 0.015), benchmark_(benchmarkMode) {}

    DriverInput step(double teleopT, double dt, const sdk::ISimSnapshot& snap) {
        DriverInput raw = benchmark_ ? stepBenchmark(teleopT) : stepMatch(teleopT, snap);
        if (benchmark_) {
            // Benchmarks use clean step/sine inputs (no human delay/noise) for objective scoring.
            return raw;
        }
        // Human-like 60 ms reaction delay + 40 ms low-pass + small seeded stick noise.
        delayQueue_.push_back(raw);
        while (delayQueue_.size() > 3) delayQueue_.pop_front();
        DriverInput delayed = delayQueue_.front();
        const double alpha = std::clamp(dt / (0.04 + dt), 0.0, 1.0);
        smoothLx_ += alpha * (delayed.lx - smoothLx_);
        smoothLy_ += alpha * (delayed.ly - smoothLy_);
        smoothRx_ += alpha * (delayed.rx - smoothRx_);
        DriverInput out = delayed;
        out.lx = std::clamp(smoothLx_ + (std::abs(delayed.lx) > 0.05 ? noise_(rng_) : 0.0), -1.0, 1.0);
        out.ly = std::clamp(smoothLy_ + (std::abs(delayed.ly) > 0.05 ? noise_(rng_) : 0.0), -1.0, 1.0);
        out.rx = std::clamp(smoothRx_ + (std::abs(delayed.rx) > 0.05 ? noise_(rng_) : 0.0), -1.0, 1.0);
        return out;
    }

private:
    std::pair<double, double> pt(double bx, double by) const {
        return isRed_ ? std::make_pair(kFieldLengthM - bx, kFieldWidthM - by) : std::make_pair(bx, by);
    }

    void fieldVelToStick(double vx, double vy, double omegaRadS, DriverInput& in) const {
        const double speed = std::hypot(vx, vy);
        if (speed > 0.05) {
            const double norm = std::clamp(speed / 4.39, 0.0, 1.0);
            double u = norm;
            for (int k = 0; k < 4; ++k) {
                const double f = 0.2 * u * u * u + 0.8 * u - norm;
                const double df = 0.6 * u * u + 0.8;
                u = std::clamp(u - f / df, 0.0, 1.0);
            }
            const double stickMag = 0.11 + (1.0 - 0.11) * u;
            const double fx = (vx / speed) * stickMag;
            const double fy = (vy / speed) * stickMag;
            in.ly = std::clamp(-allianceSign_ * fx, -1.0, 1.0);
            in.lx = std::clamp(-allianceSign_ * fy, -1.0, 1.0);
        }
        const double omegaRot = std::clamp(omegaRadS / (2.0 * kPi), -1.0, 1.0);
        if (std::abs(omegaRot) > 0.02) {
            const double mag = std::abs(omegaRot);
            const double u = 0.06 + (1.0 - 0.06) * mag;
            in.rx = std::clamp(-std::copysign(u, omegaRot), -1.0, 1.0);
        }
    }

    DriverInput driveToward(double x, double y, double yaw, double tx, double ty, double targetYaw,
                            double maxSpeed, const std::string& label, bool intake, bool spinTest = false) const {
        DriverInput in;
        in.phaseLabel = label;
        in.lt = intake ? 1.0 : 0.0;
        const double dx = tx - x;
        const double dy = ty - y;
        const double dist = std::hypot(dx, dy);
        double vx = 0.0, vy = 0.0;
        if (dist > 0.08) {
            const double spd = std::min(maxSpeed, 2.8 * dist);
            vx = (dx / dist) * spd;
            vy = (dy / dist) * spd;
        }
        const double omega = spinTest ? 4.2 : std::clamp(4.0 * wrapAngle(targetYaw - yaw), -5.0, 5.0);
        fieldVelToStick(vx, vy, omega, in);
        return in;
    }

    DriverInput stepMatch(double t, const sdk::ISimSnapshot& snap) {
        const auto& pos = snap.chassis().pose.position;
        const double x = pos.x, y = pos.y, yaw = snap.chassis().pose.rotation.yaw();
        const int fuel = static_cast<int>(std::lround(hudNumber(snap, "game_2026.fuel.count", 0.0)));
        const bool ownHubActive = hudBool(snap, "game_2026.hub.own.active", true);

        if (stateStartT_ < 0.0) stateStartT_ = t;
        const double dtState = t - stateStartT_;
        auto transition = [&](int nextState) {
            state_ = nextState;
            stateStartT_ = t;
        };

        const bool useBump = (cycle_ % 2 == 1);
        const bool upperSide = ((cycle_ / 2) % 2 == 1);
        const double laneY = upperSide ? (useBump ? 5.52 : 7.40) : (useBump ? 2.55 : 0.65);

        switch (state_) {
            case 0: {
                auto [tx, ty] = pt(7.8, laneY);
                const double targetYaw = isRed_ ? kPi : 0.0;
                if (std::hypot(tx - x, ty - y) < 0.55 || dtState > 4.5) {
                    transition(1);
                }
                return driveToward(x, y, yaw, tx, ty, targetYaw, 4.39,
                                   useBump ? "TRANSIT_BUMP_OUT" : "TRANSIT_TRENCH_OUT", true, useBump);
            }
            case 1: {
                double tx = 8.27, ty = 4.03;
                double bestD = 1e9;
                for (const auto& g : snap.entityGroups()) {
                    if (g.group == "fuel") {
                        for (const auto& fp : g.positions) {
                            if (fp.x > 5.5f && fp.x < 11.0f && fp.z < 0.35f) {
                                const double d = std::hypot(static_cast<double>(fp.x) - x, static_cast<double>(fp.y) - y);
                                if (d < bestD && d > 0.25) {
                                    bestD = d;
                                    tx = fp.x;
                                    ty = fp.y;
                                }
                            }
                        }
                    }
                }
                if (bestD > 1e8) {
                    auto [wx, wy] = pt(8.2, upperSide ? 5.2 : 2.8);
                    tx = wx;
                    ty = wy;
                }
                const double aimYaw = std::atan2(ty - y, tx - x);
                if (fuel >= 22 || dtState > 7.0) {
                    transition(ownHubActive ? 2 : 3);
                }
                return driveToward(x, y, yaw, tx, ty, aimYaw, 3.8, "NEUTRAL_INTAKE", true, false);
            }
            case 2: {
                auto [tx, ty] = pt(3.2, upperSide ? 5.1 : 2.9);
                const double targetYaw = isRed_ ? 0.0 : kPi;
                if (std::hypot(tx - x, ty - y) < 0.45 || dtState > 5.0) {
                    transition(4);
                }
                return driveToward(x, y, yaw, tx, ty, targetYaw, 4.39,
                                   useBump ? "TRANSIT_BUMP_BACK" : "TRANSIT_TRENCH_BACK", false, true);
            }
            case 3: {
                auto [tx, ty] = pt(6.8, upperSide ? 2.6 : 5.4);
                DriverInput in = driveToward(x, y, yaw, tx, ty, yaw, 2.5, "PASS_MOVING", false, false);
                in.lb = true;
                if (fuel <= 2 || ownHubActive || dtState > 4.5) {
                    ++cycle_;
                    transition(fuel > 6 && ownHubActive ? 2 : 0);
                }
                return in;
            }
            case 4: {
                DriverInput in;
                in.phaseLabel = "HUB_SHOT";
                in.rt = 1.0;
                if (fuel <= 0 || dtState > 4.0) {
                    transition(5);
                }
                return in;
            }
            case 5: {
                DriverInput in;
                in.phaseLabel = "REVERSAL_DRILL";
                const double dir = (dtState < 0.9) ? 1.0 : -1.0;
                fieldVelToStick(allianceSign_ * dir * 4.39, 0.0, 0.0, in);
                if (dtState >= 1.8) {
                    ++cycle_;
                    transition(0);
                }
                return in;
            }
            default:
                return DriverInput{};
        }
    }

    DriverInput stepBenchmark(double t) {
        DriverInput in;
        if (t < 1.0) {
            in.phaseLabel = "B0_SETTLE";
        } else if (t < 3.5) {
            in.phaseLabel = "B1_ACCEL_0_TO_FULL";
            in.ly = -1.0;
        } else if (t < 5.0) {
            in.phaseLabel = "B2_BRAKE_FROM_TOP";
        } else if (t < 7.0) {
            in.phaseLabel = "B3A_REV_FWD";
            in.ly = -1.0;
        } else if (t < 9.0) {
            in.phaseLabel = "B3B_REV_BACK";
            in.ly = 1.0;
        } else if (t < 10.5) {
            in.phaseLabel = "B4_STOP";
        } else if (t < 16.5) {
            in.phaseLabel = "B5_SLALOM";
            const double s = t - 10.5;
            in.ly = -0.75;
            in.lx = 0.85 * std::sin(2.0 * kPi * s / 2.0);
        } else if (t < 18.0) {
            in.phaseLabel = "B5_STOP";
        } else if (t < 24.0) {
            in.phaseLabel = "B6_CIRCLE_SPEED";
            const double ang = 1.4 * (t - 18.0);
            in.ly = -0.85 * std::cos(ang);
            in.lx = -0.85 * std::sin(ang);
        } else if (t < 25.5) {
            in.phaseLabel = "B6_STOP";
        } else if (t < 29.5) {
            in.phaseLabel = "B7_SPIN_TRANSLATE";
            in.ly = 0.80;
            in.rx = -0.75;
        } else if (t < 31.0) {
            in.phaseLabel = "B7_STOP";
        } else if (t < 34.0) {
            in.phaseLabel = "B8_AIM_HOLD";
            in.rt = 1.0;
        } else {
            in.phaseLabel = "B9_DONE";
        }
        return in;
    }

    bool isRed_;
    double allianceSign_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> noise_;
    bool benchmark_;
    int state_ = 0;
    int cycle_ = 0;
    double stateStartT_ = -1.0;
    std::deque<DriverInput> delayQueue_;
    double smoothLx_ = 0.0, smoothLy_ = 0.0, smoothRx_ = 0.0;
};

sdk::proto::JoystickState toXboxJoystick(const DriverInput& in) {
    sdk::proto::JoystickState js;
    js.present = true;
    // Canonical WPI Emulator Xbox layout (0=LX, 1=LY, 2=LT, 3=RT, 4=RX, 5=RY);
    // systemcore/hal_platform_abi.cpp remaps automatically to WPILib 2027 SDL3 ordering.
    js.axes = {
        static_cast<float>(in.lx),
        static_cast<float>(in.ly),
        static_cast<float>(in.lt),
        static_cast<float>(in.rt),
        static_cast<float>(in.rx),
        0.0f
    };
    js.povs = {-1};
    js.buttonCount = 10;
    js.buttons = 0;
    if (in.btnX) js.buttons |= (1u << 2);  // X
    if (in.lb) js.buttons |= (1u << 4);    // Left bumper
    return js;
}

fs::path resolveExecutableDir(const char* argv0) {
    if (argv0 != nullptr && argv0[0] != '\0') {
        std::error_code ec;
        const fs::path exe = fs::weakly_canonical(fs::path(argv0), ec);
        if (!ec && !exe.parent_path().empty()) return exe.parent_path();
    }
    return fs::path(WPIEMU_RUNNER_BIN_DIR);
}

void printUsage() {
    std::printf(
        "Usage: wpiemu_matchrunner --scenario <scenario.json>\n"
        "       wpiemu_matchrunner --version\n"
        "\n"
        "Runs an unmodified WPILib robot project headlessly at maximum speed,\n"
        "writing truth.csv, meta.json, and robot.log to the scenario's outputDir.\n"
        "Supported modes in scenario.json: practice (163 s), auto_only (20 s), benchmark (35 s).\n");
}

}  // namespace

int main(int argc, char** argv) {
    fs::path scenarioPath;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--version" || arg == "-v") {
            std::printf("wpiemu_matchrunner %s\n", WPIEMU_VERSION);
            return 0;
        }
        if (arg == "--help" || arg == "-h") {
            printUsage();
            return 0;
        }
        if (arg == "--scenario" && i + 1 < argc) {
            scenarioPath = argv[++i];
        }
    }
    if (scenarioPath.empty()) {
        printUsage();
        return 1;
    }

    HeadlessRegistries reg;
    Scenario sc;
    std::string err;
    if (!loadScenario(scenarioPath, reg.json, sc, err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 2;
    }

    fs::create_directories(sc.outputDir);
    core::config::FileConfigStore store(core::config::projectConfigPath(sc.projectDir), "project", reg.json, reg.codec);
    auto loaded = store.load();
    if (!loaded.ok()) {
        std::fprintf(stderr, "Failed to load project robot.json: %s\n", loaded.error().message.c_str());
        return 3;
    }
    sdk::RobotConfig config = std::move(loaded.value());
    applyWorldOverrides(config, sc);

    const fs::path exeDir = resolveExecutableDir(argc > 0 ? argv[0] : nullptr);
    const bool isRed = (sc.alliance == "red");
    app::host::Options opts;
    opts.projectDir = sc.projectDir;
    opts.extensionSearch.applicationDir = exeDir;
    opts.extensionSearch.buildTreeLibrary = fs::path(WPIEMU_RUNNER_BUILD_EXTENSION_PATH);
    opts.extensionSearch.buildTreeSeason = WPIEMU_RUNNER_BUILD_EXTENSION_YEAR;
    opts.allowWpilibYearMismatch = !sdk::readEnvironment("WPIEMU_EXTENSION").value_or(std::string()).empty();
    opts.launchMode = (sc.launchMode == "gradle")
                          ? core::launcher::LaunchMode::GradleInitScript
                          : core::launcher::LaunchMode::ExternalDirect;
    opts.scratchDir = sc.outputDir / "scratch";
    opts.extraGradleArgs = {"--no-daemon"};
    opts.extraEnv = sc.extraEnv;
    opts.timeScale = 0.0;
    opts.startPaused = !sc.readyFile.empty();
    if (sc.hasStartPose) opts.startPose = sc.startPose;
    opts.driverStation.dsAttached = true;
    opts.driverStation.fmsAttached = (sc.mode != "benchmark");
    opts.driverStation.station = isRed ? sdk::proto::AllianceStation::Red1 : sdk::proto::AllianceStation::Blue1;
    opts.driverStation.enabled = false;
    opts.driverStation.mode = (sc.mode == "benchmark") ? sdk::proto::RobotMode::Teleop : sdk::proto::RobotMode::Autonomous;
    opts.driverStation.joysticks[0] = toXboxJoystick(DriverInput{});

    const auto t0 = Clock::now();
    auto started = app::host::RobotSession::start(reg.view(), config, opts);
    if (!started.ok()) {
        std::fprintf(stderr, "RobotSession::start failed: %s\n", started.error().message.c_str());
        return 5;
    }
    auto& session = *started.value();

    std::ofstream robotLog(sc.outputDir / "robot.log");
    auto drainLog = [&]() {
        for (const auto& e : session.takeLogs(5000)) {
            robotLog << (e.stream == sdk::LogStream::Emulator ? "[emu " : "[robot ") << e.source << "] " << e.text << "\n";
        }
    };

    // Wait for robot connection.
    while (elapsedS(t0, Clock::now()) < 300.0) {
        drainLog();
        auto st = session.status();
        auto snap = session.latestSnapshot();
        if (!st.active()) {
            drainLog();
            std::fprintf(stderr, "Session died before connecting: %s\n", st.detail.c_str());
            return 6;
        }
        if (snap && snap->robotConnected()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    const double startupWallS = elapsedS(t0, Clock::now());

    // Optional handshake with NT companion while paused (e.g., to select Auto Chooser before enabling).
    if (!sc.startedFile.empty()) {
        std::ofstream sf(sc.startedFile);
        sf << "ready\n";
    }
    if (!sc.readyFile.empty()) {
        const auto waitStart = Clock::now();
        while (!fs::exists(sc.readyFile) && elapsedS(waitStart, Clock::now()) < 60.0) {
            drainLog();
            if (!session.status().active()) return 6;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        sdk::proto::SimControl unpause;
        unpause.command = sdk::proto::SimCommand::Resume;
        session.controller().control(unpause);
    }

    // Wait for first advancing tick.
    auto snap0 = session.latestSnapshot();
    while (elapsedS(t0, Clock::now()) < 360.0) {
        drainLog();
        snap0 = session.latestSnapshot();
        if (snap0 && snap0->simTimeUs() > 50'000) break;
        if (!session.status().active()) return 6;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    sdk::MatchTiming timing = sdk::kDefaultMatchTiming;
    if (!config.gamePluginId.empty()) {
        if (const auto* mod = reg.plugins.find(config.gamePluginId)) {
            if (const auto t = mod->matchTiming(); t && t->validate().ok()) timing = *t;
        }
    } else if (const auto* mod = reg.plugins.findByYear(config.project.wpilibYear)) {
        if (const auto t = mod->matchTiming(); t && t->validate().ok()) timing = *t;
    }
    const double autoS = timing.autoS;
    const double gapS = timing.gapS;
    const double teleopS = timing.teleopTotalS();

    const auto tRunStart = Clock::now();
    const double simStartS = snap0 ? static_cast<double>(snap0->simTimeUs()) * 1e-6 : 0.0;
    const double totalDurationS =
        (sc.mode == "auto_only") ? autoS : (sc.mode == "benchmark" ? 35.0 : (autoS + gapS + teleopS));

    std::ofstream csv(sc.outputDir / "truth.csv");
    csv << "sim_t_abs,sim_t,phase,mode,enabled,x,y,yaw,vx,vy,omega,batt_v,batt_i,drive_i,mech_i,browned_out,"
           "fuel_count,score_blue,score_red,shots,hub_own_active,"
           "fl_load,fr_load,bl_load,br_load,fl_slip,fr_slip,bl_slip,br_slip,"
           "fl_lat,fr_lat,bl_lat,br_lat,fl_fx,fl_fy,fr_fx,fr_fy,bl_fx,bl_fy,br_fx,br_fy,"
           "fl_di,fr_di,bl_di,br_di,stick_lx,stick_ly,stick_rx,lt,rt,lb\n";

    SyntheticDriver driver(isRed, sc.seed, sc.mode == "benchmark");
    double lastSimS = simStartS;
    double lastLogS = -1.0;
    double lastX = snap0 ? static_cast<double>(snap0->chassis().pose.position.x) : 0.0;
    double lastY = snap0 ? static_cast<double>(snap0->chassis().pose.position.y) : 0.0;

    double totalAh = 0.0, driveAh = 0.0, totalWh = 0.0, driveWh = 0.0;
    double distM = 0.0;
    double minBattV = 99.0;
    double peakTotalI = 0.0, peakDriveI = 0.0;
    double sumSqTotalI = 0.0, sumSqDriveI = 0.0;
    double timeBelow11V = 0.0;
    double sumDt = 0.0;
    std::uint64_t brownouts = 0;

    while (true) {
        drainLog();
        auto st = session.status();
        auto snap = session.latestSnapshot();
        if (!st.active()) {
            drainLog();
            std::fprintf(stderr, "Session ended mid-run: %s\n", st.detail.c_str());
            return 7;
        }
        if (!snap) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }

        const double simS = static_cast<double>(snap->simTimeUs()) * 1e-6;
        const double simRelS = simS - simStartS;
        const double dt = simS - lastSimS;
        if (dt <= 1e-6) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        lastSimS = simS;

        const double battV = snap->batteryVoltageV();
        const double battI = snap->batteryCurrentA();
        const double drvI = snap->drivetrainCurrentA();
        const double mechI = snap->mechanismCurrentA();
        totalAh += battI * dt / 3600.0;
        driveAh += drvI * dt / 3600.0;
        totalWh += battV * battI * dt / 3600.0;
        driveWh += battV * drvI * dt / 3600.0;
        minBattV = std::min(minBattV, battV);
        peakTotalI = std::max(peakTotalI, battI);
        peakDriveI = std::max(peakDriveI, drvI);
        sumSqTotalI += battI * battI * dt;
        sumSqDriveI += drvI * drvI * dt;
        if (battV < 11.0) timeBelow11V += dt;
        sumDt += dt;
        brownouts = std::max(brownouts, snap->brownoutCount());

        const auto& pos = snap->chassis().pose.position;
        distM += std::hypot(static_cast<double>(pos.x) - lastX, static_cast<double>(pos.y) - lastY);
        lastX = static_cast<double>(pos.x);
        lastY = static_cast<double>(pos.y);

        sdk::proto::DsState ds = opts.driverStation;
        DriverInput drvIn;
        std::string modeStr = "AUTO";
        // Hold disabled for 0.25 s of sim time so NT auto selection settles before autonomousInit().
        if (sc.mode != "benchmark" && simRelS < 0.25) {
            ds.enabled = false;
            ds.mode = sdk::proto::RobotMode::Autonomous;
            ds.matchTimeS = autoS;
            modeStr = "PRE";
            drvIn.phaseLabel = "PRE";
        } else if (sc.mode == "auto_only") {
            const double autoT = simRelS - 0.25;
            ds.enabled = true;
            ds.mode = sdk::proto::RobotMode::Autonomous;
            ds.matchTimeS = std::max(0.0, autoS - autoT);
            drvIn.phaseLabel = "AUTO";
        } else if (sc.mode == "benchmark") {
            ds.enabled = true;
            ds.mode = sdk::proto::RobotMode::Teleop;
            ds.matchTimeS = std::max(0.0, totalDurationS - simRelS);
            modeStr = "BENCH";
            drvIn = driver.step(simRelS, dt, *snap);
        } else {
            const double matchT = simRelS - 0.25;
            if (matchT < autoS) {
                ds.enabled = true;
                ds.mode = sdk::proto::RobotMode::Autonomous;
                ds.matchTimeS = autoS - matchT;
                modeStr = "AUTO";
                drvIn.phaseLabel = "AUTO";
            } else if (matchT < autoS + gapS) {
                ds.enabled = false;
                ds.mode = sdk::proto::RobotMode::Teleop;
                ds.matchTimeS = gapS - (matchT - autoS);
                modeStr = "GAP";
                drvIn.phaseLabel = "GAP";
            } else {
                const double teleopT = matchT - (autoS + gapS);
                ds.enabled = true;
                ds.mode = sdk::proto::RobotMode::Teleop;
                ds.matchTimeS = std::max(0.0, teleopS - teleopT);
                modeStr = "TELEOP";
                drvIn = driver.step(teleopT, dt, *snap);
            }
        }
        ds.joysticks[0] = toXboxJoystick(drvIn);
        session.controller().setDriverStation(ds);

        if (lastLogS < 0.0 || simRelS - lastLogS >= 0.0195) {
            lastLogS = simRelS;
            const auto& ch = snap->chassis();
            const double yaw = static_cast<double>(ch.pose.rotation.yaw());
            const auto wheels = snap->wheels();
            auto wVal = [&](std::size_t idx, auto fn) -> double {
                return idx < wheels.size() ? static_cast<double>(fn(wheels[idx])) : 0.0;
            };
            char line[1024];
            std::snprintf(
                line, sizeof(line),
                "%.4f,%.4f,%s,%s,%d,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%d,"
                "%.0f,%.0f,%.0f,%.0f,%d,"
                "%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
                "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
                "%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%d\n",
                simS, simRelS, drvIn.phaseLabel.c_str(), modeStr.c_str(), ds.enabled ? 1 : 0,
                static_cast<double>(ch.pose.position.x), static_cast<double>(ch.pose.position.y), yaw,
                static_cast<double>(ch.linearVelocity.x), static_cast<double>(ch.linearVelocity.y),
                static_cast<double>(ch.angularVelocity.z),
                battV, battI, drvI, mechI, snap->brownedOut() ? 1 : 0,
                hudNumber(*snap, "game_2026.fuel.count"),
                hudNumber(*snap, "game_2026.score.blue"),
                hudNumber(*snap, "game_2026.score.red"),
                hudNumber(*snap, "game_2026.fuel.shots"),
                hudBool(*snap, "game_2026.hub.own.active", true) ? 1 : 0,
                wVal(0, [](const auto& w) { return w.normalLoadN; }),
                wVal(1, [](const auto& w) { return w.normalLoadN; }),
                wVal(2, [](const auto& w) { return w.normalLoadN; }),
                wVal(3, [](const auto& w) { return w.normalLoadN; }),
                wVal(0, [](const auto& w) { return w.slipRatio; }),
                wVal(1, [](const auto& w) { return w.slipRatio; }),
                wVal(2, [](const auto& w) { return w.slipRatio; }),
                wVal(3, [](const auto& w) { return w.slipRatio; }),
                wVal(0, [](const auto& w) { return w.slipAngleTan; }),
                wVal(1, [](const auto& w) { return w.slipAngleTan; }),
                wVal(2, [](const auto& w) { return w.slipAngleTan; }),
                wVal(3, [](const auto& w) { return w.slipAngleTan; }),
                wVal(0, [](const auto& w) { return w.force.x; }),
                wVal(0, [](const auto& w) { return w.force.y; }),
                wVal(1, [](const auto& w) { return w.force.x; }),
                wVal(1, [](const auto& w) { return w.force.y; }),
                wVal(2, [](const auto& w) { return w.force.x; }),
                wVal(2, [](const auto& w) { return w.force.y; }),
                wVal(3, [](const auto& w) { return w.force.x; }),
                wVal(3, [](const auto& w) { return w.force.y; }),
                wVal(0, [](const auto& w) { return w.driveMotorCurrentA; }),
                wVal(1, [](const auto& w) { return w.driveMotorCurrentA; }),
                wVal(2, [](const auto& w) { return w.driveMotorCurrentA; }),
                wVal(3, [](const auto& w) { return w.driveMotorCurrentA; }),
                drvIn.lx, drvIn.ly, drvIn.rx, drvIn.lt, drvIn.rt, drvIn.lb ? 1 : 0);
            csv << line;
        }

        if (simRelS >= totalDurationS) break;
    }

    const double runWallS = elapsedS(tRunStart, Clock::now());
    auto snapEnd = session.latestSnapshot();
    const std::string activePlugin = !config.gamePluginId.empty() ? config.gamePluginId : "game_2026";
    const double scoreBlue = snapEnd ? hudNumber(*snapEnd, activePlugin + ".score.blue") : 0.0;
    const double scoreRed = snapEnd ? hudNumber(*snapEnd, activePlugin + ".score.red") : 0.0;
    const double shots = snapEnd ? hudNumber(*snapEnd, activePlugin + ".fuel.shots") : 0.0;
    if (snapEnd) {
        std::printf("HUD_END");
        for (const auto& h : snapEnd->hud()) {
            if (h.value.isNumber()) std::printf(" %s=%.1f", h.key.c_str(), h.value.asDouble(0.0));
            else if (h.value.isString()) std::printf(" %s=\"%s\"", h.key.c_str(), h.value.asString().c_str());
        }
        std::printf("\n");
    }
    const double rmsTotalI = sumDt > 0.0 ? std::sqrt(sumSqTotalI / sumDt) : 0.0;
    const double rmsDriveI = sumDt > 0.0 ? std::sqrt(sumSqDriveI / sumDt) : 0.0;

    sdk::Value meta = sdk::Value::makeObject();
    auto& m = meta.object();
    m["variant"] = sdk::Value(sc.variant);
    m["scenario"] = sdk::Value(sc.name);
    m["mode"] = sdk::Value(sc.mode);
    m["alliance"] = sdk::Value(sc.alliance);
    m["seed"] = sdk::Value(static_cast<std::int64_t>(sc.seed));
    m["year"] = sdk::Value(static_cast<std::int64_t>(session.wpilibYear()));
    m["simDurationS"] = sdk::Value(totalDurationS);
    m["startupWallS"] = sdk::Value(startupWallS);
    m["runWallS"] = sdk::Value(runWallS);
    m["speedup"] = sdk::Value(totalDurationS / std::max(runWallS, 1e-6));
    m["totalAh"] = sdk::Value(totalAh);
    m["driveAh"] = sdk::Value(driveAh);
    m["totalWh"] = sdk::Value(totalWh);
    m["driveWh"] = sdk::Value(driveWh);
    m["distanceM"] = sdk::Value(distM);
    m["whPerMeter"] = sdk::Value(distM > 1e-3 ? driveWh / distM : 0.0);
    m["minBattV"] = sdk::Value(minBattV);
    m["timeBelow11V"] = sdk::Value(timeBelow11V);
    m["brownouts"] = sdk::Value(static_cast<std::int64_t>(brownouts));
    m["peakTotalI"] = sdk::Value(peakTotalI);
    m["peakDriveI"] = sdk::Value(peakDriveI);
    m["rmsTotalI"] = sdk::Value(rmsTotalI);
    m["rmsDriveI"] = sdk::Value(rmsDriveI);
    m["scoreBlue"] = sdk::Value(scoreBlue);
    m["scoreRed"] = sdk::Value(scoreRed);
    m["shots"] = sdk::Value(shots);

    (void)core::config::atomicWriteFile(sc.outputDir / "meta.json", reg.json.dump(meta, true));
    std::printf("MATCH_DONE variant=%s scenario=%s mode=%s seed=%llu totalAh=%.4f driveAh=%.4f minV=%.2f dist=%.1fm score=%.0f shots=%.0f wallS=%.2f\n",
                sc.variant.c_str(), sc.name.c_str(), sc.mode.c_str(),
                static_cast<unsigned long long>(sc.seed),
                totalAh, driveAh, minBattV, distM, isRed ? scoreRed : scoreBlue, shots, runWallS);

    session.requestStop();
    session.waitUntilFinished();
    drainLog();
    return 0;
}
