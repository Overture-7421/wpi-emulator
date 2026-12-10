#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <timeapi.h>
#endif

#include "host/match_runner_disturbances.h"
#include "host/match_runner_driver.h"
#include "host/match_runner_scenario.h"
#include "host/match_runner_telemetry.h"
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
using namespace wpiemu::app::host;
using Clock = std::chrono::steady_clock;

namespace {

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

    Registries view() {
        Registries r;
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
        "Runs an unmodified WPILib robot project headlessly, writing truth.csv,\n"
        "hud.csv, hud.json, meta.json, and robot.log to the scenario's outputDir.\n"
        "Supported modes: practice (163 s), auto_only (20 s), benchmark (35 s), script.\n");
}

sdk::MatchTiming resolveMatchTiming(const HeadlessRegistries& reg, const sdk::RobotConfig& config) {
    sdk::MatchTiming timing = sdk::kDefaultMatchTiming;
    if (!config.gamePluginId.empty()) {
        if (const auto* mod = reg.plugins.find(config.gamePluginId)) {
            if (const auto t = mod->matchTiming(); t && t->validate().ok()) timing = *t;
        }
    } else if (const auto* mod = reg.plugins.findByYear(config.project.wpilibYear)) {
        if (const auto t = mod->matchTiming(); t && t->validate().ok()) timing = *t;
    }
    return timing;
}

DriverInput sampleDriver(const MatchScenario& sc, double t, double dt, const sdk::ISimSnapshot& snap,
                         SyntheticDriver& synthetic, const ScriptedDriver& scripted) {
    switch (sc.driverType) {
        case DriverType::Synthetic: return synthetic.step(t, dt, snap);
        case DriverType::Script: return scripted.step(t);
        case DriverType::None: {
            DriverInput neutral;
            neutral.phaseLabel = "NONE";
            return neutral;
        }
    }
    return DriverInput{};
}

struct HighResTimerGuard {
    HighResTimerGuard() {
#if defined(_WIN32)
        active = (timeBeginPeriod(1) == TIMERR_NOERROR);
#endif
    }
    ~HighResTimerGuard() {
#if defined(_WIN32)
        if (active) timeEndPeriod(1);
#endif
    }
    bool active = false;
};

}  // namespace

int main(int argc, char** argv) {
    HighResTimerGuard timerGuard;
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
        if (arg == "--scenario" && i + 1 < argc) scenarioPath = argv[++i];
    }
    if (scenarioPath.empty()) {
        printUsage();
        return 1;
    }

    HeadlessRegistries reg;
    MatchScenario sc;
    std::string err;
    if (!loadMatchScenario(scenarioPath, reg.json, sc, err)) {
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
    applyScenarioWorldOverrides(config, sc);

    const fs::path exeDir = resolveExecutableDir(argc > 0 ? argv[0] : nullptr);
    const bool isRed = (sc.alliance == "red");
    const bool openCarpetMode = (sc.mode == "benchmark" || sc.mode == "script");
    Options opts;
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
    opts.timeScale = sc.timeScale;
    opts.realtimeClock = sc.realtimeClock;
    opts.startPaused = !sc.readyFile.empty();
    if (sc.hasStartPose) opts.startPose = sc.startPose;
    opts.driverStation.dsAttached = true;
    opts.driverStation.fmsAttached = !openCarpetMode;
    opts.driverStation.station = isRed ? sdk::proto::AllianceStation::Red1 : sdk::proto::AllianceStation::Blue1;
    opts.driverStation.enabled = false;
    opts.driverStation.mode = openCarpetMode ? sdk::proto::RobotMode::Teleop : sdk::proto::RobotMode::Autonomous;
    opts.driverStation.joysticks[0] = toXboxJoystick(DriverInput{});

    const auto t0 = Clock::now();
    auto started = RobotSession::start(reg.view(), config, opts);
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

    auto snap0 = session.latestSnapshot();
    while (elapsedS(t0, Clock::now()) < 360.0) {
        drainLog();
        snap0 = session.latestSnapshot();
        if (snap0 && snap0->simTimeUs() > 50'000) break;
        if (!session.status().active()) return 6;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    const sdk::MatchTiming timing = resolveMatchTiming(reg, config);
    const double autoS = timing.autoS;
    const double gapS = timing.gapS;
    const double teleopS = timing.teleopTotalS();
    const double defaultActiveS =
        (sc.mode == "auto_only") ? autoS : (openCarpetMode ? 35.0 : (autoS + gapS + teleopS));
    const double activeDurationS = sc.durationS > 0.0 ? sc.durationS : defaultActiveS;
    const double totalDurationS = activeDurationS + sc.tailDisabledS;

    const auto tRunStart = Clock::now();
    const double simStartS = snap0 ? static_cast<double>(snap0->simTimeUs()) * 1e-6 : 0.0;

    TruthWriter truth(sc.outputDir / "truth.csv");
    HudWriter hudWriter;
    RunMetricsAccumulator metrics;
    metrics.resetPose(snap0.get());

    SyntheticDriver syntheticDriver(isRed, sc.seed, sc.mode == "benchmark");
    ScriptedDriver scriptedDriver(sc.driverScript);
    ChassisWrench lastWrench{};
    double lastSimS = simStartS;
    double lastLogS = -1.0;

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
        metrics.observe(dt, *snap);

        sdk::proto::DsState ds = opts.driverStation;
        DriverInput drvIn;
        std::string modeStr = "AUTO";
        if (simRelS >= activeDurationS) {
            ds.enabled = false;
            ds.mode = sdk::proto::RobotMode::Teleop;
            ds.matchTimeS = std::max(0.0, totalDurationS - simRelS);
            modeStr = "TAIL_DISABLED";
            drvIn.phaseLabel = "TAIL_DISABLED";
        } else if (!openCarpetMode && simRelS < 0.25) {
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
        } else if (openCarpetMode) {
            ds.enabled = true;
            ds.mode = sdk::proto::RobotMode::Teleop;
            ds.matchTimeS = std::max(0.0, activeDurationS - simRelS);
            modeStr = (sc.mode == "script") ? "SCRIPT" : "BENCH";
            drvIn = sampleDriver(sc, simRelS, dt, *snap, syntheticDriver, scriptedDriver);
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
                drvIn = sampleDriver(sc, teleopT, dt, *snap, syntheticDriver, scriptedDriver);
            }
        }
        ds.joysticks[0] = toXboxJoystick(drvIn);
        session.controller().setDriverStation(ds);

        if (!sc.disturbances.empty()) {
            const ChassisWrench wrench =
                evaluateDisturbances(sc.disturbances, simRelS, snap->chassis().pose.rotation);
            if (!(wrench == lastWrench)) {
                session.controller().setExternalWrench(wrench.forceWorldN, wrench.torqueWorldNm);
                lastWrench = wrench;
            }
        }

        if (lastLogS < 0.0 || simRelS - lastLogS >= 0.0195) {
            lastLogS = simRelS;
            truth.writeRow(simS, simRelS, modeStr, ds.enabled, *snap, drvIn);
            hudWriter.sample(simS, simRelS, *snap);
        }

        if (simRelS >= totalDurationS) break;
    }

    const double runWallS = elapsedS(tRunStart, Clock::now());
    auto snapEnd = session.latestSnapshot();
    const std::string activePlugin = !config.gamePluginId.empty() ? config.gamePluginId : "game_2026";
    if (snapEnd) {
        std::printf("HUD_END");
        for (const auto& h : snapEnd->hud()) {
            if (h.value.isNumber()) std::printf(" %s=%.1f", h.key.c_str(), h.value.asDouble(0.0));
            else if (h.value.isString()) std::printf(" %s=\"%s\"", h.key.c_str(), h.value.asString().c_str());
        }
        std::printf("\n");
    }

    (void)hudWriter.writeCsv(sc.outputDir / "hud.csv");
    (void)HudWriter::writeFinalJson(sc.outputDir / "hud.json", snapEnd.get(), reg.json);
    const sdk::Value meta =
        metrics.buildMeta(sc, session.wpilibYear(), activePlugin, totalDurationS, startupWallS, runWallS, snapEnd.get());
    (void)core::config::atomicWriteFile(sc.outputDir / "meta.json", reg.json.dump(meta, true));

    const double scoreOwn = meta.find("scoreOwn") ? meta.find("scoreOwn")->asDouble(0.0) : 0.0;
    const double shots = meta.find("shots") ? meta.find("shots")->asDouble(0.0) : 0.0;
    std::printf(
        "MATCH_DONE variant=%s scenario=%s mode=%s seed=%llu totalAh=%.4f driveAh=%.4f minV=%.2f dist=%.1fm score=%.0f shots=%.0f wallS=%.2f\n",
        sc.variant.c_str(), sc.name.c_str(), sc.mode.c_str(), static_cast<unsigned long long>(sc.seed),
        metrics.totalAh(), metrics.driveAh(), metrics.minBattV(), metrics.distanceM(), scoreOwn, shots, runWallS);

    session.requestStop();
    session.waitUntilFinished();
    drainLog();
    return 0;
}
