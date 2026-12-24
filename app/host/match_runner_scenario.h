#pragma once

// Scenario schema, JSON parser, and world-override application for the headless match runner.
// Separated from match_runner.cpp so scenario validation is independently unit-tested.

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "wpiemu/sdk/config/config_io.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/value.h"

namespace wpiemu::app::host {

// Selects which driver feeds joystick inputs during Teleop/Benchmark/Script phases.
enum class DriverType {
    Synthetic,  // Built-in closed-loop match or open-carpet benchmark driver (default)
    Script,     // Time-keyed stick and button segments declared in scenario JSON
    None,       // Neutral joystick inputs (all axes 0, all buttons released)
};

// One time-bounded segment for `driver.type == "script"`, active for [startS, endS).
struct DriverScriptSegment {
    double startS = 0.0;
    double endS = 0.0;
    double lx = 0.0;
    double ly = 0.0;
    double rx = 0.0;
    double lt = 0.0;
    double rt = 0.0;
    bool lb = false;
    bool rb = false;
    bool btnA = false;
    bool btnB = false;
    bool btnX = false;
    bool btnY = false;
    std::string phaseLabel = "SCRIPT";
    bool view = false;
    bool menu = false;
};

// Timed external chassis wrench active for [startS, startS + durationS) of simRelS.
struct ChassisDisturbance {
    double startS = 0.0;
    double durationS = 0.0;
    sdk::Vec3 forceN{};
    sdk::Vec3 torqueNm{};
    bool robotRelative = false;
};

// Parsed configuration for a single headless match-runner execution.
struct MatchScenario {
    std::filesystem::path projectDir;
    std::filesystem::path outputDir;
    std::string variant = "default";
    std::string name = "default";
    std::string mode = "practice";  // practice | auto_only | benchmark | script
    std::string alliance = "blue";  // blue | red
    std::uint64_t seed = 1;
    std::string firstInactiveHub = "blue";
    bool hasStartPose = false;
    sdk::RobotStartPose startPose{4.51f, 0.52654f, 0.0f};
    std::string launchMode = "direct";  // direct | gradle
    std::filesystem::path readyFile;    // if non-empty, wait paused until file appears (for NT auto selection)
    std::filesystem::path startedFile;  // if non-empty, create once robot connected & paused

    // Simulation clock controls (defaults preserve historical uncapped lockstep).
    double timeScale = 0.0;      // 0 = uncapped lockstep; >0 = real-time pace factor (1.0 = real time)
    bool realtimeClock = false;  // true sets WPIEMU_CLOCK=realtime in the robot process

    // Active-phase duration override (< 0 uses mode default) and optional post-run disabled coast tail.
    double durationS = -1.0;
    double tailDisabledS = 0.0;

    // Driver source and optional timed disturbances.
    DriverType driverType = DriverType::Synthetic;
    std::vector<DriverScriptSegment> driverScript;
    std::vector<ChassisDisturbance> disturbances;

    // Optional in-memory world overrides (never modify the project's robot.json).
    double tireMu = -1.0;
    double massKg = -1.0;
    double comHeightM = -1.0;
    double batteryResistanceOhm = -1.0;
    double batteryNominalV = -1.0;
    std::optional<bool> mainBreakerEnabled;
    double mainBreakerRatingA = -1.0;
    double cameraPosNoiseM = -1.0;
    double cameraYawNoiseDeg = -1.0;
    std::optional<double> couplingGearRatio;
    std::vector<sdk::TerrainPatch> terrainPatches;
    std::string gamePluginIdOverride;
    std::map<std::string, std::string> extraEnv;
};

// Parses a scenario object already decoded from JSON into `out`.
// Returns false with a descriptive message in `err` on invalid schema or values.
bool parseMatchScenario(const sdk::Value& root, MatchScenario& out, std::string& err);

// Loads and parses a scenario JSON file from disk using `json`.
bool loadMatchScenario(const std::filesystem::path& file, const sdk::IValueTextCodec& json, MatchScenario& out,
                       std::string& err);

// Applies scenario mode defaults and optional world overrides in memory to `cfg`.
void applyScenarioWorldOverrides(sdk::RobotConfig& cfg, const MatchScenario& sc);

}  // namespace wpiemu::app::host
