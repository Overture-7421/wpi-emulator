#pragma once

// Telemetry writers and metrics accumulation for the headless match runner:
//  * TruthWriter: 50 Hz truth.csv (all legacy columns plus tilt, PDH, breaker, neutral, steer).
//  * HudWriter: generic 50 Hz hud.csv for all numeric HUD keys plus final hud.json for all HUD keys.
//  * RunMetricsAccumulator: integrates battery energy, distance, current RMS/peaks, and builds meta.json.

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

#include "host/match_runner_driver.h"
#include "host/match_runner_scenario.h"
#include "wpiemu/sdk/config/config_io.h"
#include "wpiemu/sdk/core/value.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::app::host {

// Reads a numeric or boolean HUD value by key, returning `fallback` when absent or non-numeric.
double hudNumber(const sdk::ISimSnapshot& snap, std::string_view key, double fallback = 0.0);

// Reads a boolean or non-zero numeric HUD value by key, returning `fallback` when absent.
bool hudBool(const sdk::ISimSnapshot& snap, std::string_view key, bool fallback = false);

// Streams 50 Hz ground-truth kinematics, power, tire, and driver columns to truth.csv.
class TruthWriter {
public:
    explicit TruthWriter(const std::filesystem::path& filePath);

    // Returns the exact CSV header string written to truth.csv.
    static std::string_view header();

    // Appends one formatted row for the current simulation snapshot and driver state.
    void writeRow(double simS, double simRelS, std::string_view modeStr, bool enabled,
                  const sdk::ISimSnapshot& snap, const DriverInput& drvIn);

    bool isOpen() const { return out_.is_open(); }

private:
    std::ofstream out_;
};

// Records every numeric/bool HUD key over time to hud.csv and writes all final HUD values to hud.json.
class HudWriter {
public:
    // Appends one sample of all numeric/boolean HUD entries present on `snap`.
    void sample(double simS, double simRelS, const sdk::ISimSnapshot& snap);

    // Writes collected time-series numeric HUD data to `csvPath` (no-op if no numeric keys were seen).
    bool writeCsv(const std::filesystem::path& csvPath) const;

    // Writes all final HUD key-value pairs (numbers, booleans, strings) from `snapEnd` to `jsonPath`.
    static bool writeFinalJson(const std::filesystem::path& jsonPath, const sdk::ISimSnapshot* snapEnd,
                               const sdk::IValueTextCodec& json);

    // Builds an sdk::Value object holding all HUD entries from `snapEnd` (for meta.json embedding).
    static sdk::Value toValue(const sdk::ISimSnapshot* snapEnd);

private:
    struct Row {
        double simS = 0.0;
        double simRelS = 0.0;
        std::vector<double> values;
    };

    std::vector<std::string> keys_;
    std::vector<Row> rows_;
};

// Accumulates per-tick electrical, kinematic, and breaker summary statistics for meta.json.
class RunMetricsAccumulator {
public:
    // Initializes distance tracking from the initial chassis pose (if available).
    void resetPose(const sdk::ISimSnapshot* snap0);

    // Integrates one step of length `dt` (s) from `snap`.
    void observe(double dt, const sdk::ISimSnapshot& snap);

    // Builds the complete meta.json object, preserving all legacy fields and adding generic HUD/score fields.
    sdk::Value buildMeta(const MatchScenario& sc, int wpilibYear, const std::string& activePlugin,
                         double simDurationS, double startupWallS, double runWallS,
                         const sdk::ISimSnapshot* snapEnd) const;

    double totalAh() const { return totalAh_; }
    double driveAh() const { return driveAh_; }
    double minBattV() const { return minBattV_; }
    double distanceM() const { return distM_; }
    double peakBreakerHeat() const { return peakBreakerHeat_; }
    bool breakerTripped() const { return breakerTripped_; }

private:
    bool hasLastPos_ = false;
    double lastX_ = 0.0;
    double lastY_ = 0.0;
    double totalAh_ = 0.0;
    double driveAh_ = 0.0;
    double totalWh_ = 0.0;
    double driveWh_ = 0.0;
    double distM_ = 0.0;
    double minBattV_ = 99.0;
    double peakTotalI_ = 0.0;
    double peakDriveI_ = 0.0;
    double sumSqTotalI_ = 0.0;
    double sumSqDriveI_ = 0.0;
    double timeBelow11V_ = 0.0;
    double sumDt_ = 0.0;
    std::uint64_t brownouts_ = 0;
    double peakBreakerHeat_ = 0.0;
    bool breakerTripped_ = false;
};

}  // namespace wpiemu::app::host
