#pragma once

// Joystick driver implementations for the headless match runner:
//  * SyntheticDriver: built-in closed-loop match bot and open-carpet driveability benchmark.
//  * ScriptedDriver: deterministic time-keyed axis and button segments from scenario JSON.

#include <cstdint>
#include <deque>
#include <random>
#include <span>
#include <string>
#include <vector>

#include "host/match_runner_scenario.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::app::host {

// Canonical Xbox controller command emitted for one simulation step.
struct DriverInput {
    double lx = 0.0;  // Canonical axis 0 (-fieldY * allianceSign)
    double ly = 0.0;  // Canonical axis 1 (-fieldX * allianceSign)
    double rx = 0.0;  // Canonical axis 4 (-omega)
    double lt = 0.0;  // Canonical axis 2 (intake)
    double rt = 0.0;  // Canonical axis 3 (hub launch)
    bool lb = false;  // Canonical button 4 (left bumper)
    bool rb = false;  // Canonical button 5 (right bumper)
    bool btnA = false;
    bool btnB = false;
    bool btnX = false;
    bool btnY = false;
    std::string phaseLabel = "IDLE";
    bool view = false;
    bool menu = false;
};

// Encodes `in` into the emulator's canonical Xbox JoystickState (remapped automatically by 2027 ABI).
sdk::proto::JoystickState toXboxJoystick(const DriverInput& in);

// Synthetic closed-loop driver bot with human-like delay, stick smoothing, and seeded noise.
class SyntheticDriver {
public:
    SyntheticDriver(bool isRed, std::uint64_t seed, bool benchmarkMode);

    // Produces the joystick input for the current teleop/benchmark timestamp `teleopT` (s).
    DriverInput step(double teleopT, double dt, const sdk::ISimSnapshot& snap);

private:
    std::pair<double, double> pt(double bx, double by) const;
    void fieldVelToStick(double vx, double vy, double omegaRadS, DriverInput& in) const;
    DriverInput driveToward(double x, double y, double yaw, double tx, double ty, double targetYaw,
                            double maxSpeed, const std::string& label, bool intake, bool spinTest = false) const;
    DriverInput stepMatch(double t, const sdk::ISimSnapshot& snap);
    DriverInput stepBenchmark(double t) const;

    bool isRed_;
    double allianceSign_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> noise_;
    bool benchmark_;
    int state_ = 0;
    int cycle_ = 0;
    double stateStartT_ = -1.0;
    std::deque<DriverInput> delayQueue_;
    double smoothLx_ = 0.0;
    double smoothLy_ = 0.0;
    double smoothRx_ = 0.0;
};

// Time-keyed deterministic driver evaluated from scenario `driver.segments`.
class ScriptedDriver {
public:
    explicit ScriptedDriver(std::vector<DriverScriptSegment> segments);

    // Returns the active segment covering `t` (startS <= t < endS), or neutral input if none matches.
    DriverInput step(double t) const;

private:
    std::vector<DriverScriptSegment> segments_;
};

}  // namespace wpiemu::app::host
