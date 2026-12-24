#include "host/match_runner_driver.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "host/match_runner_telemetry.h"

namespace wpiemu::app::host {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFieldLengthM = 16.54;
constexpr double kFieldWidthM = 8.07;

double wrapAngle(double rad) {
    while (rad > kPi) rad -= 2.0 * kPi;
    while (rad < -kPi) rad += 2.0 * kPi;
    return rad;
}

}  // namespace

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
        0.0f,
    };
    js.povs = {-1};
    js.buttonCount = 10;
    js.buttons = 0;
    if (in.btnA) js.buttons |= (1u << 0);
    if (in.btnB) js.buttons |= (1u << 1);
    if (in.btnX) js.buttons |= (1u << 2);
    if (in.btnY) js.buttons |= (1u << 3);
    if (in.lb) js.buttons |= (1u << 4);
    if (in.rb) js.buttons |= (1u << 5);
    if (in.view) js.buttons |= (1u << 6);
    if (in.menu) js.buttons |= (1u << 7);
    return js;
}

SyntheticDriver::SyntheticDriver(bool isRed, std::uint64_t seed, bool benchmarkMode)
    : isRed_(isRed),
      allianceSign_(isRed ? -1.0 : 1.0),
      rng_(seed * 2654435761ULL + 17),
      noise_(0.0, 0.015),
      benchmark_(benchmarkMode) {}

DriverInput SyntheticDriver::step(double teleopT, double dt, const sdk::ISimSnapshot& snap) {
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

std::pair<double, double> SyntheticDriver::pt(double bx, double by) const {
    return isRed_ ? std::make_pair(kFieldLengthM - bx, kFieldWidthM - by) : std::make_pair(bx, by);
}

void SyntheticDriver::fieldVelToStick(double vx, double vy, double omegaRadS, DriverInput& in) const {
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

DriverInput SyntheticDriver::driveToward(double x, double y, double yaw, double tx, double ty, double targetYaw,
                                         double maxSpeed, const std::string& label, bool intake, bool spinTest) const {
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

DriverInput SyntheticDriver::stepMatch(double t, const sdk::ISimSnapshot& snap) {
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
            if (std::hypot(tx - x, ty - y) < 0.55 || dtState > 4.5) transition(1);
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
            if (fuel >= 22 || dtState > 7.0) transition(ownHubActive ? 2 : 3);
            return driveToward(x, y, yaw, tx, ty, aimYaw, 3.8, "NEUTRAL_INTAKE", true, false);
        }
        case 2: {
            auto [tx, ty] = pt(3.2, upperSide ? 5.1 : 2.9);
            const double targetYaw = isRed_ ? 0.0 : kPi;
            if (std::hypot(tx - x, ty - y) < 0.45 || dtState > 5.0) transition(4);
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
            if (fuel <= 0 || dtState > 4.0) transition(5);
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

DriverInput SyntheticDriver::stepBenchmark(double t) const {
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

ScriptedDriver::ScriptedDriver(std::vector<DriverScriptSegment> segments) : segments_(std::move(segments)) {}

DriverInput ScriptedDriver::step(double t) const {
    for (const DriverScriptSegment& s : segments_) {
        if (t >= s.startS && t < s.endS) {
            DriverInput in;
            in.lx = std::clamp(s.lx, -1.0, 1.0);
            in.ly = std::clamp(s.ly, -1.0, 1.0);
            in.rx = std::clamp(s.rx, -1.0, 1.0);
            in.lt = std::clamp(s.lt, 0.0, 1.0);
            in.rt = std::clamp(s.rt, 0.0, 1.0);
            in.lb = s.lb;
            in.rb = s.rb;
            in.btnA = s.btnA;
            in.btnB = s.btnB;
            in.btnX = s.btnX;
            in.btnY = s.btnY;
            in.view = s.view;
            in.menu = s.menu;
            in.phaseLabel = s.phaseLabel;
            return in;
        }
    }
    DriverInput idle;
    idle.phaseLabel = "SCRIPT_IDLE";
    return idle;
}

}  // namespace wpiemu::app::host
