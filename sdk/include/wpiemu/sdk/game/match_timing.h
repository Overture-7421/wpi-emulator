#pragma once

#include <algorithm>
#include <cmath>

#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/ipc/driver_station.h"

namespace wpiemu::sdk {

// Season-declared match period durations (seconds).
// On the Driver Station and FMS wire, TELEOP is one continuous period of `teleopTotalS()` seconds
// (where ENDGAME is the final `endgameS` seconds of that period).
struct MatchTiming {
    double autoS = 20.0;
    double gapS = 3.0;
    double teleopS = 140.0;
    double endgameS = 0.0;

    constexpr double teleopTotalS() const { return teleopS + endgameS; }

    constexpr bool operator==(const MatchTiming&) const = default;

    Status validate() const {
        if (!std::isfinite(autoS) || !std::isfinite(gapS) || !std::isfinite(teleopS) || !std::isfinite(endgameS)) {
            return makeError(ErrorCode::InvalidArgument, "MatchTiming durations must be finite");
        }
        if (autoS <= 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming autoS must be > 0");
        if (gapS < 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming gapS must be >= 0");
        if (teleopS < 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming teleopS must be >= 0");
        if (endgameS < 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming endgameS must be >= 0");
        if (teleopTotalS() <= 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming teleopTotalS must be > 0");
        return okStatus();
    }
};

inline constexpr MatchTiming kDefaultMatchTiming{20.0, 3.0, 140.0, 0.0};

// Season-neutral match period stage derived from Driver Station state and MatchTiming.
enum class PeriodStage {
    PreMatch,
    Auto,
    AutoEnded,
    Teleop,
    PostMatch,
    Test,
};

struct PeriodProgress {
    PeriodStage stage = PeriodStage::PreMatch;
    bool running = false;        // enabled (not e-stopped) and inside an active period
    bool autoPeriod = false;     // AUTO was the most recently enabled period and TELEOP has not started
    bool teleopStarted = false;  // TELEOP has been enabled at least once since reset()
    double periodElapsedS = 0.0;
    double periodRemainingS = 0.0;
};

// Season-neutral period clock shared by game plugins: tracks AUTO and TELEOP progress using
// DsState::matchTimeS when >= 0 (seconds remaining in the current period) or integrating dt
// while enabled. Respects e-stop, pauses on mid-period disable, and finishes cleanly at t <= 0.
class PeriodClock {
public:
    explicit constexpr PeriodClock(MatchTiming timing = kDefaultMatchTiming) : timing_(timing) {}

    void reset() {
        autoElapsedS_ = 0.0;
        teleopElapsedS_ = 0.0;
        autoSeen_ = false;
        teleopSeen_ = false;
        lastWasAuto_ = false;
        progress_ = PeriodProgress{};
    }

    PeriodProgress update(const proto::DsState& ds, double dtSeconds) {
        const double dt = std::max(0.0, dtSeconds);
        const double autoLen = std::max(0.0, timing_.autoS);
        const double teleopLen = std::max(0.0, timing_.teleopTotalS());
        const bool enabled = ds.enabled && !ds.eStop;
        const bool useDsTime = ds.matchTimeS >= 0.0;

        if (enabled) {
            switch (ds.mode) {
                case proto::RobotMode::Autonomous:
                    autoSeen_ = true;
                    lastWasAuto_ = true;
                    autoElapsedS_ = useDsTime ? std::clamp(autoLen - ds.matchTimeS, 0.0, autoLen)
                                              : std::min(autoLen, autoElapsedS_ + dt);
                    break;
                case proto::RobotMode::Teleop:
                    teleopSeen_ = true;
                    lastWasAuto_ = false;
                    teleopElapsedS_ = useDsTime ? std::clamp(teleopLen - ds.matchTimeS, 0.0, teleopLen)
                                                : std::min(teleopLen, teleopElapsedS_ + dt);
                    break;
                case proto::RobotMode::Test:
                    break;
            }
        } else if (!ds.eStop && useDsTime && ds.matchTimeS <= 0.0) {
            if (teleopSeen_) teleopElapsedS_ = teleopLen;
            else if (autoSeen_) autoElapsedS_ = autoLen;
        }

        PeriodProgress p;
        if (enabled && ds.mode == proto::RobotMode::Test) {
            p.stage = PeriodStage::Test;
            p.running = true;
        } else if (teleopSeen_) {
            p.periodElapsedS = teleopElapsedS_;
            p.periodRemainingS = std::max(0.0, teleopLen - teleopElapsedS_);
            p.stage = teleopElapsedS_ >= teleopLen ? PeriodStage::PostMatch : PeriodStage::Teleop;
            p.running = enabled && ds.mode == proto::RobotMode::Teleop && teleopElapsedS_ < teleopLen;
        } else if (autoSeen_) {
            p.periodElapsedS = autoElapsedS_;
            p.periodRemainingS = std::max(0.0, autoLen - autoElapsedS_);
            p.stage = autoElapsedS_ >= autoLen ? PeriodStage::AutoEnded : PeriodStage::Auto;
            p.running = enabled && ds.mode == proto::RobotMode::Autonomous && autoElapsedS_ < autoLen;
        }
        p.autoPeriod = lastWasAuto_ && !teleopSeen_;
        p.teleopStarted = teleopSeen_;
        progress_ = p;
        return p;
    }

    const PeriodProgress& progress() const { return progress_; }
    const MatchTiming& timing() const { return timing_; }

private:
    MatchTiming timing_;
    double autoElapsedS_ = 0.0;
    double teleopElapsedS_ = 0.0;
    bool autoSeen_ = false;
    bool teleopSeen_ = false;
    bool lastWasAuto_ = false;
    PeriodProgress progress_;
};

}  // namespace wpiemu::sdk
