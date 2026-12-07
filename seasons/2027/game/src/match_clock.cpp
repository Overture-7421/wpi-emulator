#include "wpiemu/plugins/game_2027/match_clock.h"

#include <algorithm>

#include "wpiemu/plugins/game_2027/field_dimensions.h"

namespace wpiemu::plugins::game_2027 {

const char* phaseName(MatchPhase phase) {
    switch (phase) {
        case MatchPhase::PreMatch: return "PRE-MATCH";
        case MatchPhase::Auto: return "AUTO";
        case MatchPhase::AutoEnded: return "AUTO ENDED";
        case MatchPhase::Teleop: return "TELEOP";
        case MatchPhase::EndGame: return "ENDGAME";
        case MatchPhase::PostMatch: return "FINAL";
        case MatchPhase::Test: return "TEST";
    }
    return "PRE-MATCH";
}

void MatchClock::reset() {
    autoElapsedS_ = 0.0;
    teleopElapsedS_ = 0.0;
    autoSeen_ = false;
    teleopSeen_ = false;
    lastWasAuto_ = false;
    status_ = MatchStatus{};
}

MatchStatus MatchClock::update(const sdk::proto::DsState& ds, double dtSeconds) {
    using sdk::proto::RobotMode;
    const double dt = std::max(0.0, dtSeconds);
    const bool timed = ds.matchTimeS >= 0.0;

    if (ds.enabled && ds.mode == RobotMode::Test) {
        status_ = MatchStatus{};
        status_.phase = MatchPhase::Test;
        status_.running = true;
        return status_;
    }

    if (ds.enabled && ds.mode == RobotMode::Autonomous) {
        autoSeen_ = true;
        lastWasAuto_ = true;
        if (timed) {
            status_.periodRemainingS = std::clamp(ds.matchTimeS, 0.0, dim::kAutoDurationS);
            autoElapsedS_ = std::max(0.0, dim::kAutoDurationS - status_.periodRemainingS);
        } else {
            autoElapsedS_ = std::min(dim::kAutoDurationS, autoElapsedS_ + dt);
            status_.periodRemainingS = std::max(0.0, dim::kAutoDurationS - autoElapsedS_);
        }
        status_.phase = MatchPhase::Auto;
        status_.running = true;
        status_.autoPeriod = true;
        status_.teleopStarted = teleopSeen_;
        status_.periodElapsedS = autoElapsedS_;
        status_.phaseRemainingS = status_.periodRemainingS;
        return status_;
    }

    if (ds.enabled && ds.mode == RobotMode::Teleop) {
        teleopSeen_ = true;
        lastWasAuto_ = false;
        if (timed) {
            status_.periodRemainingS = std::clamp(ds.matchTimeS, 0.0, dim::kTeleopTotalDurationS);
            teleopElapsedS_ = std::max(0.0, dim::kTeleopTotalDurationS - status_.periodRemainingS);
        } else {
            teleopElapsedS_ = std::min(dim::kTeleopTotalDurationS, teleopElapsedS_ + dt);
            status_.periodRemainingS = std::max(0.0, dim::kTeleopTotalDurationS - teleopElapsedS_);
        }
        status_.running = true;
        status_.autoPeriod = false;
        status_.teleopStarted = true;
        status_.periodElapsedS = teleopElapsedS_;
        if (status_.periodRemainingS <= dim::kEndgameDurationS) {
            status_.phase = MatchPhase::EndGame;
            status_.phaseRemainingS = status_.periodRemainingS;
        } else {
            status_.phase = MatchPhase::Teleop;
            status_.phaseRemainingS = status_.periodRemainingS - dim::kEndgameDurationS;
        }
        return status_;
    }

    // Disabled
    status_.running = false;
    status_.teleopStarted = teleopSeen_;
    status_.autoPeriod = lastWasAuto_;
    if (teleopSeen_) {
        status_.phase = MatchPhase::PostMatch;
        status_.periodRemainingS = 0.0;
        status_.phaseRemainingS = 0.0;
    } else if (autoSeen_) {
        status_.phase = MatchPhase::AutoEnded;
        status_.periodRemainingS = timed ? std::max(0.0, ds.matchTimeS) : 0.0;
        status_.phaseRemainingS = status_.periodRemainingS;
    } else {
        status_.phase = MatchPhase::PreMatch;
        status_.periodRemainingS = dim::kAutoDurationS;
        status_.phaseRemainingS = dim::kAutoDurationS;
    }
    return status_;
}

}  // namespace wpiemu::plugins::game_2027
