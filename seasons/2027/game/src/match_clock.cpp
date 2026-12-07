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

MatchClock::MatchClock()
    : period_(sdk::MatchTiming{dim::kAutoDurationS, dim::kGapDurationS, dim::kTeleopDurationS, dim::kEndgameDurationS}) {}

void MatchClock::reset() {
    period_.reset();
    status_ = MatchStatus{};
}

MatchStatus MatchClock::update(const sdk::proto::DsState& ds, double dtSeconds) {
    const sdk::PeriodProgress p = period_.update(ds, dtSeconds);

    MatchStatus s;
    s.running = p.running;
    s.autoPeriod = p.autoPeriod;
    s.teleopStarted = p.teleopStarted;
    s.periodElapsedS = p.periodElapsedS;
    s.periodRemainingS = p.periodRemainingS;

    switch (p.stage) {
        case sdk::PeriodStage::PreMatch:
            s.phase = MatchPhase::PreMatch;
            s.periodRemainingS = dim::kAutoDurationS;
            s.phaseRemainingS = dim::kAutoDurationS;
            break;
        case sdk::PeriodStage::Test:
            s.phase = MatchPhase::Test;
            break;
        case sdk::PeriodStage::Auto:
            s.phase = MatchPhase::Auto;
            s.phaseRemainingS = p.periodRemainingS;
            break;
        case sdk::PeriodStage::AutoEnded:
            s.phase = MatchPhase::AutoEnded;
            s.phaseRemainingS = p.periodRemainingS;
            break;
        case sdk::PeriodStage::Teleop:
            if (p.periodRemainingS <= dim::kEndgameDurationS) {
                s.phase = MatchPhase::EndGame;
                s.phaseRemainingS = p.periodRemainingS;
            } else {
                s.phase = MatchPhase::Teleop;
                s.phaseRemainingS = p.periodRemainingS - dim::kEndgameDurationS;
            }
            break;
        case sdk::PeriodStage::PostMatch:
            s.phase = MatchPhase::PostMatch;
            s.periodRemainingS = 0.0;
            s.phaseRemainingS = 0.0;
            break;
    }

    status_ = s;
    return s;
}

}  // namespace wpiemu::plugins::game_2027
