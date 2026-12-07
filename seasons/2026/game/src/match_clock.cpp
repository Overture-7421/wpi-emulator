#include "wpiemu/plugins/game_2026/match_clock.h"

#include <algorithm>

namespace wpiemu::plugins::game_2026 {

const char* phaseName(MatchPhase phase) {
    switch (phase) {
        case MatchPhase::PreMatch: return "PRE-MATCH";
        case MatchPhase::Auto: return "AUTO";
        case MatchPhase::AutoEnded: return "AUTO ENDED";
        case MatchPhase::Transition: return "TRANSITION";
        case MatchPhase::Shift1: return "SHIFT 1";
        case MatchPhase::Shift2: return "SHIFT 2";
        case MatchPhase::Shift3: return "SHIFT 3";
        case MatchPhase::Shift4: return "SHIFT 4";
        case MatchPhase::EndGame: return "END GAME";
        case MatchPhase::PostMatch: return "POST-MATCH";
        case MatchPhase::Test: return "TEST";
    }
    return "?";
}

bool isShift(MatchPhase phase) {
    return phase == MatchPhase::Shift1 || phase == MatchPhase::Shift2 || phase == MatchPhase::Shift3 ||
           phase == MatchPhase::Shift4;
}

MatchStatus teleopStatusAt(double elapsedS) {
    MatchStatus s;
    s.teleopStarted = true;
    s.autoPeriod = false;
    const double e = std::clamp(elapsedS, 0.0, kTeleopDurationS);
    s.periodElapsedS = e;
    s.periodRemainingS = kTeleopDurationS - e;

    struct Segment {
        MatchPhase phase;
        double length;
    };
    const Segment segments[] = {{MatchPhase::Transition, kTransitionDurationS}, {MatchPhase::Shift1, kShiftDurationS},
                                {MatchPhase::Shift2, kShiftDurationS},         {MatchPhase::Shift3, kShiftDurationS},
                                {MatchPhase::Shift4, kShiftDurationS},         {MatchPhase::EndGame, kEndGameDurationS}};
    double start = 0.0;
    for (const Segment& seg : segments) {
        if (e < start + seg.length) {
            s.phase = seg.phase;
            s.phaseRemainingS = start + seg.length - e;
            return s;
        }
        start += seg.length;
    }
    s.phase = MatchPhase::PostMatch;
    s.phaseRemainingS = 0.0;
    return s;
}

void MatchClock::reset() {
    period_.reset();
    status_ = MatchStatus{};
}

MatchStatus MatchClock::update(const sdk::proto::DsState& ds, double dtSeconds) {
    const sdk::PeriodProgress p = period_.update(ds, dtSeconds);

    MatchStatus s;
    switch (p.stage) {
        case sdk::PeriodStage::PreMatch:
            s.phase = MatchPhase::PreMatch;
            break;
        case sdk::PeriodStage::Test:
            s.phase = MatchPhase::Test;
            break;
        case sdk::PeriodStage::Auto:
        case sdk::PeriodStage::AutoEnded:
            s.phase = p.stage == sdk::PeriodStage::AutoEnded ? MatchPhase::AutoEnded : MatchPhase::Auto;
            s.periodElapsedS = p.periodElapsedS;
            s.periodRemainingS = p.periodRemainingS;
            s.phaseRemainingS = p.periodRemainingS;
            break;
        case sdk::PeriodStage::Teleop:
        case sdk::PeriodStage::PostMatch:
            s = teleopStatusAt(p.periodElapsedS);
            break;
    }
    s.running = p.running;
    s.autoPeriod = p.autoPeriod;
    s.teleopStarted = p.teleopStarted;
    status_ = s;
    return s;
}

}  // namespace wpiemu::plugins::game_2026
