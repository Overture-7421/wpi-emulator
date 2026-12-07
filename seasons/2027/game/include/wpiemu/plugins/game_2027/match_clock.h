#pragma once

#include "wpiemu/sdk/game/match_timing.h"
#include "wpiemu/sdk/ipc/driver_station.h"

namespace wpiemu::plugins::game_2027 {

enum class MatchPhase {
    PreMatch,
    Auto,
    AutoEnded,
    Teleop,
    EndGame,
    PostMatch,
    Test,
};

const char* phaseName(MatchPhase phase);

struct MatchStatus {
    MatchPhase phase = MatchPhase::PreMatch;
    bool running = false;
    bool autoPeriod = false;
    bool teleopStarted = false;
    double periodElapsedS = 0.0;
    double periodRemainingS = 0.0;
    double phaseRemainingS = 0.0;
};

class MatchClock {
public:
    MatchClock();

    void reset();
    MatchStatus update(const sdk::proto::DsState& ds, double dtSeconds);
    const MatchStatus& status() const { return status_; }

private:
    sdk::PeriodClock period_;
    MatchStatus status_;
};

}  // namespace wpiemu::plugins::game_2027
