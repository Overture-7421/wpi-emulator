#pragma once

// Authoritative match controller (Qt-free, integer-microsecond simulation time).
// Runs the standard FRC Practice timeline (Countdown -> Auto -> Gap -> Teleop -> Ended),
// produces per-robot DsState (forcing disconnected robots disabled), and posts standard sound cues.

#include <string>
#include <string_view>

#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/game/match_timing.h"
#include "wpiemu/sdk/game/sound_cue.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::core::match {

enum class MatchPhase : std::uint8_t {
    Lobby = 0,
    Countdown = 1,
    Auto = 2,
    Gap = 3,
    Teleop = 4,
    Ended = 5,
    FreeAuto = 6,
    FreeTeleop = 7,
    FreeTest = 8,
};

constexpr bool isFreePlayPhase(MatchPhase p) {
    return p == MatchPhase::FreeAuto || p == MatchPhase::FreeTeleop || p == MatchPhase::FreeTest;
}

constexpr bool isEnabledPhase(MatchPhase p) {
    return p == MatchPhase::Auto || p == MatchPhase::Teleop || isFreePlayPhase(p);
}

constexpr const char* matchPhaseName(MatchPhase p) {
    switch (p) {
        case MatchPhase::Lobby: return "Lobby";
        case MatchPhase::Countdown: return "Countdown";
        case MatchPhase::Auto: return "Auto";
        case MatchPhase::Gap: return "Gap";
        case MatchPhase::Teleop: return "Teleop";
        case MatchPhase::Ended: return "Ended";
        case MatchPhase::FreeAuto: return "Auto (Free)";
        case MatchPhase::FreeTeleop: return "Teleop (Free)";
        case MatchPhase::FreeTest: return "Test (Free)";
    }
    return "Lobby";
}

struct MatchTimelineConfig {
    double countdownSeconds = 3.0;
    double autoSeconds = 20.0;
    double gapSeconds = 3.0;
    double teleopSeconds = 140.0;

    static MatchTimelineConfig fromTiming(const sdk::MatchTiming& timing, double countdownSeconds = 3.0) {
        return {countdownSeconds, timing.autoS, timing.gapS, timing.teleopTotalS()};
    }
};

class MatchController {
public:
    explicit MatchController(MatchTimelineConfig config = {}, sdk::ISoundCueSink* sounds = nullptr);

    void setConfig(MatchTimelineConfig config);
    const MatchTimelineConfig& config() const { return config_; }

    void startMatch(sdk::SimTimeUs nowUs);
    void startFreeMode(sdk::proto::RobotMode mode, sdk::SimTimeUs nowUs);
    void disableFreeMode();
    void abortMatch(sdk::SimTimeUs nowUs);     // E-Stop / foghorn -> Ended
    void returnToLobby();

    // Advances match phase by `dtUs` of simulation time; posts sound cues at phase transitions.
    void step(sdk::SimTimeUs dtUs, sdk::SimTimeUs nowUs);

    MatchPhase phase() const { return phase_; }
    bool active() const { return phase_ != MatchPhase::Lobby && phase_ != MatchPhase::Ended; }
    bool eStopped() const { return eStopped_; }
    double phaseRemainingS() const;
    // Seconds remaining in the active timed match segment (Auto, Gap, or Teleop), or -1 outside a match.
    // Staying nonnegative across the Auto->Teleop Gap matches solo Practice so game plugins preserve Auto scores.
    double periodRemainingS() const;

    // Composes the DsState for one robot at the current match phase.
    // Disconnected robots are always forced disabled while the match continues.
    sdk::proto::DsState dsForRobot(sdk::proto::AllianceStation station, bool connected,
                                   const std::string& gameSpecificMessage = {}) const;

    sdk::MatchSnapshotInfo snapshotInfo(int redScore = 0, int blueScore = 0) const;

private:
    void enterPhase(MatchPhase next, sdk::SimTimeUs nowUs);
    sdk::SimTimeUs durationOf(MatchPhase p) const;

    MatchTimelineConfig config_;
    sdk::ISoundCueSink* sounds_ = nullptr;
    MatchPhase phase_ = MatchPhase::Lobby;
    sdk::SimTimeUs phaseElapsedUs_ = 0;
    bool eStopped_ = false;
};

}  // namespace wpiemu::core::match
