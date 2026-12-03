#include "wpiemu/core/match/match_controller.h"

#include <algorithm>

namespace wpiemu::core::match {

using namespace wpiemu::sdk;

MatchController::MatchController(MatchTimelineConfig config, ISoundCueSink* sounds)
    : config_(config), sounds_(sounds) {}

void MatchController::setConfig(MatchTimelineConfig config) {
    config_.countdownSeconds = std::clamp(config.countdownSeconds, 0.0, 30.0);
    config_.autoSeconds = std::clamp(config.autoSeconds, 1.0, 600.0);
    config_.gapSeconds = std::clamp(config.gapSeconds, 0.0, 60.0);
    config_.teleopSeconds = std::clamp(config.teleopSeconds, 1.0, 1200.0);
}

SimTimeUs MatchController::durationOf(MatchPhase p) const {
    switch (p) {
        case MatchPhase::Countdown: return secondsToUs(config_.countdownSeconds);
        case MatchPhase::Auto: return secondsToUs(config_.autoSeconds);
        case MatchPhase::Gap: return secondsToUs(config_.gapSeconds);
        case MatchPhase::Teleop: return secondsToUs(config_.teleopSeconds);
        case MatchPhase::Lobby:
        case MatchPhase::Ended:
        case MatchPhase::FreeAuto:
        case MatchPhase::FreeTeleop:
        case MatchPhase::FreeTest: return 0;
    }
    return 0;
}

void MatchController::enterPhase(MatchPhase next, SimTimeUs nowUs) {
    phase_ = next;
    phaseElapsedUs_ = 0;
    if (!sounds_) return;
    switch (next) {
        case MatchPhase::Auto:
            sounds_->post({std::string(sound_cue::kMatchStart), nowUs});
            break;
        case MatchPhase::Gap:
            sounds_->post({std::string(sound_cue::kAutoEnd), nowUs});
            break;
        case MatchPhase::Teleop:
            sounds_->post({std::string(sound_cue::kTeleopStart), nowUs});
            break;
        case MatchPhase::Ended:
            sounds_->post({std::string(eStopped_ ? sound_cue::kMatchStopped : sound_cue::kMatchEnd), nowUs});
            break;
        case MatchPhase::Lobby:
        case MatchPhase::Countdown:
        case MatchPhase::FreeAuto:
        case MatchPhase::FreeTeleop:
        case MatchPhase::FreeTest:
            break;
    }
}

void MatchController::startMatch(SimTimeUs nowUs) {
    eStopped_ = false;
    if (durationOf(MatchPhase::Countdown) > 0) {
        enterPhase(MatchPhase::Countdown, nowUs);
    } else {
        enterPhase(MatchPhase::Auto, nowUs);
    }
}

void MatchController::startFreeMode(proto::RobotMode mode, SimTimeUs nowUs) {
    eStopped_ = false;
    MatchPhase next = MatchPhase::FreeTeleop;
    if (mode == proto::RobotMode::Autonomous) next = MatchPhase::FreeAuto;
    else if (mode == proto::RobotMode::Test) next = MatchPhase::FreeTest;
    enterPhase(next, nowUs);
}

void MatchController::disableFreeMode() {
    if (!isFreePlayPhase(phase_)) return;
    phase_ = MatchPhase::Lobby;
    phaseElapsedUs_ = 0;
}

void MatchController::abortMatch(SimTimeUs nowUs) {
    if (phase_ == MatchPhase::Lobby || phase_ == MatchPhase::Ended) return;
    eStopped_ = true;
    enterPhase(MatchPhase::Ended, nowUs);
}

void MatchController::returnToLobby() {
    phase_ = MatchPhase::Lobby;
    phaseElapsedUs_ = 0;
    eStopped_ = false;
}

void MatchController::step(SimTimeUs dtUs, SimTimeUs nowUs) {
    if (dtUs <= 0 || phase_ == MatchPhase::Lobby || phase_ == MatchPhase::Ended || isFreePlayPhase(phase_)) return;
    phaseElapsedUs_ += dtUs;
    while (phase_ != MatchPhase::Lobby && phase_ != MatchPhase::Ended) {
        const SimTimeUs dur = durationOf(phase_);
        if (phaseElapsedUs_ < dur) break;
        const SimTimeUs overflow = phaseElapsedUs_ - dur;
        MatchPhase next = MatchPhase::Ended;
        if (phase_ == MatchPhase::Countdown) next = MatchPhase::Auto;
        else if (phase_ == MatchPhase::Auto) next = durationOf(MatchPhase::Gap) > 0 ? MatchPhase::Gap : MatchPhase::Teleop;
        else if (phase_ == MatchPhase::Gap) next = MatchPhase::Teleop;
        else if (phase_ == MatchPhase::Teleop) next = MatchPhase::Ended;
        enterPhase(next, nowUs);
        phaseElapsedUs_ = overflow;
    }
}

double MatchController::phaseRemainingS() const {
    const SimTimeUs dur = durationOf(phase_);
    if (dur <= 0) return 0.0;
    return usToSeconds(std::max<SimTimeUs>(0, dur - phaseElapsedUs_));
}

double MatchController::periodRemainingS() const {
    if (phase_ == MatchPhase::Auto || phase_ == MatchPhase::Gap || phase_ == MatchPhase::Teleop) {
        return phaseRemainingS();
    }
    return -1.0;
}

proto::DsState MatchController::dsForRobot(proto::AllianceStation station, bool connected,
                                           const std::string& gameSpecificMessage) const {
    proto::DsState ds;
    ds.dsAttached = connected;
    ds.fmsAttached = !isFreePlayPhase(phase_) && (active() || phase_ == MatchPhase::Ended);
    ds.station = station;
    ds.eStop = eStopped_;
    ds.gameSpecificMessage = gameSpecificMessage;
    ds.matchTimeS = periodRemainingS();

    if (!connected || eStopped_) {
        ds.enabled = false;
        ds.mode = (phase_ == MatchPhase::Auto || phase_ == MatchPhase::FreeAuto)
                      ? proto::RobotMode::Autonomous
                      : (phase_ == MatchPhase::FreeTest ? proto::RobotMode::Test : proto::RobotMode::Teleop);
        return ds;
    }

    switch (phase_) {
        case MatchPhase::Auto:
        case MatchPhase::FreeAuto:
            ds.enabled = true;
            ds.mode = proto::RobotMode::Autonomous;
            break;
        case MatchPhase::Teleop:
        case MatchPhase::FreeTeleop:
            ds.enabled = true;
            ds.mode = proto::RobotMode::Teleop;
            break;
        case MatchPhase::FreeTest:
            ds.enabled = true;
            ds.mode = proto::RobotMode::Test;
            break;
        case MatchPhase::Gap:
            ds.enabled = false;
            ds.mode = proto::RobotMode::Teleop;
            break;
        case MatchPhase::Countdown:
            ds.enabled = false;
            ds.mode = proto::RobotMode::Autonomous;
            break;
        case MatchPhase::Lobby:
        case MatchPhase::Ended:
            ds.enabled = false;
            ds.mode = proto::RobotMode::Teleop;
            break;
    }
    return ds;
}

MatchSnapshotInfo MatchController::snapshotInfo(int redScore, int blueScore) const {
    MatchSnapshotInfo info;
    info.active = active();
    info.phase = matchPhaseName(phase_);
    info.phaseRemainingS = phaseRemainingS();
    info.redScore = redScore;
    info.blueScore = blueScore;
    return info;
}

}  // namespace wpiemu::core::match
