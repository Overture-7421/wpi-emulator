#pragma once

// Authoritative match lifecycle phases and pure Driver Station derivation shared across sdk, net,
// core, app/host, and app/runview (header-only, standard library only).

#include <cstdint>
#include <string>
#include <utility>

#include "wpiemu/sdk/ipc/driver_station.h"

namespace wpiemu::sdk {

// Wire-stable values (0..8) for MatchProtocol v2.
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

inline constexpr std::uint8_t kMaxMatchPhaseValue = static_cast<std::uint8_t>(MatchPhase::FreeTest);

constexpr bool isFreePlayPhase(MatchPhase p) {
    return p == MatchPhase::FreeAuto || p == MatchPhase::FreeTeleop || p == MatchPhase::FreeTest;
}

constexpr bool isEnabledPhase(MatchPhase p) {
    return p == MatchPhase::Auto || p == MatchPhase::Teleop || isFreePlayPhase(p);
}

constexpr bool isMatchActivePhase(MatchPhase p) {
    return p != MatchPhase::Lobby && p != MatchPhase::Ended;
}

constexpr bool isTimedPeriodPhase(MatchPhase p) {
    return p == MatchPhase::Auto || p == MatchPhase::Gap || p == MatchPhase::Teleop;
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

// Pure phase-to-Driver-Station projection shared by host MatchController and client replicas.
// Stays nonnegative across the Auto->Teleop Gap so game plugins preserve Auto scores.
inline proto::DsState dsStateForMatchPhase(MatchPhase phase, proto::AllianceStation station, bool connected,
                                           bool eStopped, double phaseRemainingS,
                                           std::string gameSpecificMessage = {}) {
    proto::DsState ds;
    ds.dsAttached = connected;
    ds.fmsAttached = !isFreePlayPhase(phase) && (phase != MatchPhase::Lobby);
    ds.station = station;
    ds.eStop = eStopped;
    ds.gameSpecificMessage = std::move(gameSpecificMessage);
    ds.matchTimeS = isTimedPeriodPhase(phase) ? phaseRemainingS : -1.0;

    if (!connected || eStopped) {
        ds.enabled = false;
        ds.mode = (phase == MatchPhase::Auto || phase == MatchPhase::FreeAuto)
                      ? proto::RobotMode::Autonomous
                      : (phase == MatchPhase::FreeTest ? proto::RobotMode::Test : proto::RobotMode::Teleop);
        return ds;
    }

    switch (phase) {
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
        case MatchPhase::Countdown:
            ds.enabled = false;
            ds.mode = proto::RobotMode::Autonomous;
            break;
        case MatchPhase::Gap:
        case MatchPhase::Lobby:
        case MatchPhase::Ended:
            ds.enabled = false;
            ds.mode = proto::RobotMode::Teleop;
            break;
    }
    return ds;
}

}  // namespace wpiemu::sdk
