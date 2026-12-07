#pragma once

// Plain Qt + SDK value contracts describing multiplayer RunView presentation state (Driver Station,
// lobby start-pose setup, and Match tab/menu roster). Shared between app/runview (core-free) and
// app/match_ui (projection from host/client runtime state).

#include <QString>

#include <functional>
#include <vector>

#include "wpiemu/sdk/config/start_position.h"
#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/game/alliance.h"
#include "wpiemu/sdk/game/match_phase.h"

namespace wpiemu::app {

// Controls how the Driver Station adapts to solo runs vs 3v3 multiplayer roles.
enum class DriverStationPresentation {
    Solo,                 // Full local Driver Station (default)
    MultiplayerHost,      // Host in Run view: Enable starts the 3v3 Practice match; E-Stop aborts it
    MultiplayerEmulator,  // Connected wpiemu_app client: read-only server DS state + Ready + Joysticks
    SimplifiedClient,     // Standalone wpiemu_client: simplified bar (host-controlled status, Ready toggle, Controls)
};

// Live server-authoritative match state reflected in multiplayer DS presentations.
struct RemoteDriverStationState {
    sdk::MatchPhase phase = sdk::MatchPhase::Lobby;
    double phaseRemainingS = 0.0;
    bool allPlayersReady = false;
    bool localReady = false;
    bool isSpectator = false;
    QString stationText;  // e.g. "Red 1", "Blue 2", "Spectator"

    bool operator==(const RemoteDriverStationState&) const = default;
};

struct MultiplayerStartOption {
    QString id;
    QString label;
    sdk::Alliance alliance = sdk::Alliance::Blue;
    sdk::RobotStartPose pose;
    bool isGamePreset = true;
    bool legal = true;
    QString reason;

    bool operator==(const MultiplayerStartOption&) const = default;
};

struct MultiplayerLobbySetupState {
    bool visible = false;   // true for playing host/client, false for spectator
    bool editable = false;  // true in Lobby, false while match is active
    sdk::Alliance alliance = sdk::Alliance::Blue;
    sdk::RobotStartPose currentPose;
    std::vector<MultiplayerStartOption> options;
    QString selectedOptionId;  // empty = game/station default
    QString notice;
    std::function<sdk::Status(sdk::Alliance, const sdk::RobotStartPose&)> validatePose;
};

struct MatchRosterRow {
    QString name;
    QString role;
    QString station;
    bool ready = false;
    bool connected = true;
    double rttMs = 0.0;

    bool operator==(const MatchRosterRow&) const = default;
};

struct MatchPanelState {
    bool visible = false;
    bool isHost = false;
    QString roleText;
    QString scoreText;
    QString statusText;
    QString shareCode;
    QString copyLabel;
    bool canRejoin = false;
    bool showLobbyButton = true;
    QString leaveLabel;
    std::vector<MatchRosterRow> roster;

    bool operator==(const MatchPanelState&) const = default;
};

}  // namespace wpiemu::app
