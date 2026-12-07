#pragma once

// Shared pure multiplayer RunView state projection, default swerve fallback config, and relay
// preset helpers used by both wpiemu_app and standalone wpiemu_client.

#include <QString>

#include <cstdint>
#include <functional>
#include <vector>

#include "contract/multiplayer_view_state.h"
#include "host/multiplayer_host.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/config/start_position.h"
#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/game/match_phase.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::app::match_ui {

// Built-in default swerve robot used when hosting or joining without a loaded robot.json.
sdk::RobotConfig makeDefaultSwerveRobot();

QString relayPresetLabel(int configuredPreset, const QString& appVersion);
QString resolveRelayHost(int configuredPreset, const QString& customHost, const QString& appVersion,
                         bool fallbackToProduction = true);
std::uint16_t resolveRelayPort(int configuredPreset, std::uint16_t customPort, const QString& appVersion);

QString formatStationText(sdk::proto::AllianceStation station);
QString formatRosterRole(sdk::net::ClientRole role);

struct MatchViewProjectionInput {
    bool visible = true;
    bool isHost = false;
    bool isSpectator = false;
    bool canEditLobby = false;
    sdk::MatchPhase phase = sdk::MatchPhase::Lobby;
    double phaseRemainingS = 0.0;
    bool allPlayersReady = false;
    bool localReady = false;
    sdk::proto::AllianceStation localStation = sdk::proto::AllianceStation::Blue1;
    sdk::RobotStartPose localStartPose;
    QString selectedStartOptionId;
    QString setupNotice;
    int redScore = 0;
    int blueScore = 0;
    QString roleText;
    QString statusText;
    QString shareCode;
    QString copyLabel;
    bool canRejoin = false;
    bool showLobbyButton = true;
    QString leaveLabel;
    std::vector<host::RosterMemberInfo> roster;
    std::vector<sdk::StartPosition> legalPresets;
    std::vector<sdk::StartPosition> robotConfigPositions;
    std::function<sdk::Status(sdk::Alliance, const sdk::RobotStartPose&)> validatePose;
};

struct ProjectedMultiplayerView {
    RemoteDriverStationState driverStation;
    MultiplayerLobbySetupState lobbySetup;
    MatchPanelState matchPanel;
};

ProjectedMultiplayerView projectMultiplayerView(const MatchViewProjectionInput& input);

}  // namespace wpiemu::app::match_ui
