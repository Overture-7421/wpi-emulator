#include "match_ui/match_view_projection.h"

#include <QObject>

#include "ui/relay_presets.h"

namespace wpiemu::app::match_ui {

sdk::RobotConfig makeDefaultSwerveRobot() {
    sdk::RobotConfig cfg;
    cfg.name = "Standard Swerve";
    cfg.chassis.massKg = 52.f;
    cfg.chassis.sizeM = {0.75f, 0.75f, 0.22f};
    cfg.chassis.groundClearanceM = 0.04f;
    cfg.chassis.comHeightM = 0.18f;
    cfg.drivetrain.spec.kind = sdk::drivetrain_kind::kSwerve;
    cfg.drivetrain.spec.tireModel = "brush";
    const sdk::Vec3 pos[4] = {{0.28f, 0.28f, 0.05f}, {0.28f, -0.28f, 0.05f},
                              {-0.28f, 0.28f, 0.05f}, {-0.28f, -0.28f, 0.05f}};
    const char* names[4] = {"fl", "fr", "bl", "br"};
    for (int i = 0; i < 4; ++i) {
        sdk::WheelSpec w;
        w.name = names[i];
        w.kind = sdk::WheelKind::Swerve;
        w.positionM = pos[i];
        w.radiusM = 0.0508f;
        w.steered = true;
        w.driveGearRatio = 6.75f;
        cfg.drivetrain.spec.wheels.push_back(w);
    }
    return cfg;
}

QString relayPresetLabel(int configuredPreset, const QString& appVersion) {
    const auto eff = ui::effectiveRelayPreset(configuredPreset, appVersion.toStdString());
    if (eff == ui::RelayPreset::Development) return QObject::tr("Development");
    if (eff == ui::RelayPreset::Custom) return QObject::tr("Custom Server");
    return QObject::tr("Official");
}

QString resolveRelayHost(int configuredPreset, const QString& customHost, const QString& appVersion,
                         bool fallbackToProduction) {
    const auto eff = ui::effectiveRelayPreset(configuredPreset, appVersion.toStdString());
    if (eff == ui::RelayPreset::Development) return QString::fromStdString(ui::developmentRelayHost());
    if (eff == ui::RelayPreset::Custom) {
        const QString trimmed = customHost.trimmed();
        if (!trimmed.isEmpty() || !fallbackToProduction) return trimmed;
    }
    return QString::fromStdString(ui::productionRelayHost());
}

std::uint16_t resolveRelayPort(int configuredPreset, std::uint16_t customPort, const QString& appVersion) {
    const auto eff = ui::effectiveRelayPreset(configuredPreset, appVersion.toStdString());
    return (eff == ui::RelayPreset::Custom && customPort != 0) ? customPort : ui::kDefaultRelayPort;
}

QString formatStationText(sdk::proto::AllianceStation station) {
    const bool red = sdk::proto::allianceOf(station) == sdk::Alliance::Red;
    return QObject::tr("%1 %2")
        .arg(red ? QObject::tr("Red") : QObject::tr("Blue"))
        .arg(sdk::proto::stationNumberOf(station));
}

QString formatRosterRole(sdk::net::ClientRole role) {
    switch (role) {
        case sdk::net::ClientRole::Spectator: return QObject::tr("Spectator");
        case sdk::net::ClientRole::EmulatorPlayer: return QObject::tr("Emulator");
        case sdk::net::ClientRole::SimplifiedPlayer: return QObject::tr("Client");
    }
    return QObject::tr("Client");
}

ProjectedMultiplayerView projectMultiplayerView(const MatchViewProjectionInput& input) {
    ProjectedMultiplayerView out;

    // 1. Remote Driver Station state
    out.driverStation.phase = input.phase;
    out.driverStation.phaseRemainingS = input.phaseRemainingS;
    out.driverStation.allPlayersReady = input.allPlayersReady;
    out.driverStation.localReady = input.localReady;
    out.driverStation.isSpectator = input.isSpectator;
    out.driverStation.stationText =
        input.isSpectator ? QObject::tr("Spectator") : formatStationText(input.localStation);

    // 2. Lobby alliance & starting-position setup
    out.lobbySetup.visible = !input.isSpectator;
    out.lobbySetup.editable = !input.isSpectator && input.canEditLobby && (input.phase == sdk::MatchPhase::Lobby);
    out.lobbySetup.alliance = sdk::proto::allianceOf(input.localStation);
    out.lobbySetup.currentPose = input.localStartPose;
    out.lobbySetup.selectedOptionId = input.selectedStartOptionId;
    out.lobbySetup.notice = input.setupNotice;
    out.lobbySetup.validatePose = input.validatePose;

    if (out.lobbySetup.visible && out.lobbySetup.editable) {
        out.lobbySetup.options.reserve(input.legalPresets.size() + input.robotConfigPositions.size());
        for (const sdk::StartPosition& sp : input.legalPresets) {
            out.lobbySetup.options.push_back({QString::fromStdString(sp.id),
                                              QString::fromStdString(sp.label.empty() ? sp.id : sp.label),
                                              sp.alliance, sp.pose, true, true, {}});
        }
        for (const sdk::StartPosition& sp : input.robotConfigPositions) {
            const sdk::Status check = input.validatePose ? input.validatePose(sp.alliance, sp.pose) : sdk::okStatus();
            out.lobbySetup.options.push_back({QString::fromStdString(sp.id),
                                              QString::fromStdString(sp.label.empty() ? sp.id : sp.label),
                                              sp.alliance, sp.pose, false, check.ok(),
                                              check.ok() ? QString() : QString::fromStdString(check.error().message)});
        }
    }

    // 3. Match tab & menu panel
    out.matchPanel.visible = input.visible;
    out.matchPanel.isHost = input.isHost;
    out.matchPanel.roleText =
        input.roleText.isEmpty() ? QString::fromLatin1(sdk::matchPhaseName(input.phase)) : input.roleText;
    out.matchPanel.scoreText = QObject::tr("Red %1 - %2 Blue").arg(input.redScore).arg(input.blueScore);
    out.matchPanel.shareCode = input.isHost ? input.shareCode : QString();
    out.matchPanel.copyLabel = input.copyLabel.isEmpty() ? QObject::tr("Copy Invite Code") : input.copyLabel;
    out.matchPanel.canRejoin = input.canRejoin;
    out.matchPanel.showLobbyButton = input.showLobbyButton;
    out.matchPanel.leaveLabel =
        input.leaveLabel.isEmpty() ? (input.isHost ? QObject::tr("Close Room") : QObject::tr("Leave Match"))
                                   : input.leaveLabel;

    out.matchPanel.statusText = input.statusText;
    if (!input.setupNotice.isEmpty()) {
        if (!out.matchPanel.statusText.isEmpty()) out.matchPanel.statusText += QStringLiteral(" • ");
        out.matchPanel.statusText += input.setupNotice;
    }

    out.matchPanel.roster.reserve(input.roster.size());
    for (const host::RosterMemberInfo& m : input.roster) {
        MatchRosterRow row;
        row.name = QString::fromStdString(m.displayName);
        row.role = formatRosterRole(m.role);
        row.station =
            m.role == sdk::net::ClientRole::Spectator ? QObject::tr("Spec") : formatStationText(m.station);
        row.ready = m.ready;
        row.connected = m.connected;
        row.rttMs = m.rttMs;
        out.matchPanel.roster.push_back(std::move(row));
    }

    return out;
}

}  // namespace wpiemu::app::match_ui
