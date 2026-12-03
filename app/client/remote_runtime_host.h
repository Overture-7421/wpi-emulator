#pragma once

// IRuntimeHost implementation backed by MultiplayerClient so RunPage renders a live networked
// 3v3 match (either driving a custom robot.json via local predictive replica, or spectating).

#include <QObject>
#include <QString>
#include <QTimer>

#include <array>
#include <memory>
#include <optional>
#include <vector>

#include "contract/runtime_host.h"
#include "host/multiplayer_client.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/game/plugin_registry.h"

namespace wpiemu::app::client {

class RemoteRuntimeHost final : public IRuntimeHost {
    Q_OBJECT
public:
    RemoteRuntimeHost(host::HostMatchRegistries registries, QString appVersion, QObject* parent = nullptr);
    ~RemoteRuntimeHost() override;

    // Connects to a hosted match via invite link.
    sdk::Status connectMatch(const net::InviteLink& invite, const QString& displayName, sdk::net::ClientRole role,
                             sdk::Alliance preferredAlliance, const sdk::RobotConfig& robotConfig,
                             const core::match::ManualInputMap& inputMap,
                             std::optional<std::array<std::uint8_t, 16>> rejoinToken = std::nullopt,
                             std::optional<sdk::RobotStartPose> preferredStartPose = std::nullopt);
    void disconnectMatch();
    bool rejoinLastMatch();
    bool canRejoin() const { return hasLastJoin_ && lastRole_ != sdk::net::ClientRole::Spectator; }

    void setReady(bool ready);
    bool isReady() const { return localReady_; }
    void setInputMap(const core::match::ManualInputMap& map);
    sdk::Status requestLobbySetup(std::optional<sdk::Alliance> alliance,
                                  std::optional<sdk::RobotStartPose> startPose,
                                  bool resetStartPose = false);
    std::vector<sdk::StartPosition> legalStartPresets() const;
    sdk::Status validateStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose) const;
    sdk::RobotStartPose currentStartPose() const;
    QString lastSetupNotice() const;
    void clearSetupNotice();
    const sdk::RobotConfig& robotConfig() const { return lastRobotConfig_; }

    host::ClientSessionState sessionState() const;
    QString statusDetail() const;
    double rttMs() const;
    core::match::MatchPhase matchPhase() const;
    sdk::proto::AllianceStation assignedStation() const;
    sdk::net::ClientRole role() const { return lastRole_; }
    std::vector<host::RosterMemberInfo> roster() const;

    // ---- IRuntimeHost --------------------------------------------------------------------
    HostStatus status() const override { return status_; }
    HostScene scene() const override { return scene_; }
    std::shared_ptr<const sdk::ISimSnapshot> latestSnapshot() const override;
    QString startPosition() const override { return {}; }

public slots:
    void launch() override {}
    void startSimulation() override {}
    void stopSimulation() override {}
    void stop() override { disconnectMatch(); }
    void restart() override {}
    // Real-time-only multiplayer policy: pause/step/reset/timeScale are intentionally disabled.
    void resetSimulation() override {}
    void setStartPosition(const QString&) override {}
    void setPaused(bool) override {}
    void stepTicks(int) override {}
    void setTimeScale(double) override {}
    void setDriverStation(const wpiemu::sdk::proto::DsState& state) override;

signals:
    void matchStateChanged();

private:
    void pollClient();
    void rebuildSceneForGame(const std::string& gamePluginId);

    host::HostMatchRegistries reg_;
    QString appVersion_;
    std::unique_ptr<host::MultiplayerClient> client_;
    HostStatus status_;
    HostScene scene_;
    std::shared_ptr<const sdk::RobotConfig> localConfig_;
    std::string activeGamePluginId_;
    bool sceneBuiltForJoin_ = false;
    bool localReady_ = false;
    const sdk::ISimSnapshot* lastPublishedSnap_ = nullptr;
    host::ClientSessionState lastEmittedState_ = host::ClientSessionState::Disconnected;
    core::match::MatchPhase lastEmittedPhase_ = core::match::MatchPhase::Lobby;
    int uiEmitDivider_ = 0;
    QTimer pollTimer_;

    // Saved parameters for one-click mid-match rejoin
    bool hasLastJoin_ = false;
    net::InviteLink lastInvite_;
    QString lastDisplayName_;
    sdk::net::ClientRole lastRole_ = sdk::net::ClientRole::SimplifiedPlayer;
    sdk::Alliance lastAlliance_ = sdk::Alliance::Blue;
    std::optional<sdk::RobotStartPose> lastPreferredStartPose_;
    sdk::RobotConfig lastRobotConfig_;
    core::match::ManualInputMap lastInputMap_;
    std::array<std::uint8_t, 16> savedRejoinToken_{};
};

}  // namespace wpiemu::app::client
