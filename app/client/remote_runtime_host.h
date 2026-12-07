#pragma once

// Client-side multiplayer session owner backed by MultiplayerClient + shared MatchRuntimeAdapter
// so standalone wpiemu_client's RunPage renders a live networked 3v3 match without duplicating
// IRuntimeHost pass-through overrides.

#include <QObject>
#include <QString>

#include <array>
#include <memory>
#include <optional>
#include <vector>

#include "contract/runtime_host.h"
#include "host/multiplayer_client.h"
#include "match_ui/match_runtime_adapter.h"
#include "match_ui/match_view_projection.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/game/plugin_registry.h"

namespace wpiemu::app::client {

class RemoteRuntimeHost final : public QObject {
    Q_OBJECT
public:
    RemoteRuntimeHost(host::HostMatchRegistries registries, QString appVersion, QObject* parent = nullptr);
    ~RemoteRuntimeHost() override;

    IRuntimeHost& runtimeHost() { return adapter_; }
    const IRuntimeHost& runtimeHost() const { return adapter_; }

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
    sdk::MatchPhase matchPhase() const;
    sdk::proto::AllianceStation assignedStation() const;
    sdk::net::ClientRole role() const { return lastRole_; }
    std::vector<host::RosterMemberInfo> roster() const;
    match_ui::ProjectedMultiplayerView projectRunView(bool visible, const QString& selectedStartOptionId) const;

signals:
    void matchStateChanged();

private:
    host::HostMatchRegistries reg_;
    QString appVersion_;
    match_ui::MatchRuntimeAdapter adapter_;
    std::unique_ptr<host::MultiplayerClient> client_;
    bool localReady_ = false;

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
