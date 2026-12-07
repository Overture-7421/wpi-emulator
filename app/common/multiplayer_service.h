#pragma once

// MVVM service / view-model in app/common for hosting a 3v3 match or joining as an emulator client.
// Owns host::MultiplayerHost, host::MultiplayerClient, and host::MultiplayerRobotBridge privately so
// app/shell never includes app/host. Also exposes an IRuntimeHost feeding the main window's live 3D
// Run view with all robots, game pieces, HUD, sound cues, and local robot console logs.

#include <QObject>
#include <QString>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "common/app_services.h"
#include "contract/multiplayer_view_state.h"
#include "contract/runtime_host.h"
#include "match_ui/match_runtime_adapter.h"
#include "match_ui/match_view_projection.h"
#include "wpiemu/core/match/match_controller.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::app::host {
class MultiplayerHost;
class MultiplayerClient;
class MultiplayerRobotBridge;
}  // namespace wpiemu::app::host

namespace wpiemu::app {

struct MultiplayerRosterRow {
    sdk::net::PeerId peerId = sdk::net::kInvalidPeerId;
    sdk::RobotId robotId;
    QString displayName;
    sdk::net::ClientRole role = sdk::net::ClientRole::SimplifiedPlayer;
    sdk::proto::AllianceStation station = sdk::proto::AllianceStation::Red1;
    bool ready = false;
    bool connected = true;
    double rttMs = 0.0;
};

class MultiplayerPanelModel : public QObject {
    Q_OBJECT
public:
    explicit MultiplayerPanelModel(AppServices& services, QObject* parent = nullptr);
    ~MultiplayerPanelModel() override;

    // ---- live 3D runtime seam ------------------------------------------------------------
    IRuntimeHost& runtimeHost() { return *runtimeHost_; }
    bool active() const { return host_ != nullptr || client_ != nullptr; }
    bool isDevBuild() const;

    // ---- project helpers -----------------------------------------------------------------
    bool hasOpenProject() const;
    QString openProjectName() const;
    sdk::RobotConfig activeRobotConfig() const;

    // ---- host controls -------------------------------------------------------------------
    sdk::Status startHosting(const QString& displayName, bool useRelay, const QString& relayHost,
                             std::uint16_t port, bool spectatorsEnabled, const QString& gamePluginId,
                             const sdk::RobotConfig& robotConfig, const QString& advertiseHost = {},
                             bool customRelay = false, sdk::Alliance hostAlliance = sdk::Alliance::Blue,
                             std::optional<sdk::RobotStartPose> hostStartPose = std::nullopt,
                             const QString& startOptionId = {});
    void stopHosting();
    bool hosting() const { return host_ != nullptr; }
    bool hostingWithBuiltInRelay() const { return host_ != nullptr && hostUsesBuiltInRelay_; }
    bool localRobotReady() const;
    QString roomCode() const;
    QString shareCode() const;
    QString inviteLink() const;
    QString hostStatusText() const;
    bool allPlayersReady() const;
    bool startMatch();
    bool startFreeMode(sdk::proto::RobotMode mode);
    void disableFreeMode();
    void abortMatch();
    void returnToLobby();
    void setSpectatorsEnabled(bool enabled);
    bool assignStation(sdk::net::PeerId peerId, sdk::proto::AllianceStation station);
    bool kickPeer(sdk::net::PeerId peerId);

    // ---- emulator client controls --------------------------------------------------------
    sdk::Status joinAsEmulator(const QString& roomCodeOrUri, const QString& displayName,
                               sdk::Alliance preferredAlliance, const sdk::RobotConfig& robotConfig,
                               const QString& relayHostOverride = {}, std::uint16_t relayPort = 7777,
                               std::optional<sdk::RobotStartPose> preferredStartPose = std::nullopt,
                               const QString& startOptionId = {}, bool directIp = false);
    void leaveMatch();
    void stopAll();
    bool joinedAsClient() const { return client_ != nullptr; }
    void setClientReady(bool ready);
    bool clientReady() const { return clientReady_; }
    QString clientStatusText() const;
    double clientRttMs() const;

    // ---- lobby alliance & legal starting-position controls -------------------------------
    sdk::Status setLocalAlliance(sdk::Alliance alliance);
    sdk::Status setLocalStartPose(bool useDefault, const sdk::RobotStartPose& pose, const QString& optionId = {});
    std::vector<sdk::StartPosition> legalStartPresetsForGame(const QString& gamePluginId,
                                                             const sdk::ChassisSpec& chassis) const;
    sdk::Status validateStartPoseForGame(const QString& gamePluginId, sdk::Alliance alliance,
                                         const sdk::RobotStartPose& pose, const sdk::ChassisSpec& chassis) const;
    std::vector<sdk::StartPosition> activeLegalStartPresets() const;
    sdk::Status validateActiveStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose) const;
    sdk::RobotStartPose localStartPose() const;
    QString selectedStartOptionId() const { return selectedStartOptionId_; }
    QString setupNotice() const;
    QString activeGamePluginId() const { return QString::fromStdString(runtimeHost_->activeGamePluginId()); }

    // ---- shared observation --------------------------------------------------------------
    match_ui::ProjectedMultiplayerView projectRunView() const;
    std::vector<MultiplayerRosterRow> roster() const;
    core::match::MatchPhase matchPhase() const;
    double phaseRemainingS() const;
    sdk::proto::AllianceStation localStation() const;
    int redScore() const;
    int blueScore() const;
    QString localRobotStatusText() const;
    int configuredRelayPreset() const;
    QString configuredRelayLabel() const;
    QString configuredRelayHost() const;

signals:
    void changed();
    void activeChanged(bool active);

private:
    QString appVersion() const;
    std::shared_ptr<const sdk::ISimSnapshot> latestSnapshot() const;
    sdk::Result<std::unique_ptr<host::MultiplayerRobotBridge>> startLocalRobotBridge(const sdk::RobotConfig& cfg);
    void teardownRobotBridge();

    AppServices& services_;
    std::unique_ptr<match_ui::MatchRuntimeAdapter> runtimeHost_;
    std::unique_ptr<host::MultiplayerHost> host_;
    std::unique_ptr<host::MultiplayerClient> client_;
    std::unique_ptr<host::MultiplayerRobotBridge> robotBridge_;
    std::shared_ptr<const sdk::RobotConfig> activeLocalConfig_;
    QString selectedStartOptionId_;
    QString lastSetupNotice_;
    bool hostUsesBuiltInRelay_ = false;
    bool clientReady_ = false;
    bool wasActive_ = false;
};

}  // namespace wpiemu::app
