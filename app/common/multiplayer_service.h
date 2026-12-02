#pragma once

// MVVM service / view-model in app/common for hosting a 3v3 match or joining as an emulator client.
// Owns host::MultiplayerHost / host::MultiplayerClient privately so app/shell never includes app/host.

#include <QObject>
#include <QString>
#include <QTimer>

#include <cstdint>
#include <memory>
#include <vector>

#include "common/app_services.h"
#include "wpiemu/core/match/match_controller.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::app::host {
class MultiplayerHost;
class MultiplayerClient;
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

    // ---- host controls -------------------------------------------------------------------
    sdk::Status startHosting(const QString& displayName, bool useRelay, const QString& relayHost,
                             std::uint16_t port, bool spectatorsEnabled, const QString& gamePluginId,
                             const sdk::RobotConfig& robotConfig, const QString& advertiseHost = {},
                             bool customRelay = false);
    void stopHosting();
    bool hosting() const { return host_ != nullptr; }
    bool hostingWithBuiltInRelay() const { return host_ != nullptr && hostUsesBuiltInRelay_; }
    QString roomCode() const;
    QString shareCode() const;
    QString inviteLink() const;
    QString hostStatusText() const;
    bool allPlayersReady() const;
    bool startMatch();
    void abortMatch();
    void returnToLobby();
    void setSpectatorsEnabled(bool enabled);
    bool assignStation(sdk::net::PeerId peerId, sdk::proto::AllianceStation station);
    bool kickPeer(sdk::net::PeerId peerId);

    // ---- emulator client controls --------------------------------------------------------
    sdk::Status joinAsEmulator(const QString& roomCodeOrUri, const QString& displayName,
                               sdk::Alliance preferredAlliance, const sdk::RobotConfig& robotConfig,
                               const QString& relayHostOverride = {}, std::uint16_t relayPort = 7777);
    void leaveMatch();
    bool joinedAsClient() const { return client_ != nullptr; }
    void setClientReady(bool ready);
    QString clientStatusText() const;
    double clientRttMs() const;

    // ---- shared observation --------------------------------------------------------------
    std::vector<MultiplayerRosterRow> roster() const;
    core::match::MatchPhase matchPhase() const;
    int configuredRelayPreset() const;
    QString configuredRelayLabel() const;
    QString configuredRelayHost() const;

signals:
    void changed();

private:
    QString appVersion() const;

    AppServices& services_;
    std::unique_ptr<host::MultiplayerHost> host_;
    std::unique_ptr<host::MultiplayerClient> client_;
    bool hostUsesBuiltInRelay_ = false;
    QTimer pollTimer_;
};

}  // namespace wpiemu::app
