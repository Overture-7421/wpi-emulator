#include "common/multiplayer_service.h"

#include "host/multiplayer_client.h"
#include "host/multiplayer_host.h"
#include "ui/relay_presets.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/net/crypto.h"

namespace wpiemu::app {
namespace {

std::vector<MultiplayerRosterRow> toRows(const std::vector<host::RosterMemberInfo>& src) {
    std::vector<MultiplayerRosterRow> out;
    out.reserve(src.size());
    for (const auto& m : src) {
        out.push_back({m.peerId, m.robotId, QString::fromStdString(m.displayName), m.role, m.station,
                       m.ready, m.connected, m.rttMs});
    }
    return out;
}

}  // namespace

MultiplayerPanelModel::MultiplayerPanelModel(AppServices& services, QObject* parent)
    : QObject(parent), services_(services) {
    pollTimer_.setInterval(100);
    connect(&pollTimer_, &QTimer::timeout, this, &MultiplayerPanelModel::changed);
}

MultiplayerPanelModel::~MultiplayerPanelModel() {
    stopHosting();
    leaveMatch();
}

QString MultiplayerPanelModel::appVersion() const {
#ifdef WPIEMU_APP_VERSION
    return QStringLiteral(WPIEMU_APP_VERSION);
#else
    return QStringLiteral("0.0.0");
#endif
}

int MultiplayerPanelModel::configuredRelayPreset() const {
    return services_.settings().data().relayPreset;
}

QString MultiplayerPanelModel::configuredRelayLabel() const {
    const int p = services_.settings().data().relayPreset;
    if (p == 1) return tr("Development Relay");
    if (p == 2) return tr("Custom Server");
    return tr("Official Relay");
}

QString MultiplayerPanelModel::configuredRelayHost() const {
    const auto& d = services_.settings().data();
    if (d.relayPreset == 1) return QString::fromStdString(ui::developmentRelayHost());
    if (d.relayPreset == 2 && !d.customRelayHost.trimmed().isEmpty()) return d.customRelayHost.trimmed();
    return QString::fromStdString(ui::productionRelayHost());
}

sdk::Status MultiplayerPanelModel::startHosting(const QString& displayName, bool useRelay, const QString& relayHost,
                                                std::uint16_t port, bool spectatorsEnabled, const QString& gamePluginId,
                                                const sdk::RobotConfig& robotConfig, const QString& advertiseHost,
                                                bool customRelay) {
    stopHosting();
    leaveMatch();

    host::HostMatchRegistries regs{&services_.plugins(), &services_.mechanisms(), &services_.drivetrains(),
                                   &services_.tireModels(), nullptr, nullptr};
    host::HostMatchOptions opts;
    opts.appVersion = appVersion().toStdString();
    opts.hostDisplayName = displayName.trimmed().isEmpty() ? "Host" : displayName.trimmed().toStdString();
    opts.hostRobotConfig = robotConfig;
    opts.gamePluginId = gamePluginId.toStdString();
    opts.spectatorsEnabled = spectatorsEnabled;
    opts.useRelay = useRelay;
    const QString effectiveHost = relayHost.trimmed().isEmpty() ? configuredRelayHost() : relayHost.trimmed();
    opts.relayHost = effectiveHost.toStdString();
    opts.relayPort = port == 0 ? ui::kDefaultRelayPort : port;
    opts.bindIp = useRelay ? "0.0.0.0" : (advertiseHost.isEmpty() ? "0.0.0.0" : advertiseHost.toStdString());
    opts.advertiseHost = advertiseHost.isEmpty() ? "127.0.0.1" : advertiseHost.toStdString();
    opts.physicsWorkers = std::max(1, services_.settings().data().physicsThreads);

    auto res = host::MultiplayerHost::create(regs, std::move(opts));
    if (!res) return res.error();

    hostUsesBuiltInRelay_ = useRelay && !customRelay && configuredRelayPreset() != 2;
    host_ = std::move(res).value();
    host_->startLoop();
    pollTimer_.start();
    emit changed();
    return sdk::okStatus();
}

void MultiplayerPanelModel::stopHosting() {
    if (!host_) return;
    host_->stopLoop();
    host_.reset();
    hostUsesBuiltInRelay_ = false;
    if (!client_) pollTimer_.stop();
    emit changed();
}

QString MultiplayerPanelModel::roomCode() const {
    return host_ ? QString::fromStdString(host_->roomCodeString()) : QString();
}

QString MultiplayerPanelModel::shareCode() const {
    if (!host_) return QString();
    return hostUsesBuiltInRelay_ ? roomCode() : inviteLink();
}

QString MultiplayerPanelModel::inviteLink() const {
    return host_ ? QString::fromStdString(host_->inviteLinkString()) : QString();
}

QString MultiplayerPanelModel::hostStatusText() const {
    if (!host_) return tr("Not hosting");
    const auto st = host_->linkState();
    if (st == net::LinkState::ConnectingRelay) return tr("Connecting to relay...");
    if (st == net::LinkState::Failed) return tr("Relay connection failed");
    return tr("Hosting — %1").arg(QString::fromLatin1(core::match::matchPhaseName(host_->matchPhase())));
}

bool MultiplayerPanelModel::allPlayersReady() const { return host_ && host_->allPlayersReady(); }

bool MultiplayerPanelModel::startMatch() {
    const bool ok = host_ && host_->startMatch();
    emit changed();
    return ok;
}

void MultiplayerPanelModel::abortMatch() {
    if (host_) host_->abortMatch();
    emit changed();
}

void MultiplayerPanelModel::returnToLobby() {
    if (host_) host_->returnToLobby();
    emit changed();
}

void MultiplayerPanelModel::setSpectatorsEnabled(bool enabled) {
    if (host_) host_->setSpectatorsEnabled(enabled);
    emit changed();
}

bool MultiplayerPanelModel::assignStation(sdk::net::PeerId peerId, sdk::proto::AllianceStation station) {
    const bool ok = host_ && host_->assignStation(peerId, station);
    emit changed();
    return ok;
}

bool MultiplayerPanelModel::kickPeer(sdk::net::PeerId peerId) {
    const bool ok = host_ && host_->kickPeer(peerId);
    emit changed();
    return ok;
}

sdk::Status MultiplayerPanelModel::joinAsEmulator(const QString& roomCodeOrUri, const QString& displayName,
                                                  sdk::Alliance preferredAlliance, const sdk::RobotConfig& robotConfig,
                                                  const QString& relayHostOverride, std::uint16_t relayPort) {
    stopHosting();
    leaveMatch();

    const QString defaultHost =
        relayHostOverride.trimmed().isEmpty() ? configuredRelayHost() : relayHostOverride.trimmed();
    const std::uint16_t effectivePort = relayPort == 0 ? ui::kDefaultRelayPort : relayPort;
    auto parsed = net::InviteLink::parseCodeOrUri(roomCodeOrUri.trimmed().toStdString(), defaultHost.toStdString(),
                                                  effectivePort);
    if (!parsed) return parsed.error();

    host::HostMatchRegistries regs{&services_.plugins(), &services_.mechanisms(), &services_.drivetrains(),
                                   &services_.tireModels(), nullptr, nullptr};
    host::ClientMatchOptions opts;
    opts.invite = parsed.value();
    opts.appVersion = appVersion().toStdString();
    opts.displayName = displayName.trimmed().isEmpty() ? "Emulator" : displayName.trimmed().toStdString();
    opts.role = sdk::net::ClientRole::EmulatorPlayer;
    opts.preferredAlliance = preferredAlliance;
    opts.robotConfig = robotConfig;
    opts.inputMap = core::match::ManualInputMap::defaultFor(robotConfig);

    auto res = host::MultiplayerClient::create(regs, std::move(opts));
    if (!res) return res.error();

    client_ = std::move(res).value();
    client_->startLoop();
    pollTimer_.start();
    emit changed();
    return sdk::okStatus();
}

void MultiplayerPanelModel::leaveMatch() {
    if (!client_) return;
    client_->stopLoop();
    client_.reset();
    if (!host_) pollTimer_.stop();
    emit changed();
}

void MultiplayerPanelModel::setClientReady(bool ready) {
    if (client_) client_->setReady(ready);
    emit changed();
}

QString MultiplayerPanelModel::clientStatusText() const {
    if (!client_) return tr("Not connected");
    const auto st = client_->sessionState();
    if (st == host::ClientSessionState::Joined) {
        return tr("Connected (%1 ms RTT) — %2")
            .arg(client_->rttMs(), 0, 'f', 0)
            .arg(QString::fromLatin1(core::match::matchPhaseName(client_->matchPhase())));
    }
    return QString::fromStdString(client_->statusDetail());
}

double MultiplayerPanelModel::clientRttMs() const { return client_ ? client_->rttMs() : 0.0; }

std::vector<MultiplayerRosterRow> MultiplayerPanelModel::roster() const {
    if (host_) return toRows(host_->roster());
    if (client_) return toRows(client_->roster());
    return {};
}

core::match::MatchPhase MultiplayerPanelModel::matchPhase() const {
    if (host_) return host_->matchPhase();
    if (client_) return client_->matchPhase();
    return core::match::MatchPhase::Lobby;
}

}  // namespace wpiemu::app
