#include "client/remote_runtime_host.h"

#include <thread>

#include "wpiemu/core/physics/box3d_world.h"

namespace wpiemu::app::client {

RemoteRuntimeHost::RemoteRuntimeHost(host::HostMatchRegistries registries, QString appVersion, QObject* parent)
    : QObject(parent),
      reg_(registries),
      appVersion_(std::move(appVersion)),
      adapter_(
          [this, registries]() {
              match_ui::MatchRuntimeAdapter::Config cfg;
              cfg.plugins = registries.plugins;
              cfg.onStop = [this]() { disconnectMatch(); };
              cfg.onPollExtras = [this]() {
                  if (client_ && client_->sessionState() == host::ClientSessionState::Joined) {
                      savedRejoinToken_ = client_->rejoinToken();
                  }
              };
              cfg.steadyEmitDivider = 12;
              return cfg;
          }(),
          this) {
    connect(&adapter_, &match_ui::MatchRuntimeAdapter::matchStateChanged, this,
            &RemoteRuntimeHost::matchStateChanged);
}

RemoteRuntimeHost::~RemoteRuntimeHost() { disconnectMatch(); }

sdk::Status RemoteRuntimeHost::connectMatch(const net::InviteLink& invite, const QString& displayName,
                                            sdk::net::ClientRole role, sdk::Alliance preferredAlliance,
                                            const sdk::RobotConfig& robotConfig,
                                            const core::match::ManualInputMap& inputMap,
                                            std::optional<std::array<std::uint8_t, 16>> rejoinToken,
                                            std::optional<sdk::RobotStartPose> preferredStartPose) {
    disconnectMatch();

    auto localConfig = std::make_shared<const sdk::RobotConfig>(robotConfig);
    lastInvite_ = invite;
    lastDisplayName_ = displayName;
    lastRole_ = role;
    lastAlliance_ = preferredAlliance;
    lastPreferredStartPose_ = preferredStartPose;
    lastRobotConfig_ = robotConfig;
    lastInputMap_ = inputMap;
    hasLastJoin_ = true;

    host::ClientMatchOptions opts;
    opts.invite = invite;
    opts.appVersion = appVersion_.toStdString();
    opts.displayName = displayName.toStdString();
    opts.role = role;
    opts.preferredAlliance = preferredAlliance;
    opts.preferredStartPose = preferredStartPose;
    opts.robotConfig = robotConfig;
    opts.inputMap = inputMap;
    opts.rejoinToken = rejoinToken;
    opts.physicsWorkers = core::physics::resolveWorkerCount(0, std::thread::hardware_concurrency());

    auto res = host::MultiplayerClient::create(reg_, std::move(opts));
    if (!res) return res.error();

    client_ = std::move(res).value();
    localReady_ = false;
    client_->startLoop();
    adapter_.bindClient(client_.get(), std::move(localConfig), sdk::proto::stationOf(preferredAlliance, 1),
                        role != sdk::net::ClientRole::Spectator);
    emit matchStateChanged();
    return sdk::okStatus();
}

void RemoteRuntimeHost::disconnectMatch() {
    const bool wasActive = client_ != nullptr || adapter_.status().process != sdk::ProcessState::Idle;
    if (client_) {
        savedRejoinToken_ = client_->rejoinToken();
    }
    adapter_.clearSession();
    if (client_) {
        client_->stopLoop();
        client_.reset();
    }
    if (wasActive) emit matchStateChanged();
}

bool RemoteRuntimeHost::rejoinLastMatch() {
    if (!hasLastJoin_) return false;
    return connectMatch(lastInvite_, lastDisplayName_, lastRole_, lastAlliance_, lastRobotConfig_, lastInputMap_,
                        savedRejoinToken_, lastPreferredStartPose_)
        .ok();
}

void RemoteRuntimeHost::setReady(bool ready) {
    localReady_ = ready;
    if (client_) client_->setReady(ready);
    emit matchStateChanged();
}

void RemoteRuntimeHost::setInputMap(const core::match::ManualInputMap& map) {
    lastInputMap_ = map;
    if (client_) client_->setInputMap(map);
}

sdk::Status RemoteRuntimeHost::requestLobbySetup(std::optional<sdk::Alliance> alliance,
                                                 std::optional<sdk::RobotStartPose> startPose,
                                                 bool resetStartPose) {
    if (!client_) return sdk::makeError(sdk::ErrorCode::InvalidState, "Not connected");
    client_->clearSetupNotice();
    const auto st = client_->requestLobbySetup(alliance, startPose, resetStartPose);
    emit matchStateChanged();
    return st;
}

std::vector<sdk::StartPosition> RemoteRuntimeHost::legalStartPresets() const {
    return client_ ? client_->legalStartPresets() : std::vector<sdk::StartPosition>{};
}

sdk::Status RemoteRuntimeHost::validateStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose) const {
    if (!client_) return sdk::makeError(sdk::ErrorCode::InvalidState, "Not connected");
    return client_->validateLocalStartPose(alliance, pose);
}

sdk::RobotStartPose RemoteRuntimeHost::currentStartPose() const {
    return client_ ? client_->currentStartPose() : sdk::RobotStartPose{};
}

QString RemoteRuntimeHost::lastSetupNotice() const {
    return client_ ? QString::fromStdString(client_->lastSetupNotice()) : QString();
}

void RemoteRuntimeHost::clearSetupNotice() {
    if (client_) client_->clearSetupNotice();
}

host::ClientSessionState RemoteRuntimeHost::sessionState() const {
    return client_ ? client_->sessionState() : host::ClientSessionState::Disconnected;
}

QString RemoteRuntimeHost::statusDetail() const {
    return client_ ? QString::fromStdString(client_->statusDetail()) : tr("Not connected");
}

double RemoteRuntimeHost::rttMs() const { return client_ ? client_->rttMs() : 0.0; }

sdk::MatchPhase RemoteRuntimeHost::matchPhase() const {
    return client_ ? client_->matchPhase() : sdk::MatchPhase::Lobby;
}

sdk::proto::AllianceStation RemoteRuntimeHost::assignedStation() const {
    return client_ ? client_->assignedStation() : sdk::proto::stationOf(lastAlliance_, 1);
}

std::vector<host::RosterMemberInfo> RemoteRuntimeHost::roster() const {
    return client_ ? client_->roster() : std::vector<host::RosterMemberInfo>{};
}

match_ui::ProjectedMultiplayerView RemoteRuntimeHost::projectRunView(bool visible,
                                                                     const QString& selectedStartOptionId) const {
    const auto st = sessionState();
    const auto phase = matchPhase();

    double phaseRemainingS = 0.0;
    int redScore = 0;
    int blueScore = 0;
    if (const auto snap = adapter_.latestSnapshot()) {
        const auto& mi = snap->matchInfo();
        phaseRemainingS = mi.phaseRemainingS;
        redScore = mi.redScore;
        blueScore = mi.blueScore;
    }

    QString connText;
    bool allowRejoin = false;
    if (st == host::ClientSessionState::Joined) {
        connText = tr("Connected (%1 ms RTT)").arg(rttMs(), 0, 'f', 0);
    } else if (st == host::ClientSessionState::Connecting) {
        connText = statusDetail();
    } else {
        connText = statusDetail();
        allowRejoin = canRejoin();
    }

    match_ui::MatchViewProjectionInput in;
    in.visible = visible;
    in.isHost = false;
    in.isSpectator = (lastRole_ == sdk::net::ClientRole::Spectator);
    in.canEditLobby = (st == host::ClientSessionState::Joined);
    in.phase = phase;
    in.phaseRemainingS = phaseRemainingS;
    in.localReady = localReady_;
    in.localStation = assignedStation();
    in.localStartPose = currentStartPose();
    in.selectedStartOptionId = selectedStartOptionId;
    in.setupNotice = lastSetupNotice();
    in.redScore = redScore;
    in.blueScore = blueScore;
    in.roleText = QString::fromLatin1(sdk::matchPhaseName(phase));
    in.statusText = connText;
    in.canRejoin = allowRejoin;
    in.showLobbyButton = false;
    in.leaveLabel = tr("Leave Match");
    in.roster = roster();
    if (!in.isSpectator && in.canEditLobby && phase == sdk::MatchPhase::Lobby) {
        in.legalPresets = legalStartPresets();
        in.robotConfigPositions = lastRobotConfig_.startPositions;
    }
    in.validatePose = [this](sdk::Alliance a, const sdk::RobotStartPose& p) { return validateStartPose(a, p); };
    return match_ui::projectMultiplayerView(in);
}

}  // namespace wpiemu::app::client
