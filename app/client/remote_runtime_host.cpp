#include "client/remote_runtime_host.h"

#include <thread>

#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/sdk/game/default_field.h"

namespace wpiemu::app::client {

RemoteRuntimeHost::RemoteRuntimeHost(host::HostMatchRegistries registries, QString appVersion, QObject* parent)
    : IRuntimeHost(parent), reg_(registries), appVersion_(std::move(appVersion)) {
    scene_.field = std::make_shared<const sdk::FieldDescription>(sdk::defaultFieldDescription());
    pollTimer_.setInterval(16);  // ~60 Hz UI refresh
    connect(&pollTimer_, &QTimer::timeout, this, &RemoteRuntimeHost::pollClient);
}

RemoteRuntimeHost::~RemoteRuntimeHost() { disconnectMatch(); }

sdk::Status RemoteRuntimeHost::connectMatch(const net::InviteLink& invite, const QString& displayName,
                                            sdk::net::ClientRole role, sdk::Alliance preferredAlliance,
                                            const sdk::RobotConfig& robotConfig,
                                            const core::match::ManualInputMap& inputMap,
                                            std::optional<std::array<std::uint8_t, 16>> rejoinToken,
                                            std::optional<sdk::RobotStartPose> preferredStartPose) {
    disconnectMatch();

    localConfig_ = std::make_shared<const sdk::RobotConfig>(robotConfig);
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
    sceneBuiltForJoin_ = false;
    localReady_ = false;
    lastPublishedSnap_ = nullptr;
    uiEmitDivider_ = 0;
    activeGamePluginId_.clear();
    client_->startLoop();

    status_.process = sdk::ProcessState::Running;
    status_.link = sdk::LinkState::Connecting;
    status_.programStarted = true;
    status_.simulating = true;
    status_.detail = tr("Connecting to match...");
    emit statusChanged();
    emit matchStateChanged();

    pollTimer_.start();
    return sdk::okStatus();
}

void RemoteRuntimeHost::disconnectMatch() {
    pollTimer_.stop();
    if (client_) {
        savedRejoinToken_ = client_->rejoinToken();
        client_->stopLoop();
        client_.reset();
    }
    if (status_.process != sdk::ProcessState::Idle) {
        status_ = HostStatus{};
        emit statusChanged();
        emit matchStateChanged();
    }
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

core::match::MatchPhase RemoteRuntimeHost::matchPhase() const {
    return client_ ? client_->matchPhase() : core::match::MatchPhase::Lobby;
}

sdk::proto::AllianceStation RemoteRuntimeHost::assignedStation() const {
    return client_ ? client_->assignedStation() : sdk::proto::stationOf(lastAlliance_, 1);
}

std::vector<host::RosterMemberInfo> RemoteRuntimeHost::roster() const {
    return client_ ? client_->roster() : std::vector<host::RosterMemberInfo>{};
}

std::shared_ptr<const sdk::ISimSnapshot> RemoteRuntimeHost::latestSnapshot() const {
    return client_ ? client_->latestSnapshot() : nullptr;
}

void RemoteRuntimeHost::setDriverStation(const sdk::proto::DsState& state) {
    if (client_) client_->setJoysticks(state.joysticks);
}

void RemoteRuntimeHost::rebuildSceneForGame(const std::string& gamePluginId) {
    sdk::IGameModule* mod = (reg_.plugins && !gamePluginId.empty()) ? reg_.plugins->find(gamePluginId) : nullptr;
    HostProject proj;
    proj.config = (lastRole_ != sdk::net::ClientRole::Spectator) ? localConfig_ : nullptr;
    proj.game = mod;
    proj.defaultStation = client_ ? client_->assignedStation() : sdk::proto::AllianceStation::Blue1;

    HostScene next = makeHostScene(proj);
    if (mod != nullptr) {
        auto tmpWorld = core::physics::createBox3dWorld();
        if (auto f = mod->createField(*tmpWorld); f) {
            next.field = std::make_shared<const sdk::FieldDescription>(f.value()->description());
        }
    }
    if (!next.field) next.field = std::make_shared<const sdk::FieldDescription>(sdk::defaultFieldDescription());

    scene_ = std::move(next);
    activeGamePluginId_ = gamePluginId;
    emit sceneChanged();
}

void RemoteRuntimeHost::pollClient() {
    if (!client_) return;

    const auto st = client_->sessionState();
    HostStatus next = status_;
    if (st == host::ClientSessionState::Joined) {
        savedRejoinToken_ = client_->rejoinToken();
        next.process = sdk::ProcessState::Running;
        next.link = sdk::LinkState::Connected;
        next.programStarted = true;
        next.simulating = true;
        next.detail = QString::fromStdString(client_->statusDetail());
        if (!sceneBuiltForJoin_ || client_->gamePluginId() != activeGamePluginId_) {
            sceneBuiltForJoin_ = true;
            rebuildSceneForGame(client_->gamePluginId());
        }
    } else if (st == host::ClientSessionState::Rejected || st == host::ClientSessionState::Disconnected) {
        next.link = sdk::LinkState::Disconnected;
        next.detail = QString::fromStdString(client_->statusDetail());
    } else {
        next.link = sdk::LinkState::Connecting;
        next.detail = QString::fromStdString(client_->statusDetail());
    }

    if (next != status_) {
        status_ = next;
        emit statusChanged();
    }

    for (const sdk::SoundCue& cue : client_->takeSoundCues()) {
        emit soundCue(QString::fromStdString(cue.id));
    }

    const auto snap = client_->latestSnapshot();
    if (snap && snap.get() != lastPublishedSnap_) {
        lastPublishedSnap_ = snap.get();
        emit snapshotPublished();
    }

    const auto phase = client_->matchPhase();
    const bool stateEdge = (st != lastEmittedState_ || phase != lastEmittedPhase_);
    if (stateEdge || ++uiEmitDivider_ >= 12) {  // ~5 Hz steady UI updates + immediate on state/phase edges
        uiEmitDivider_ = 0;
        lastEmittedState_ = st;
        lastEmittedPhase_ = phase;
        emit matchStateChanged();
    }
}

}  // namespace wpiemu::app::client
