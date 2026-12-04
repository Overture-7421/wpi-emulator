#include "match_ui/match_runtime_adapter.h"

#include <algorithm>
#include <utility>

#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/sdk/game/default_field.h"

namespace wpiemu::app::match_ui {

HostScene buildMatchScene(const sdk::GamePluginRegistry* plugins, core::config::PluginRegistrar* registrar,
                          const std::string& gamePluginId,
                          const std::shared_ptr<const sdk::RobotConfig>& localConfig,
                          sdk::proto::AllianceStation station) {
    sdk::IGameModule* mod = (plugins != nullptr && !gamePluginId.empty()) ? plugins->find(gamePluginId) : nullptr;
    if (mod != nullptr && registrar != nullptr) (void)registrar->ensureRegistered(*mod);

    HostProject proj;
    proj.config = localConfig;
    proj.game = mod;
    proj.defaultStation = station;
    HostScene next = makeHostScene(proj);
    if (mod != nullptr) {
        auto tmpWorld = core::physics::createBox3dWorld();
        if (tmpWorld) {
            if (auto f = mod->createField(*tmpWorld); f) {
                next.field = std::make_shared<const sdk::FieldDescription>(f.value()->description());
            }
        }
    }
    if (!next.field) next.field = std::make_shared<const sdk::FieldDescription>(sdk::defaultFieldDescription());
    return next;
}

MatchRuntimeAdapter::MatchRuntimeAdapter(Config config, QObject* parent)
    : IRuntimeHost(parent), config_(std::move(config)) {
    scene_.field = std::make_shared<const sdk::FieldDescription>(sdk::defaultFieldDescription());
    pollTimer_.setInterval(std::max(5, config_.pollIntervalMs));
    connect(&pollTimer_, &QTimer::timeout, this, &MatchRuntimeAdapter::pump);
}

MatchRuntimeAdapter::~MatchRuntimeAdapter() { pollTimer_.stop(); }

void MatchRuntimeAdapter::bindHost(host::MultiplayerHost* host, const std::string& gamePluginId,
                                   std::shared_ptr<const sdk::RobotConfig> localConfig,
                                   sdk::proto::AllianceStation station) {
    host_ = host;
    client_ = nullptr;
    localConfig_ = std::move(localConfig);
    includeLocalConfigInScene_ = true;
    clientSceneBuilt_ = false;
    lastPublishedSnap_ = nullptr;
    uiEmitDivider_ = 0;
    rebuildScene(gamePluginId, localConfig_, station);
    if (host_ != nullptr) {
        pollTimer_.start();
        pump();
    }
}

void MatchRuntimeAdapter::bindClient(host::MultiplayerClient* client,
                                     std::shared_ptr<const sdk::RobotConfig> localConfig,
                                     sdk::proto::AllianceStation initialStation, bool includeLocalConfigInScene) {
    host_ = nullptr;
    client_ = client;
    localConfig_ = std::move(localConfig);
    includeLocalConfigInScene_ = includeLocalConfigInScene;
    clientSceneBuilt_ = false;
    activeGamePluginId_.clear();
    lastPublishedSnap_ = nullptr;
    uiEmitDivider_ = 0;
    rebuildScene({}, includeLocalConfigInScene_ ? localConfig_ : nullptr, initialStation);
    if (client_ != nullptr) {
        HostStatus st;
        st.process = sdk::ProcessState::Running;
        st.link = sdk::LinkState::Connecting;
        st.programStarted = true;
        st.simulating = true;
        st.detail = config_.clientDetailText ? config_.clientDetailText() : tr("Connecting to match...");
        setStatus(st);
        pollTimer_.start();
        pump();
    }
}

void MatchRuntimeAdapter::clearSession() {
    pollTimer_.stop();
    host_ = nullptr;
    client_ = nullptr;
    localConfig_.reset();
    clientSceneBuilt_ = false;
    lastPublishedSnap_ = nullptr;
    uiEmitDivider_ = 0;
    setStatus(HostStatus{});
    emit matchStateChanged();
}

void MatchRuntimeAdapter::rebuildScene(const std::string& gamePluginId,
                                       std::shared_ptr<const sdk::RobotConfig> localConfig,
                                       sdk::proto::AllianceStation station) {
    scene_ = buildMatchScene(config_.plugins, config_.registrar, gamePluginId, localConfig, station);
    activeGamePluginId_ = gamePluginId;
    emit sceneChanged();
}

std::shared_ptr<const sdk::ISimSnapshot> MatchRuntimeAdapter::latestSnapshot() const {
    if (host_) return host_->latestSnapshot();
    if (client_) return client_->latestSnapshot();
    return nullptr;
}

void MatchRuntimeAdapter::stop() {
    if (config_.onStop) config_.onStop();
}

void MatchRuntimeAdapter::setDriverStation(const sdk::proto::DsState& state) {
    if (host_) host_->setHostJoysticks(state.joysticks);
    if (client_) client_->setJoysticks(state.joysticks);
}

void MatchRuntimeAdapter::setStatus(const HostStatus& status) {
    if (status == status_) return;
    status_ = status;
    emit statusChanged();
}

void MatchRuntimeAdapter::pumpNow() { pump(); }

void MatchRuntimeAdapter::pump() {
    if (config_.onPollExtras) config_.onPollExtras();

    bool stateEdge = false;
    if (host_) {
        for (const sdk::SoundCue& cue : host_->takeSoundCues()) emit soundCue(QString::fromStdString(cue.id));

        HostStatus st;
        st.process = sdk::ProcessState::Running;
        st.link = host_->linkState() == net::LinkState::Ready ? sdk::LinkState::Connected : sdk::LinkState::Connecting;
        st.programStarted = true;
        st.simulating = true;
        st.detail = config_.hostDetailText ? config_.hostDetailText() : tr("Hosting match");
        setStatus(st);

        const auto snap = host_->latestSnapshot();
        if (snap && snap.get() != lastPublishedSnap_) {
            lastPublishedSnap_ = snap.get();
            emit snapshotPublished();
        }

        const bool curReady = host_->allPlayersReady();
        const auto curPhase = host_->matchPhase();
        stateEdge = (curReady != lastAllReady_) || (curPhase != lastPhase_);
        if (stateEdge) {
            lastAllReady_ = curReady;
            lastPhase_ = curPhase;
        }
    } else if (client_) {
        for (const sdk::SoundCue& cue : client_->takeSoundCues()) emit soundCue(QString::fromStdString(cue.id));

        const auto cstate = client_->sessionState();
        HostStatus st;
        st.process = sdk::ProcessState::Running;
        st.programStarted = true;
        st.simulating = true;
        if (cstate == host::ClientSessionState::Joined) {
            st.link = sdk::LinkState::Connected;
            st.detail = config_.clientDetailText ? config_.clientDetailText()
                                                 : QString::fromStdString(client_->statusDetail());
            if (!clientSceneBuilt_ || client_->gamePluginId() != activeGamePluginId_) {
                clientSceneBuilt_ = true;
                rebuildScene(client_->gamePluginId(), includeLocalConfigInScene_ ? localConfig_ : nullptr,
                             client_->assignedStation());
            }
        } else if (cstate == host::ClientSessionState::Rejected || cstate == host::ClientSessionState::Disconnected) {
            st.link = sdk::LinkState::Disconnected;
            st.detail = config_.clientDetailText ? config_.clientDetailText()
                                                 : QString::fromStdString(client_->statusDetail());
        } else {
            st.link = sdk::LinkState::Connecting;
            st.detail = config_.clientDetailText ? config_.clientDetailText()
                                                 : QString::fromStdString(client_->statusDetail());
        }
        setStatus(st);

        const auto snap = client_->latestSnapshot();
        if (snap && snap.get() != lastPublishedSnap_) {
            lastPublishedSnap_ = snap.get();
            emit snapshotPublished();
        }

        const auto curPhase = client_->matchPhase();
        stateEdge = (cstate != lastClientState_) || (curPhase != lastPhase_);
        if (stateEdge) {
            lastClientState_ = cstate;
            lastPhase_ = curPhase;
        }
    } else {
        return;
    }

    const int divider = std::max(1, config_.steadyEmitDivider);
    if (stateEdge || ++uiEmitDivider_ >= divider) {
        uiEmitDivider_ = 0;
        emit matchStateChanged();
    }
}

}  // namespace wpiemu::app::match_ui
