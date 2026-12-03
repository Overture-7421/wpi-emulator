#include "common/multiplayer_service.h"

#include <QCoreApplication>
#include <QFileInfo>

#include <algorithm>
#include <thread>

#include "common/real_runtime_host.h"
#include "host/multiplayer_client.h"
#include "host/multiplayer_host.h"
#include "host/multiplayer_robot_bridge.h"
#include "ui/relay_presets.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/net/crypto.h"
#include "wpiemu/sdk/game/default_field.h"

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

}  // namespace

// ---- MultiplayerRuntimeHost -----------------------------------------------------------------

MultiplayerRuntimeHost::MultiplayerRuntimeHost(MultiplayerPanelModel& owner, QObject* parent)
    : IRuntimeHost(parent), owner_(owner) {
    scene_.field = std::make_shared<const sdk::FieldDescription>(sdk::defaultFieldDescription());
}

std::shared_ptr<const sdk::ISimSnapshot> MultiplayerRuntimeHost::latestSnapshot() const {
    return owner_.latestSnapshot();
}

void MultiplayerRuntimeHost::stop() { owner_.stopAll(); }

void MultiplayerRuntimeHost::setDriverStation(const sdk::proto::DsState& state) {
    owner_.setLocalJoysticks(state.joysticks);
}

void MultiplayerRuntimeHost::setScene(HostScene scene) {
    scene_ = std::move(scene);
    emit sceneChanged();
}

void MultiplayerRuntimeHost::setStatus(const HostStatus& status) {
    if (status == status_) return;
    status_ = status;
    emit statusChanged();
}

// ---- MultiplayerPanelModel ------------------------------------------------------------------

MultiplayerPanelModel::MultiplayerPanelModel(AppServices& services, QObject* parent)
    : QObject(parent),
      services_(services),
      runtimeHost_(std::make_unique<MultiplayerRuntimeHost>(*this, this)) {
    pollTimer_.setInterval(16);  // ~60 Hz live 3D refresh
    connect(&pollTimer_, &QTimer::timeout, this, &MultiplayerPanelModel::pumpRuntime);
}

MultiplayerPanelModel::~MultiplayerPanelModel() { stopAll(); }

QString MultiplayerPanelModel::appVersion() const { return services_.appVersion(); }

bool MultiplayerPanelModel::isDevBuild() const { return ui::isDevBuild(appVersion().toStdString()); }

bool MultiplayerPanelModel::hasOpenProject() const {
    return services_.session().hasProject() && services_.session().hasConfig();
}

QString MultiplayerPanelModel::openProjectName() const {
    return hasOpenProject() ? QFileInfo(services_.session().path()).fileName() : QString();
}

sdk::RobotConfig MultiplayerPanelModel::activeRobotConfig() const {
    if (activeLocalConfig_) return *activeLocalConfig_;
    if (const auto cfg = services_.session().config()) return *cfg;
    const auto scene = services_.runtime().scene();
    if (scene.config) return *scene.config;
    return makeDefaultSwerveRobot();
}

int MultiplayerPanelModel::configuredRelayPreset() const {
    const auto eff = ui::effectiveRelayPreset(services_.settings().data().relayPreset, appVersion().toStdString());
    return static_cast<int>(eff);
}

QString MultiplayerPanelModel::configuredRelayLabel() const {
    const auto eff = ui::effectiveRelayPreset(services_.settings().data().relayPreset, appVersion().toStdString());
    if (eff == ui::RelayPreset::Development) return tr("Development");
    if (eff == ui::RelayPreset::Custom) return tr("Custom Server");
    return tr("Official");
}

QString MultiplayerPanelModel::configuredRelayHost() const {
    const auto& d = services_.settings().data();
    const auto eff = ui::effectiveRelayPreset(d.relayPreset, appVersion().toStdString());
    if (eff == ui::RelayPreset::Development) return QString::fromStdString(ui::developmentRelayHost());
    if (eff == ui::RelayPreset::Custom && !d.customRelayHost.trimmed().isEmpty()) return d.customRelayHost.trimmed();
    return QString::fromStdString(ui::productionRelayHost());
}

sdk::Result<std::unique_ptr<host::MultiplayerRobotBridge>> MultiplayerPanelModel::startLocalRobotBridge(
    const sdk::RobotConfig& cfg) {
    if (!services_.session().hasProject()) {
        return sdk::makeError(sdk::ErrorCode::InvalidState, "No robot project is currently open");
    }
    const QString projectPath = services_.session().path();
    const auto& inspection = services_.session().inspection();

    host::Registries reg;
    reg.plugins = &services_.plugins();
    reg.seasons = &services_.seasons();
    reg.mechanisms = &services_.mechanisms();
    reg.drivetrains = &services_.drivetrains();
    reg.tireModels = &services_.tireModels();
    reg.registrar = &services_.pluginRegistrar();
    reg.pipeline = &services_.pipeline();
    reg.json = &services_.jsonCodec();

    host::Options opts;
    opts.projectDir = std::filesystem::path(projectPath.toStdU16String());
    opts.scratchDir = services_.appDataRoot() / "scratch";
    const int year = inspection.wpilibYear > 0
                         ? inspection.wpilibYear
                         : (services_.seasons().defaultSeason() ? services_.seasons().defaultSeason()->year : 0);
    opts.extensionLibrary = RealRuntimeHost::installedExtension(year);
    opts.extensionSearch.applicationDir =
        QCoreApplication::instance()
            ? std::filesystem::path(QCoreApplication::applicationDirPath().toStdU16String())
            : std::filesystem::path();
    const auto folder = [](const QString& text) {
        return text.isEmpty() ? std::filesystem::path() : std::filesystem::path(text.toStdU16String());
    };
    opts.wpilibHome = folder(services_.settings().data().wpilibHome);
    const JdkResolution jdk = services_.toolchain().resolveJdk(services_.toolchainInput(inspection));
    if (jdk.found) opts.javaHome = folder(jdk.home);

    return host::MultiplayerRobotBridge::launchProject(reg, cfg, std::move(opts));
}

void MultiplayerPanelModel::rebuildSceneFor(const std::string& gamePluginId,
                                            const std::shared_ptr<const sdk::RobotConfig>& localCfg,
                                            sdk::proto::AllianceStation station) {
    sdk::IGameModule* mod = !gamePluginId.empty() ? services_.plugins().find(gamePluginId) : nullptr;
    if (mod != nullptr) (void)services_.pluginRegistrar().ensureRegistered(*mod);

    HostProject proj;
    proj.config = localCfg;
    proj.game = mod;
    proj.defaultStation = station;
    HostScene next = makeHostScene(proj);
    if (mod != nullptr) {
        auto tmpWorld = core::physics::createBox3dWorld();
        if (auto f = mod->createField(*tmpWorld); f) {
            next.field = std::make_shared<const sdk::FieldDescription>(f.value()->description());
        }
    }
    if (!next.field) next.field = std::make_shared<const sdk::FieldDescription>(sdk::defaultFieldDescription());
    activeGamePluginId_ = gamePluginId;
    runtimeHost_->setScene(std::move(next));
}

void MultiplayerPanelModel::teardownRobotBridge() {
    if (host_) host_->setLocalRobotHook({});
    if (client_) client_->setLocalRobotHook({});
    if (robotBridge_) {
        robotBridge_->stop();
        robotBridge_.reset();
    }
}

sdk::Status MultiplayerPanelModel::startHosting(const QString& displayName, bool useRelay, const QString& relayHost,
                                                std::uint16_t port, bool spectatorsEnabled, const QString& gamePluginId,
                                                const sdk::RobotConfig& robotConfig, const QString& advertiseHost,
                                                bool customRelay, sdk::Alliance hostAlliance,
                                                std::optional<sdk::RobotStartPose> hostStartPose,
                                                const QString& startOptionId) {
    stopAll();

    const bool useCode = hasOpenProject();
    if (useCode) services_.runtime().stop();

    std::unique_ptr<host::MultiplayerRobotBridge> bridge;
    if (useCode) {
        auto bres = startLocalRobotBridge(robotConfig);
        if (!bres) return bres.error();
        bridge = std::move(bres).value();
    }

    host::HostMatchRegistries regs{&services_.plugins(), &services_.mechanisms(), &services_.drivetrains(),
                                   &services_.tireModels(), nullptr, nullptr};
    host::HostMatchOptions opts;
    opts.appVersion = appVersion().toStdString();
    opts.hostDisplayName = displayName.trimmed().isEmpty() ? "Host" : displayName.trimmed().toStdString();
    opts.hostStation = sdk::proto::stationOf(hostAlliance, 1);
    opts.hostStartPose = hostStartPose;
    opts.hostRobotConfig = robotConfig;
    opts.gamePluginId = gamePluginId.toStdString();
    opts.spectatorsEnabled = spectatorsEnabled;
    opts.useRelay = useRelay;
    const QString effectiveHost = relayHost.trimmed().isEmpty() ? configuredRelayHost() : relayHost.trimmed();
    opts.relayHost = effectiveHost.toStdString();
    opts.relayPort = port == 0 ? ui::kDefaultRelayPort : port;
    opts.bindIp = useRelay ? "0.0.0.0" : (advertiseHost.isEmpty() ? "0.0.0.0" : advertiseHost.toStdString());
    opts.bindPort = useRelay ? 0 : port;
    opts.advertiseHost = advertiseHost.isEmpty() ? "127.0.0.1" : advertiseHost.toStdString();
    opts.physicsWorkers = core::physics::resolveWorkerCount(
        services_.settings().data().physicsThreads, std::thread::hardware_concurrency());
    if (!useCode) {
        opts.hostActuatorSource = std::make_unique<core::match::ManualBrain>(
            core::match::ManualInputMap::defaultFor(robotConfig));
    }

    auto res = host::MultiplayerHost::create(regs, std::move(opts));
    if (!res) {
        if (bridge) bridge->stop();
        return res.error();
    }

    hostUsesBuiltInRelay_ =
        useRelay && !customRelay && configuredRelayPreset() != static_cast<int>(ui::RelayPreset::Custom);
    activeLocalConfig_ = std::make_shared<const sdk::RobotConfig>(robotConfig);
    selectedStartOptionId_ = hostStartPose ? startOptionId : QString();
    lastSetupNotice_.clear();
    host_ = std::move(res).value();
    robotBridge_ = std::move(bridge);
    if (robotBridge_) host_->setLocalRobotHook(robotBridge_->makeHook());

    rebuildSceneFor(gamePluginId.toStdString(), activeLocalConfig_, sdk::proto::stationOf(hostAlliance, 1));
    host_->startLoop();
    pollTimer_.start();
    pumpRuntime();

    if (!wasActive_) {
        wasActive_ = true;
        emit activeChanged(true);
    }
    emit changed();
    return sdk::okStatus();
}

void MultiplayerPanelModel::stopHosting() {
    if (!host_) return;
    host_->stopLoop();
    teardownRobotBridge();
    host_.reset();
    hostUsesBuiltInRelay_ = false;
    if (!client_) {
        activeLocalConfig_.reset();
        selectedStartOptionId_.clear();
        lastSetupNotice_.clear();
        pollTimer_.stop();
        runtimeHost_->setStatus(HostStatus{});
        if (wasActive_) {
            wasActive_ = false;
            emit activeChanged(false);
        }
    }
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
    if (st == net::LinkState::ConnectingRelay) return tr("Connecting to relay…");
    if (st == net::LinkState::Failed) return tr("Relay connection failed");
    return tr("Hosting — %1").arg(QString::fromLatin1(core::match::matchPhaseName(host_->matchPhase())));
}

bool MultiplayerPanelModel::allPlayersReady() const { return host_ && host_->allPlayersReady(); }

bool MultiplayerPanelModel::startMatch() {
    const bool ok = host_ && host_->startMatch();
    emit changed();
    return ok;
}

bool MultiplayerPanelModel::startFreeMode(sdk::proto::RobotMode mode) {
    const bool ok = host_ && host_->startFreeMode(mode);
    emit changed();
    return ok;
}

void MultiplayerPanelModel::disableFreeMode() {
    if (host_) host_->disableFreeMode();
    emit changed();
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
                                                  const QString& relayHostOverride, std::uint16_t relayPort,
                                                  std::optional<sdk::RobotStartPose> preferredStartPose,
                                                  const QString& startOptionId, bool directIp) {
    stopAll();

    const std::uint16_t effectivePort = relayPort == 0 ? ui::kDefaultRelayPort : relayPort;
    sdk::Result<net::InviteLink> parsed = sdk::makeError(sdk::ErrorCode::InvalidArgument, "invalid room code");
    if (directIp) {
        const QString trimmedCode = roomCodeOrUri.trimmed();
        const QString targetIp = relayHostOverride.trimmed();
        if (trimmedCode.startsWith(QStringLiteral("wpiemu://"))) {
            parsed = net::InviteLink::parse(trimmedCode.toStdString());
            if (parsed && !targetIp.isEmpty()) {
                parsed.value().useRelay = false;
                parsed.value().host = targetIp.toStdString();
                if (relayPort != 0) parsed.value().port = relayPort;
            }
        } else {
            if (targetIp.isEmpty()) {
                return sdk::makeError(sdk::ErrorCode::InvalidArgument, "Enter the host's LAN or VPN IP address");
            }
            auto sec = net::InviteSecret::parse(trimmedCode.toStdString());
            if (!sec) return sec.error();
            parsed = net::InviteLink{false, targetIp.toStdString(), effectivePort, sec.value()};
        }
    } else {
        const QString defaultHost =
            relayHostOverride.trimmed().isEmpty() ? configuredRelayHost() : relayHostOverride.trimmed();
        parsed = net::InviteLink::parseCodeOrUri(roomCodeOrUri.trimmed().toStdString(), defaultHost.toStdString(),
                                                 effectivePort);
    }
    if (!parsed) return parsed.error();

    const bool useCode = hasOpenProject();
    if (useCode) services_.runtime().stop();

    std::unique_ptr<host::MultiplayerRobotBridge> bridge;
    if (useCode) {
        auto bres = startLocalRobotBridge(robotConfig);
        if (!bres) return bres.error();
        bridge = std::move(bres).value();
    }

    host::HostMatchRegistries regs{&services_.plugins(), &services_.mechanisms(), &services_.drivetrains(),
                                   &services_.tireModels(), nullptr, nullptr};
    host::ClientMatchOptions opts;
    opts.invite = parsed.value();
    opts.appVersion = appVersion().toStdString();
    opts.displayName = displayName.trimmed().isEmpty() ? "Emulator" : displayName.trimmed().toStdString();
    opts.role = useCode ? sdk::net::ClientRole::EmulatorPlayer : sdk::net::ClientRole::SimplifiedPlayer;
    opts.preferredAlliance = preferredAlliance;
    opts.preferredStartPose = preferredStartPose;
    opts.robotConfig = robotConfig;
    opts.inputMap = core::match::ManualInputMap::defaultFor(robotConfig);
    opts.physicsWorkers = core::physics::resolveWorkerCount(
        services_.settings().data().physicsThreads, std::thread::hardware_concurrency());

    auto res = host::MultiplayerClient::create(regs, std::move(opts));
    if (!res) {
        if (bridge) bridge->stop();
        return res.error();
    }

    clientReady_ = false;
    clientSceneBuilt_ = false;
    activeLocalConfig_ = std::make_shared<const sdk::RobotConfig>(robotConfig);
    selectedStartOptionId_ = preferredStartPose ? startOptionId : QString();
    lastSetupNotice_.clear();
    client_ = std::move(res).value();
    robotBridge_ = std::move(bridge);
    if (robotBridge_) client_->setLocalRobotHook(robotBridge_->makeHook());

    rebuildSceneFor({}, activeLocalConfig_, sdk::proto::stationOf(preferredAlliance, 1));
    client_->startLoop();
    pollTimer_.start();
    pumpRuntime();

    if (!wasActive_) {
        wasActive_ = true;
        emit activeChanged(true);
    }
    emit changed();
    return sdk::okStatus();
}

void MultiplayerPanelModel::leaveMatch() {
    if (!client_) return;
    client_->stopLoop();
    teardownRobotBridge();
    client_.reset();
    clientReady_ = false;
    clientSceneBuilt_ = false;
    if (!host_) {
        activeLocalConfig_.reset();
        selectedStartOptionId_.clear();
        lastSetupNotice_.clear();
        pollTimer_.stop();
        runtimeHost_->setStatus(HostStatus{});
        if (wasActive_) {
            wasActive_ = false;
            emit activeChanged(false);
        }
    }
    emit changed();
}

void MultiplayerPanelModel::stopAll() {
    stopHosting();
    leaveMatch();
}

void MultiplayerPanelModel::setClientReady(bool ready) {
    clientReady_ = ready;
    if (client_) client_->setReady(ready);
    emit changed();
}

sdk::Status MultiplayerPanelModel::setLocalAlliance(sdk::Alliance alliance) {
    if (host_) {
        const auto st = host_->setHostAlliance(alliance);
        if (st) {
            selectedStartOptionId_.clear();
            lastSetupNotice_.clear();
        } else {
            lastSetupNotice_ = QString::fromStdString(st.error().message);
        }
        emit changed();
        return st;
    }
    if (client_) {
        client_->clearSetupNotice();
        const auto st = client_->requestLobbySetup(alliance, std::nullopt, false);
        if (st) {
            selectedStartOptionId_.clear();
            lastSetupNotice_.clear();
        } else {
            lastSetupNotice_ = QString::fromStdString(st.error().message);
        }
        emit changed();
        return st;
    }
    return sdk::makeError(sdk::ErrorCode::InvalidState, "No active multiplayer session");
}

sdk::Status MultiplayerPanelModel::setLocalStartPose(bool useDefault, const sdk::RobotStartPose& pose,
                                                     const QString& optionId) {
    if (host_) {
        const auto st = host_->setHostStartPose(useDefault ? std::nullopt : std::optional(pose));
        if (st) {
            selectedStartOptionId_ = useDefault ? QString() : optionId;
            lastSetupNotice_.clear();
        } else {
            lastSetupNotice_ = QString::fromStdString(st.error().message);
        }
        emit changed();
        return st;
    }
    if (client_) {
        client_->clearSetupNotice();
        const auto st =
            client_->requestLobbySetup(std::nullopt, useDefault ? std::nullopt : std::optional(pose), useDefault);
        if (st) {
            selectedStartOptionId_ = useDefault ? QString() : optionId;
            lastSetupNotice_.clear();
        } else {
            lastSetupNotice_ = QString::fromStdString(st.error().message);
        }
        emit changed();
        return st;
    }
    return sdk::makeError(sdk::ErrorCode::InvalidState, "No active multiplayer session");
}

std::vector<sdk::StartPosition> MultiplayerPanelModel::legalStartPresetsForGame(const QString& gamePluginId,
                                                                                const sdk::ChassisSpec& chassis) const {
    if (gamePluginId.isEmpty()) return {};
    if (const sdk::IGameModule* mod = services_.plugins().find(gamePluginId.toStdString())) {
        return mod->legalStartPresets(chassis);
    }
    return {};
}

sdk::Status MultiplayerPanelModel::validateStartPoseForGame(const QString& gamePluginId, sdk::Alliance alliance,
                                                            const sdk::RobotStartPose& pose,
                                                            const sdk::ChassisSpec& chassis) const {
    if (!gamePluginId.isEmpty()) {
        if (const sdk::IGameModule* mod = services_.plugins().find(gamePluginId.toStdString())) {
            return mod->validateStartPose(alliance, pose, chassis);
        }
    }
    return sdk::validateDefaultAllianceStartPose(alliance, pose, chassis, sdk::FieldFrame{});
}

std::vector<sdk::StartPosition> MultiplayerPanelModel::activeLegalStartPresets() const {
    if (host_) return host_->legalStartPresetsForHost();
    if (client_) return client_->legalStartPresets();
    return {};
}

sdk::Status MultiplayerPanelModel::validateActiveStartPose(sdk::Alliance alliance,
                                                           const sdk::RobotStartPose& pose) const {
    if (host_) return host_->validateStartPoseForHost(alliance, pose);
    if (client_) return client_->validateLocalStartPose(alliance, pose);
    return sdk::makeError(sdk::ErrorCode::InvalidState, "No active multiplayer session");
}

sdk::RobotStartPose MultiplayerPanelModel::localStartPose() const {
    if (host_) return host_->hostStartPose();
    if (client_) return client_->currentStartPose();
    return {};
}

QString MultiplayerPanelModel::setupNotice() const {
    if (client_) {
        const std::string n = client_->lastSetupNotice();
        if (!n.empty()) return QString::fromStdString(n);
    }
    return lastSetupNotice_;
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

double MultiplayerPanelModel::phaseRemainingS() const {
    if (const auto snap = latestSnapshot()) return snap->matchInfo().phaseRemainingS;
    return 0.0;
}

sdk::proto::AllianceStation MultiplayerPanelModel::localStation() const {
    if (host_) {
        for (const auto& r : host_->roster()) {
            if (r.peerId == sdk::net::kHostPeerId) return r.station;
        }
        return sdk::proto::AllianceStation::Red1;
    }
    if (client_) return client_->assignedStation();
    return sdk::proto::AllianceStation::Red1;
}

int MultiplayerPanelModel::redScore() const {
    if (const auto snap = latestSnapshot()) return snap->matchInfo().redScore;
    return 0;
}

int MultiplayerPanelModel::blueScore() const {
    if (const auto snap = latestSnapshot()) return snap->matchInfo().blueScore;
    return 0;
}

QString MultiplayerPanelModel::localRobotStatusText() const {
    if (!robotBridge_) return tr("Manual drive");
    return QString::fromStdString(robotBridge_->status().detail);
}

std::shared_ptr<const sdk::ISimSnapshot> MultiplayerPanelModel::latestSnapshot() const {
    if (host_) return host_->latestSnapshot();
    if (client_) return client_->latestSnapshot();
    return nullptr;
}

void MultiplayerPanelModel::setLocalJoysticks(const std::array<sdk::proto::JoystickState, 6>& joysticks) {
    if (host_) host_->setHostJoysticks(joysticks);
    if (client_) client_->setJoysticks(joysticks);
}

void MultiplayerPanelModel::pumpRuntime() {
    if (robotBridge_) {
        for (const sdk::SessionLogEntry& e : robotBridge_->takeLogs(250)) {
            runtimeHost_->emitLog(toHostLogLine(e));
        }
    }

    if (host_) {
        for (const sdk::SoundCue& cue : host_->takeSoundCues()) {
            runtimeHost_->emitSound(QString::fromStdString(cue.id));
        }
        HostStatus st;
        st.process = sdk::ProcessState::Running;
        st.link = host_->linkState() == net::LinkState::Ready ? sdk::LinkState::Connected : sdk::LinkState::Connecting;
        st.programStarted = true;
        st.simulating = true;
        st.detail = hostStatusText();
        runtimeHost_->setStatus(st);
        const auto snap = host_->latestSnapshot();
        if (snap && snap.get() != lastPublishedSnap_) {
            lastPublishedSnap_ = snap.get();
            runtimeHost_->emitSnapshot();
        }
    } else if (client_) {
        for (const sdk::SoundCue& cue : client_->takeSoundCues()) {
            runtimeHost_->emitSound(QString::fromStdString(cue.id));
        }
        const auto cstate = client_->sessionState();
        HostStatus st;
        st.process = sdk::ProcessState::Running;
        st.programStarted = true;
        st.simulating = true;
        if (cstate == host::ClientSessionState::Joined) {
            st.link = sdk::LinkState::Connected;
            st.detail = clientStatusText();
            if (!clientSceneBuilt_ || client_->gamePluginId() != activeGamePluginId_) {
                clientSceneBuilt_ = true;
                rebuildSceneFor(client_->gamePluginId(), activeLocalConfig_, client_->assignedStation());
            }
        } else if (cstate == host::ClientSessionState::Rejected || cstate == host::ClientSessionState::Disconnected) {
            st.link = sdk::LinkState::Disconnected;
            st.detail = clientStatusText();
        } else {
            st.link = sdk::LinkState::Connecting;
            st.detail = clientStatusText();
        }
        runtimeHost_->setStatus(st);
        const auto snap = client_->latestSnapshot();
        if (snap && snap.get() != lastPublishedSnap_) {
            lastPublishedSnap_ = snap.get();
            runtimeHost_->emitSnapshot();
        }
    }

    const bool curReady = allPlayersReady();
    const auto curPhase = matchPhase();
    const bool stateChanged = (curReady != lastAllReady_) || (curPhase != lastEmittedPhase_);
    if (stateChanged || ++uiEmitDivider_ >= 10) {  // immediate on ready/phase change, ~6 Hz steady-state refresh
        lastAllReady_ = curReady;
        lastEmittedPhase_ = curPhase;
        uiEmitDivider_ = 0;
        emit changed();
    }
}

}  // namespace wpiemu::app
