#include "host/multiplayer_host.h"

#include <algorithm>
#include <cmath>
#include <thread>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "wpiemu/core/config/json_codec.h"
#include "wpiemu/core/config/robot_config_codec.h"
#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/core/runtime/physics_wiring.h"
#include "wpiemu/sdk/config/remote_spec_limits.h"
#include "wpiemu/sdk/game/default_field.h"

namespace wpiemu::app::host {
namespace {

namespace wnet = wpiemu::net;
namespace proto = wpiemu::sdk::proto;
using sdk::Alliance;
using sdk::ErrorCode;
using sdk::IPhysicsWorld;
using sdk::PhysicsConfig;
using sdk::Result;
using sdk::RobotConfig;
using sdk::RobotId;
using sdk::SoundCue;
using sdk::Status;
using sdk::createDefaultField;
using sdk::makeError;
using sdk::okStatus;
using sdk::otherAlliance;
using namespace wpiemu::sdk::net;

MatchTimelineWire toWireTimeline(const core::match::MatchTimelineConfig& t) {
    return {static_cast<float>(t.countdownSeconds), static_cast<float>(t.autoSeconds),
            static_cast<float>(t.gapSeconds), static_cast<float>(t.teleopSeconds)};
}

// High-resolution ~1 ms sleeper so Windows default 15.6 ms timer quantization never throttles 200 Hz physics.
class LoopSleeper {
public:
    LoopSleeper() {
#if defined(_WIN32)
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
        constexpr DWORD kHighRes = 0x00000002;
#else
        constexpr DWORD kHighRes = CREATE_WAITABLE_TIMER_HIGH_RESOLUTION;
#endif
        timer_ = CreateWaitableTimerExW(nullptr, nullptr, kHighRes, TIMER_ALL_ACCESS);
#endif
    }
    ~LoopSleeper() {
#if defined(_WIN32)
        if (timer_ != nullptr) CloseHandle(timer_);
#endif
    }
    void sleepUs(std::int64_t us) {
        if (us <= 0) return;
#if defined(_WIN32)
        if (timer_ != nullptr) {
            LARGE_INTEGER due{};
            due.QuadPart = -us * 10;  // 100 ns units, negative = relative
            if (SetWaitableTimer(timer_, &due, 0, nullptr, nullptr, FALSE)) {
                WaitForSingleObject(timer_, INFINITE);
                return;
            }
        }
#endif
        std::this_thread::sleep_for(std::chrono::microseconds(us));
    }

private:
#if defined(_WIN32)
    HANDLE timer_ = nullptr;
#endif
};

}  // namespace

MultiplayerHost::MultiplayerHost(HostMatchRegistries reg, HostMatchOptions opts)
    : reg_(reg),
      opts_(std::move(opts)),
      wallClock_(opts_.wallClock != nullptr ? *opts_.wallClock : defaultWallClock_),
      uiState_(std::make_shared<HostUiState>()),
      spectatorsEnabled_(opts_.spectatorsEnabled) {}

MultiplayerHost::~MultiplayerHost() {
    stopLoop();
    if (link_) link_->close();
}

Result<std::unique_ptr<MultiplayerHost>> MultiplayerHost::create(const HostMatchRegistries& reg,
                                                                 HostMatchOptions opts) {
    if (reg.mechanisms == nullptr || reg.drivetrains == nullptr || reg.tireModels == nullptr)
        return makeError(ErrorCode::InvalidArgument, "MultiplayerHost requires core registries");
    std::unique_ptr<MultiplayerHost> h(new MultiplayerHost(reg, std::move(opts)));
    if (Status s = h->init(); !s) return s.error();
    return h;
}

std::string MultiplayerHost::encodeConfigJson(const RobotConfig& cfg) const {
    core::config::RobotConfigCodec codec;
    core::config::JsonValueCodec json;
    return json.dump(codec.toValue(sdk::stripConfigForRemoteProxy(cfg)), false);
}

Status MultiplayerHost::init() {
    if (opts_.secret) {
        secret_ = *opts_.secret;
    } else {
        auto s = wnet::InviteSecret::generate();
        if (!s) return s.error();
        secret_ = s.value();
    }

    // 1. Build shared MatchWorld with exact solo physics parity (buildChassisBody + PhysicsCouplingDriver).
    PhysicsConfig pcfg = opts_.hostRobotConfig.sim.physics;
    pcfg.workerCount = std::max(1, opts_.physicsWorkers);
    core::match::MatchWorldParts wparts;
    wparts.world = core::physics::createBox3dWorld(pcfg);
    wparts.mechanisms = reg_.mechanisms;
    wparts.drivetrains = reg_.drivetrains;
    wparts.tireModels = reg_.tireModels;
    wparts.plugins = reg_.plugins;
    wparts.gamePluginId = opts_.gamePluginId;
    wparts.fallbackField = [](IPhysicsWorld& w) { return createDefaultField(w); };
    wparts.sounds = &simSoundQueue_;
    wparts.chassisBuilder = core::runtime::physicsChassisBuilder();
    wparts.couplingFactory = []() { return std::make_unique<core::runtime::PhysicsCouplingDriver>(); };
    wparts.seed = opts_.seed;
    auto wres = core::match::MatchWorld::build(std::move(wparts));
    if (!wres) return wres.error();
    world_ = std::move(wres).value();
    world_->setCurrentNetTimeUs(hostNetTimeUs_);

    controller_ = std::make_unique<core::match::MatchController>(opts_.timeline, &simSoundQueue_);

    // 2. Spawn host player's own robot (isLocal = true, isProxy = false -> identical to solo!).
    core::match::RobotSpawnSpec hostSpec;
    hostSpec.displayName = opts_.hostDisplayName.empty() ? "Host" : opts_.hostDisplayName;
    hostSpec.station = opts_.hostStation;
    hostSpec.config = opts_.hostRobotConfig;
    if (opts_.hostStartPose &&
        world_->validateStartPose(proto::allianceOf(opts_.hostStation), *opts_.hostStartPose,
                                  opts_.hostRobotConfig.chassis)
            .ok()) {
        hostSpec.startPose = *opts_.hostStartPose;
    }
    hostSpec.isLocal = true;
    hostSpec.isProxy = false;
    hostConfigJson_ = encodeConfigJson(hostSpec.config);
    if (opts_.hostActuatorSource) {
        hostManualBrain_ = dynamic_cast<core::match::ManualBrain*>(opts_.hostActuatorSource.get());
        hostSpec.actuatorSource = std::move(opts_.hostActuatorSource);
    }
    auto rid = world_->addRobot(std::move(hostSpec));
    if (!rid) return rid.error();
    hostRobotId_ = rid.value();

    // Seed broadcaster tracking from initial live field entities so the first diff doesn't re-spawn them.
    std::vector<sdk::ReplicatedEntity> initialEntities;
    world_->exportEntities(initialEntities);
    broadcaster_.setEntityGroupDescs(world_->replicatedEntityGroups());
    (void)broadcaster_.buildFullLifecycle(hostNetTimeUs_, initialEntities, /*syncTracking=*/true);

    // 3. Open UDP socket & HostNetLink
    std::unique_ptr<wnet::IPacketSocket> sock = std::move(opts_.socket);
    if (!sock) {
        auto sres = wnet::openUdpSocket(opts_.bindIp, opts_.bindPort);
        if (!sres) return sres.error();
        sock = std::move(sres).value();
    }
    wnet::HostLinkConfig lcfg;
    lcfg.useRelay = opts_.useRelay;
    lcfg.relayHost = opts_.relayHost;
    lcfg.relayPort = opts_.relayPort;
    lcfg.bindIp = opts_.bindIp;
    lcfg.bindPort = opts_.bindPort;
    lcfg.secret = secret_;
    link_ = std::make_unique<wnet::HostNetLink>(std::move(lcfg), std::move(sock), wallClock_);
    if (Status s = link_->start(); !s) return s;

    snapshotSlot_.publish(world_->buildSnapshot(false, controller_->snapshotInfo(), hostRobotId_));
    refreshUiStateLocked();
    return okStatus();
}

void MultiplayerHost::startLoop() {
    if (loopThread_.joinable()) return;
    loopThread_.resetStop();
    loopThread_.start([this](sdk::StopToken stop) {
        LoopSleeper sleeper;
        const auto stepDur = std::chrono::microseconds(world_->clock().fixedStepUs());
        auto nextTick = std::chrono::steady_clock::now();
        while (!stop.stopRequested()) {
            const auto now = std::chrono::steady_clock::now();
            int steps = 0;
            while (now >= nextTick && steps < 4) {
                stepOnce(true);
                nextTick += stepDur;
                ++steps;
            }
            if (steps == 0) stepOnce(false);
            if (now - nextTick > std::chrono::milliseconds{50}) nextTick = now;

            const auto remUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                   nextTick - std::chrono::steady_clock::now())
                                   .count();
            sleeper.sleepUs(std::clamp<std::int64_t>(remUs, 300, 1200));
        }
    });
}

void MultiplayerHost::stopLoop() { loopThread_.stop(); }

std::shared_ptr<const HostUiState> MultiplayerHost::uiState() const {
    std::lock_guard lock(uiStateMutex_);
    return uiState_;
}

void MultiplayerHost::refreshUiStateLocked() {
    auto next = std::make_shared<HostUiState>();
    next->linkState = link_ ? link_->state() : wnet::LinkState::Closed;
    next->matchPhase = controller_ ? controller_->phase() : core::match::MatchPhase::Lobby;
    next->hostStation = opts_.hostStation;
    next->hostStartPose = world_ ? world_->startPoseOf(hostRobotId_) : sdk::RobotStartPose{};
    next->roomCode = secret_.format();
    next->inviteLink = link_ ? link_->inviteLink(opts_.advertiseHost).format() : std::string{};

    bool allReady = hostReady_;
    next->roster.push_back({kHostPeerId, hostRobotId_, opts_.hostDisplayName, ClientRole::EmulatorPlayer,
                            opts_.hostStation, hostReady_, true, 0.0});
    for (const auto& [pid, p] : peers_) {
        if (p.role != ClientRole::Spectator && p.connected && !p.ready) allReady = false;
        const auto st = link_ ? link_->peerStats(pid) : std::nullopt;
        next->roster.push_back({pid, p.robotId, p.displayName, p.role, p.station, p.ready, p.connected,
                                st ? st->rttMs : 0.0});
    }
    for (const PeerSlot& d : disconnectedSlots_) {
        next->roster.push_back({kInvalidPeerId, d.robotId, d.displayName, d.role, d.station, false, false, 0.0});
    }
    next->allPlayersReady = allReady;

    std::lock_guard lock(uiStateMutex_);
    uiState_ = std::move(next);
}

void MultiplayerHost::setHostReady(bool ready) {
    std::lock_guard lock(mutex_);
    hostReady_ = ready;
    broadcastRosterLocked();
    refreshUiStateLocked();
}

void MultiplayerHost::setSpectatorsEnabled(bool enabled) {
    std::lock_guard lock(mutex_);
    spectatorsEnabled_ = enabled;
    broadcastRosterLocked();
    refreshUiStateLocked();
}

bool MultiplayerHost::stationOccupied(proto::AllianceStation station, PeerId ignorePeer) const {
    if (ignorePeer != kHostPeerId && opts_.hostStation == station) return true;
    for (const auto& [pid, p] : peers_) {
        if (pid == ignorePeer || p.role == ClientRole::Spectator) continue;
        if (p.station == station) return true;
    }
    for (const PeerSlot& d : disconnectedSlots_) {
        if (d.role != ClientRole::Spectator && d.station == station) return true;
    }
    return false;
}

std::optional<proto::AllianceStation> MultiplayerHost::pickFreeStationOn(Alliance alliance, PeerId ignorePeer) const {
    for (int num = 1; num <= 3; ++num) {
        const auto st = proto::stationOf(alliance, num);
        if (!stationOccupied(st, ignorePeer)) return st;
    }
    return std::nullopt;
}

std::optional<proto::AllianceStation> MultiplayerHost::pickFreeStation(Alliance preferred) const {
    if (const auto st = pickFreeStationOn(preferred)) return st;
    return pickFreeStationOn(otherAlliance(preferred));
}

std::size_t MultiplayerHost::activeSpectatorCount() const {
    std::size_t n = 0;
    for (const auto& [pid, p] : peers_)
        if (p.role == ClientRole::Spectator) ++n;
    return n;
}

bool MultiplayerHost::assignStation(PeerId peerId, proto::AllianceStation station) {
    std::lock_guard lock(mutex_);
    if (controller_->active()) return false;
    if (stationOccupied(station, peerId)) return false;
    ++poseEpoch_;
    if (peerId == kHostPeerId) {
        opts_.hostStation = station;
        (void)world_->setRobotStation(hostRobotId_, station);
        link_->broadcastReliable(RobotSpecSyncMsg{hostRobotId_, opts_.hostStation, opts_.hostDisplayName,
                                                  hostConfigJson_, true, world_->startPoseOf(hostRobotId_)});
        link_->broadcastReliable(RobotTeleportMsg{hostRobotId_, poseEpoch_, world_->poseOf(hostRobotId_)});
        broadcastRosterLocked();
        refreshUiStateLocked();
        return true;
    }
    const auto it = peers_.find(peerId);
    if (it == peers_.end() || it->second.role == ClientRole::Spectator) return false;
    it->second.station = station;
    (void)world_->setRobotStation(it->second.robotId, station);
    if (it->second.ownerSource) it->second.ownerSource->setPoseEpoch(poseEpoch_);
    link_->broadcastReliable(RobotSpecSyncMsg{it->second.robotId, it->second.station, it->second.displayName,
                                              it->second.robotConfigJson, true,
                                              world_->startPoseOf(it->second.robotId)});
    link_->broadcastReliable(RobotTeleportMsg{it->second.robotId, poseEpoch_, world_->poseOf(it->second.robotId)});
    broadcastRosterLocked();
    refreshUiStateLocked();
    return true;
}

Status MultiplayerHost::setHostAlliance(Alliance alliance) {
    std::lock_guard lock(mutex_);
    if (controller_->active()) {
        return makeError(ErrorCode::InvalidState, "Cannot change alliance while a match is running");
    }
    if (proto::allianceOf(opts_.hostStation) == alliance) return okStatus();
    const auto nextStation = pickFreeStationOn(alliance, kHostPeerId);
    if (!nextStation) {
        return makeError(ErrorCode::InvalidState, "Requested alliance is full (3/3)");
    }
    ++poseEpoch_;
    opts_.hostStation = *nextStation;
    (void)world_->setRobotStation(hostRobotId_, opts_.hostStation);
    link_->broadcastReliable(RobotSpecSyncMsg{hostRobotId_, opts_.hostStation, opts_.hostDisplayName, hostConfigJson_,
                                              true, world_->startPoseOf(hostRobotId_)});
    link_->broadcastReliable(RobotTeleportMsg{hostRobotId_, poseEpoch_, world_->poseOf(hostRobotId_)});
    broadcastRosterLocked();
    snapshotSlot_.publish(world_->buildSnapshot(false, controller_->snapshotInfo(), hostRobotId_));
    refreshUiStateLocked();
    return okStatus();
}

Status MultiplayerHost::setHostStartPose(const std::optional<sdk::RobotStartPose>& pose) {
    std::lock_guard lock(mutex_);
    if (controller_->active()) {
        return makeError(ErrorCode::InvalidState, "Cannot change starting position while a match is running");
    }
    if (pose) {
        const auto* cfg = world_->configOf(hostRobotId_);
        const Status st = world_->validateStartPose(proto::allianceOf(opts_.hostStation), *pose,
                                                    cfg ? cfg->chassis : opts_.hostRobotConfig.chassis, hostRobotId_);
        if (!st) return st;
    }
    ++poseEpoch_;
    (void)world_->setRobotStartPose(hostRobotId_, pose);
    link_->broadcastReliable(RobotSpecSyncMsg{hostRobotId_, opts_.hostStation, opts_.hostDisplayName, hostConfigJson_,
                                              true, world_->startPoseOf(hostRobotId_)});
    link_->broadcastReliable(RobotTeleportMsg{hostRobotId_, poseEpoch_, world_->poseOf(hostRobotId_)});
    snapshotSlot_.publish(world_->buildSnapshot(false, controller_->snapshotInfo(), hostRobotId_));
    refreshUiStateLocked();
    return okStatus();
}

sdk::RobotStartPose MultiplayerHost::hostStartPose() const { return uiState()->hostStartPose; }

std::vector<sdk::StartPosition> MultiplayerHost::legalStartPresetsForHost() const {
    std::lock_guard lock(mutex_);
    const auto* cfg = world_->configOf(hostRobotId_);
    return world_->legalStartPresets(cfg ? cfg->chassis : opts_.hostRobotConfig.chassis);
}

Status MultiplayerHost::validateStartPoseForHost(Alliance alliance, const sdk::RobotStartPose& pose) const {
    std::lock_guard lock(mutex_);
    const auto* cfg = world_->configOf(hostRobotId_);
    return world_->validateStartPose(alliance, pose, cfg ? cfg->chassis : opts_.hostRobotConfig.chassis, hostRobotId_);
}

bool MultiplayerHost::kickPeer(PeerId peerId) {
    std::lock_guard lock(mutex_);
    if (peerId == kHostPeerId) return false;
    const auto it = peers_.find(peerId);
    if (it == peers_.end()) return false;
    const RobotId removedId = it->second.robotId;
    if (removedId.valid()) (void)world_->removeRobot(removedId);
    (void)link_->sendToPeer(peerId, JoinRejectMsg{JoinRejectReason::Kicked, "removed by host"});
    link_->disconnectPeer(peerId, "kicked");
    peers_.erase(it);
    if (removedId.valid()) link_->broadcastReliable(RobotRemovedMsg{removedId});
    broadcastRosterLocked();
    refreshUiStateLocked();
    return true;
}

bool MultiplayerHost::allPlayersReady() const { return uiState()->allPlayersReady; }

void MultiplayerHost::resetMatchWorldLocked() {
    ++poseEpoch_;
    lastBroadcastGameMsg_.clear();
    for (auto& [pid, p] : peers_) {
        if (p.ownerSource) p.ownerSource->setPoseEpoch(poseEpoch_);
    }
    world_->reset();
    if (localRobotHook_) {
        auto ds = controller_->dsForRobot(opts_.hostStation, true, world_->gameSpecificMessage().value_or(std::string{}));
        {
            std::lock_guard jlock(joystickMutex_);
            ds.joysticks = hostJoysticks_;
        }
        localRobotHook_(*world_, hostRobotId_, ds, RobotHookPhase::WorldReset);
    }
    std::vector<sdk::ReplicatedEntity> liveEntities;
    world_->exportEntities(liveEntities);
    const EntityLifecycleMsg full = broadcaster_.buildFullLifecycle(hostNetTimeUs_, liveEntities, /*syncTracking=*/true);
    link_->broadcastReliable(full);
}

bool MultiplayerHost::startMatch() {
    std::lock_guard lock(mutex_);
    if (controller_->active()) return false;
    if (!hostReady_) return false;
    for (const auto& [pid, p] : peers_)
        if (p.role != ClientRole::Spectator && p.connected && !p.ready) return false;

    resetMatchWorldLocked();
    controller_->startMatch(world_->clock().simTimeUs());
    broadcastMatchControlLocked(/*resetWorld=*/true);
    broadcastRosterLocked();
    refreshUiStateLocked();
    return true;
}

bool MultiplayerHost::startFreeMode(proto::RobotMode mode) {
    std::lock_guard lock(mutex_);
    if (controller_->active()) return false;
    bool didReset = false;
    if (controller_->phase() == core::match::MatchPhase::Ended) {
        resetMatchWorldLocked();
        didReset = true;
    }
    controller_->startFreeMode(mode, world_->clock().simTimeUs());
    broadcastMatchControlLocked(/*resetWorld=*/didReset);
    broadcastRosterLocked();
    refreshUiStateLocked();
    return true;
}

void MultiplayerHost::disableFreeMode() {
    std::lock_guard lock(mutex_);
    if (!core::match::isFreePlayPhase(controller_->phase())) return;
    controller_->disableFreeMode();
    broadcastMatchControlLocked(/*resetWorld=*/false);
    broadcastRosterLocked();
    refreshUiStateLocked();
}

void MultiplayerHost::abortMatch() {
    std::lock_guard lock(mutex_);
    controller_->abortMatch(world_->clock().simTimeUs());
    broadcastMatchControlLocked(/*resetWorld=*/false);
    broadcastRosterLocked();
    refreshUiStateLocked();
}

void MultiplayerHost::returnToLobby() {
    std::lock_guard lock(mutex_);
    controller_->returnToLobby();
    resetMatchWorldLocked();
    broadcastMatchControlLocked(/*resetWorld=*/true);
    broadcastRosterLocked();
    refreshUiStateLocked();
}

void MultiplayerHost::setHostJoysticks(const std::array<sdk::proto::JoystickState, 6>& joysticks) {
    {
        std::lock_guard lock(joystickMutex_);
        hostJoysticks_ = joysticks;
    }
    if (hostManualBrain_) hostManualBrain_->setExternalJoysticks(joysticks);
}

void MultiplayerHost::setLocalRobotHook(LocalRobotHook hook) {
    std::lock_guard lock(mutex_);
    localRobotHook_ = std::move(hook);
}

void MultiplayerHost::applyHostActuatorFrame(const sdk::proto::ActuatorFrame& frame) {
    std::lock_guard lock(mutex_);
    if (auto* hub = world_->hubOf(hostRobotId_)) hub->onActuatorFrame(frame);
}

bool MultiplayerHost::buildHostSensorFrame(sdk::proto::SensorFrame& out, bool fullFrame) {
    std::lock_guard lock(mutex_);
    return world_->buildSensorFrameFor(hostRobotId_, out, fullFrame);
}

sdk::proto::DsState MultiplayerHost::hostDriverStation() const {
    std::lock_guard lock(mutex_);
    const std::string gmsg = world_->gameSpecificMessage().value_or(std::string{});
    auto ds = controller_->dsForRobot(opts_.hostStation, true, gmsg);
    std::lock_guard jlock(joystickMutex_);
    ds.joysticks = hostJoysticks_;
    return ds;
}

std::vector<SoundCue> MultiplayerHost::takeSoundCues(std::size_t maxCues) {
    return uiSoundQueue_.take(maxCues);
}

void MultiplayerHost::syncFullEntitiesToPeerLocked(PeerId peerId) {
    std::vector<sdk::ReplicatedEntity> entities;
    world_->exportEntities(entities);
    if (!entities.empty()) {
        const EntityLifecycleMsg full = broadcaster_.buildFullLifecycle(hostNetTimeUs_, entities, /*syncTracking=*/false);
        (void)link_->sendToPeer(peerId, full);
    }
}

void MultiplayerHost::handleJoinRequest(PeerId peerId, const JoinRequestMsg& req) {
    auto reject = [&](JoinRejectReason reason, std::string detail) {
        (void)link_->sendToPeer(peerId, JoinRejectMsg{reason, std::move(detail)});
    };

    // 1. Exact version check (protocol v2, zero backwards-compat shims)
    if (req.protocolVersion != kMatchProtocolVersion || req.appVersion != opts_.appVersion) {
        reject(JoinRejectReason::VersionMismatch,
               "host requires protocol " + std::to_string(kMatchProtocolVersion) + " and version " + opts_.appVersion);
        return;
    }

    // 2. Check rejoin token for a previously disconnected player slot
    if (req.hasRejoinToken) {
        const auto dit = std::find_if(disconnectedSlots_.begin(), disconnectedSlots_.end(),
                                      [&](const PeerSlot& d) { return d.rejoinToken == req.rejoinToken; });
        if (dit != disconnectedSlots_.end()) {
            PeerSlot restored = std::move(*dit);
            disconnectedSlots_.erase(dit);
            restored.peerId = peerId;
            restored.connected = true;
            if (!req.displayName.empty()) restored.displayName = req.displayName;
            (void)world_->setRobotConnected(restored.robotId, true);
            if (restored.ownerSource) restored.ownerSource->setPoseEpoch(poseEpoch_);

            JoinAcceptMsg acc;
            acc.assignedPeerId = peerId;
            acc.assignedRobotId = restored.robotId;
            acc.assignedStation = restored.station;
            acc.role = restored.role;
            acc.rejoinToken = restored.rejoinToken;
            acc.gamePluginId = opts_.gamePluginId;
            acc.timeline = toWireTimeline(controller_->config());
            acc.broadcastKey = link_->broadcastKey();
            acc.hostSignPublicKey = link_->hostSignPublicKey();
            acc.hostNetTimeUs = hostNetTimeUs_;
            acc.poseEpoch = poseEpoch_;
            acc.entityGroups = world_->replicatedEntityGroups();
            (void)link_->sendToPeer(peerId, acc);

            const RobotId restoredId = restored.robotId;
            peers_.emplace(peerId, std::move(restored));
            syncAllRobotSpecsToPeerLocked(peerId);
            syncFullEntitiesToPeerLocked(peerId);
            (void)link_->sendToPeer(peerId, RobotTeleportMsg{restoredId, poseEpoch_, world_->poseOf(restoredId)});
            broadcastRosterLocked();
            broadcastMatchControlLocked(false);
            refreshUiStateLocked();
            return;
        }
    }

    // 3. Spectator join
    if (req.role == ClientRole::Spectator) {
        if (!spectatorsEnabled_) {
            reject(JoinRejectReason::SpectatorsDisabled, "spectators are disabled by the host");
            return;
        }
        if (activeSpectatorCount() >= kMaxSpectatorsPerRoom) {
            reject(JoinRejectReason::RoomFull, "spectator limit reached (max 6)");
            return;
        }
        PeerSlot slot;
        slot.peerId = peerId;
        slot.displayName = req.displayName.empty() ? ("Spectator " + std::to_string(peerId)) : req.displayName;
        slot.role = ClientRole::Spectator;
        slot.ready = true;
        slot.connected = true;
        (void)wnet::fillRandomBytes(slot.rejoinToken);

        JoinAcceptMsg acc;
        acc.assignedPeerId = peerId;
        acc.assignedRobotId = RobotId{};
        acc.assignedStation = proto::AllianceStation::Blue1;
        acc.role = ClientRole::Spectator;
        acc.rejoinToken = slot.rejoinToken;
        acc.gamePluginId = opts_.gamePluginId;
        acc.timeline = toWireTimeline(controller_->config());
        acc.broadcastKey = link_->broadcastKey();
        acc.hostSignPublicKey = link_->hostSignPublicKey();
        acc.hostNetTimeUs = hostNetTimeUs_;
        acc.poseEpoch = poseEpoch_;
        acc.entityGroups = world_->replicatedEntityGroups();
        (void)link_->sendToPeer(peerId, acc);

        peers_.emplace(peerId, std::move(slot));
        syncAllRobotSpecsToPeerLocked(peerId);
        syncFullEntitiesToPeerLocked(peerId);
        broadcastRosterLocked();
        broadcastMatchControlLocked(false);
        refreshUiStateLocked();
        return;
    }

    // 4. Player join (only while not mid-match, unless rejoining via token above)
    if (controller_->active()) {
        reject(JoinRejectReason::MatchInProgress, "match already in progress; join as spectator or wait for lobby");
        return;
    }

    const auto freeStation = pickFreeStation(req.preferredAlliance);
    if (!freeStation) {
        reject(JoinRejectReason::RoomFull, "all 6 robot stations (3v3) are occupied");
        return;
    }

    // 5. Decode, strip, and clamp client's robot.json against plausible FRC limits
    RobotConfig clientCfg = opts_.hostRobotConfig;
    if (!req.robotConfigJson.empty()) {
        core::config::JsonValueCodec json;
        core::config::RobotConfigCodec codec;
        auto parsed = json.parse(req.robotConfigJson);
        if (!parsed) {
            reject(JoinRejectReason::InvalidRobotSpec, "invalid robot.json: " + parsed.error().message);
            return;
        }
        auto decoded = codec.fromValue(parsed.value());
        if (!decoded) {
            reject(JoinRejectReason::InvalidRobotSpec, "invalid robot config: " + decoded.error().message);
            return;
        }
        clientCfg = std::move(decoded).value();
    }
    clientCfg = sdk::stripConfigForRemoteProxy(std::move(clientCfg));
    if (!sdk::validateRemoteRobotSpec(clientCfg).empty()) {
        reject(JoinRejectReason::InvalidRobotSpec, "robot spec failed plausible FRC bounds check");
        return;
    }

    // 6. All remote players (both EmulatorPlayer and SimplifiedPlayer) simulate their own robot
    // locally and stream OwnerRobotStateMsg -> host tracks a drivetrain-free proxy via OwnerStateSource!
    auto ownerSrc = std::make_unique<core::match::OwnerStateSource>();
    ownerSrc->setPoseEpoch(poseEpoch_);
    core::match::OwnerStateSource* ownerPtr = ownerSrc.get();

    core::match::RobotSpawnSpec spawn;
    spawn.displayName = req.displayName.empty() ? ("Player " + std::to_string(peerId)) : req.displayName;
    spawn.station = *freeStation;
    spawn.config = clientCfg;
    spawn.isLocal = false;
    spawn.isProxy = true;
    spawn.connected = true;
    spawn.actuatorSource = std::move(ownerSrc);

    std::string startPoseNotice;
    if (req.hasStartPose) {
        const Status st = world_->validateStartPose(proto::allianceOf(*freeStation), req.startPose, clientCfg.chassis);
        if (st.ok()) {
            spawn.startPose = req.startPose;
        } else {
            startPoseNotice = "Requested starting position adjusted to game default: " + st.error().message;
        }
    }

    auto ridRes = world_->addRobot(std::move(spawn));
    if (!ridRes) {
        reject(JoinRejectReason::InvalidRobotSpec, "could not build remote robot: " + ridRes.error().message);
        return;
    }

    PeerSlot slot;
    slot.peerId = peerId;
    slot.robotId = ridRes.value();
    slot.displayName = req.displayName.empty() ? ("Player " + std::to_string(peerId)) : req.displayName;
    slot.role = req.role;
    slot.station = *freeStation;
    slot.ready = false;
    slot.connected = true;
    slot.robotConfigJson = encodeConfigJson(clientCfg);
    slot.ownerSource = ownerPtr;
    (void)wnet::fillRandomBytes(slot.rejoinToken);

    JoinAcceptMsg acc;
    acc.assignedPeerId = peerId;
    acc.assignedRobotId = slot.robotId;
    acc.assignedStation = slot.station;
    acc.role = slot.role;
    acc.rejoinToken = slot.rejoinToken;
    acc.gamePluginId = opts_.gamePluginId;
    acc.timeline = toWireTimeline(controller_->config());
    acc.broadcastKey = link_->broadcastKey();
    acc.hostSignPublicKey = link_->hostSignPublicKey();
    acc.hostNetTimeUs = hostNetTimeUs_;
    acc.poseEpoch = poseEpoch_;
    acc.entityGroups = world_->replicatedEntityGroups();
    (void)link_->sendToPeer(peerId, acc);

    const sdk::RobotStartPose effectiveStart = world_->startPoseOf(slot.robotId);
    if (!startPoseNotice.empty()) {
        (void)link_->sendToPeer(peerId, LobbySetupResultMsg{false, slot.station, effectiveStart, startPoseNotice});
    }

    // Broadcast this new robot's compact spec to existing peers, and sync existing specs + field entities to new peer.
    const RobotSpecSyncMsg newSpec{slot.robotId, slot.station, slot.displayName, slot.robotConfigJson, true,
                                   effectiveStart};
    link_->broadcastReliable(newSpec);
    peers_.emplace(peerId, std::move(slot));
    syncAllRobotSpecsToPeerLocked(peerId);
    syncFullEntitiesToPeerLocked(peerId);
    broadcastRosterLocked();
    broadcastMatchControlLocked(false);
    refreshUiStateLocked();
}

void MultiplayerHost::handleClientLobbySetup(PeerId peerId, const ClientLobbySetupMsg& msg) {
    const auto it = peers_.find(peerId);
    if (it == peers_.end() || it->second.role == ClientRole::Spectator || !it->second.robotId.valid()) return;
    PeerSlot& slot = it->second;
    const sdk::RobotStartPose currentStart = world_->startPoseOf(slot.robotId);

    auto sendResult = [&](bool accepted, proto::AllianceStation station, const sdk::RobotStartPose& pose,
                          std::string detail) {
        (void)link_->sendToPeer(peerId, LobbySetupResultMsg{accepted, station, pose, std::move(detail)});
    };

    if (controller_->active()) {
        sendResult(false, slot.station, currentStart, "Cannot change alliance or starting position during a match");
        return;
    }

    proto::AllianceStation targetStation = slot.station;
    if (msg.changeAlliance && msg.preferredAlliance != proto::allianceOf(slot.station)) {
        const auto nextStation = pickFreeStationOn(msg.preferredAlliance, peerId);
        if (!nextStation) {
            sendResult(false, slot.station, currentStart, "Requested alliance is full (3/3)");
            return;
        }
        targetStation = *nextStation;
    }

    const Alliance targetAlliance = proto::allianceOf(targetStation);
    const auto* cfg = world_->configOf(slot.robotId);
    if (msg.hasStartPose) {
        if (!cfg) {
            sendResult(false, slot.station, currentStart, "Robot configuration unavailable");
            return;
        }
        const Status st = world_->validateStartPose(targetAlliance, msg.startPose, cfg->chassis, slot.robotId);
        if (!st) {
            sendResult(false, slot.station, currentStart, st.error().message);
            return;
        }
    }

    ++poseEpoch_;
    if (targetStation != slot.station) {
        slot.station = targetStation;
        (void)world_->setRobotStation(slot.robotId, slot.station);
    }
    if (msg.hasStartPose) {
        (void)world_->setRobotStartPose(slot.robotId, msg.startPose);
    } else if (!msg.changeAlliance) {
        (void)world_->setRobotStartPose(slot.robotId, std::nullopt);
    }
    if (slot.ownerSource) slot.ownerSource->setPoseEpoch(poseEpoch_);

    const sdk::RobotStartPose finalStart = world_->startPoseOf(slot.robotId);
    link_->broadcastReliable(RobotSpecSyncMsg{slot.robotId, slot.station, slot.displayName, slot.robotConfigJson, true,
                                              finalStart});
    link_->broadcastReliable(RobotTeleportMsg{slot.robotId, poseEpoch_, world_->poseOf(slot.robotId)});
    broadcastRosterLocked();
    sendResult(true, slot.station, finalStart, {});
    refreshUiStateLocked();
}

void MultiplayerHost::handleDisconnect(PeerId peerId) {
    const auto it = peers_.find(peerId);
    if (it == peers_.end()) return;
    PeerSlot slot = std::move(it->second);
    peers_.erase(it);

    if (slot.role == ClientRole::Spectator) {
        broadcastRosterLocked();
        refreshUiStateLocked();
        return;
    }

    if (controller_->active()) {
        // Mid-match disconnect: robot stays in the world disabled, match continues, player may rejoin with rejoinToken!
        slot.connected = false;
        slot.ready = false;
        slot.peerId = kInvalidPeerId;
        (void)world_->setRobotConnected(slot.robotId, false);
        disconnectedSlots_.push_back(std::move(slot));
    } else {
        // In lobby: free the slot cleanly and notify all connected clients to remove the robot!
        if (slot.robotId.valid()) {
            (void)world_->removeRobot(slot.robotId);
            link_->broadcastReliable(RobotRemovedMsg{slot.robotId});
        }
    }
    broadcastRosterLocked();
    refreshUiStateLocked();
}

void MultiplayerHost::handleNetEvent(const wnet::HostInboundEvent& ev) {
    switch (ev.kind) {
        case wnet::HostInboundEvent::Kind::PeerConnected:
            break;
        case wnet::HostInboundEvent::Kind::PeerDisconnected:
            handleDisconnect(ev.peerId);
            break;
        case wnet::HostInboundEvent::Kind::Message: {
            if (const auto* jr = std::get_if<JoinRequestMsg>(&ev.message)) {
                handleJoinRequest(ev.peerId, *jr);
            } else if (const auto* rs = std::get_if<ReadyStateMsg>(&ev.message)) {
                if (auto it = peers_.find(ev.peerId); it != peers_.end()) {
                    it->second.ready = rs->ready;
                    broadcastRosterLocked();
                    refreshUiStateLocked();
                }
            } else if (const auto* setup = std::get_if<ClientLobbySetupMsg>(&ev.message)) {
                handleClientLobbySetup(ev.peerId, *setup);
            } else if (const auto* ping = std::get_if<ClockPingMsg>(&ev.message)) {
                const auto hostWallUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                            wallClock_.now().time_since_epoch())
                                            .count();
                ClockPongMsg pong{ping->seq, ping->clientWallUs, hostWallUs, hostNetTimeUs_};
                (void)link_->sendToPeer(ev.peerId, pong);
            } else if (const auto* owner = std::get_if<OwnerRobotStateMsg>(&ev.message)) {
                if (auto it = peers_.find(ev.peerId); it != peers_.end() && it->second.ownerSource != nullptr) {
                    core::match::OwnerStateSource::Frame f;
                    f.sequence = owner->sequence;
                    f.poseEpoch = owner->poseEpoch;
                    f.clientNetTimeUs = owner->clientNetTimeUs;
                    f.pose = owner->pose;
                    f.linearVelocity = owner->linearVelocity;
                    f.angularVelocity = owner->angularVelocity;
                    f.wheelSteerRad = owner->wheelSteerRad;
                    f.wheelSpinRad = owner->wheelSpinRad;
                    f.mechanismStates.reserve(owner->mechanisms.size());
                    for (const auto& ms : owner->mechanisms) {
                        f.mechanismStates.push_back({ms.mechanismId, ms.position, ms.velocity, ms.voltageV});
                    }
                    (void)it->second.ownerSource->pushFrame(std::move(f), hostNetTimeUs_);
                }
            }
            break;
        }
    }
}

void MultiplayerHost::syncAllRobotSpecsToPeerLocked(PeerId peerId) {
    (void)link_->sendToPeer(peerId, RobotSpecSyncMsg{hostRobotId_, opts_.hostStation, opts_.hostDisplayName,
                                                     hostConfigJson_, true, world_->startPoseOf(hostRobotId_)});
    for (const auto& [pid, p] : peers_) {
        if (p.role != ClientRole::Spectator && p.robotId.valid()) {
            (void)link_->sendToPeer(peerId, RobotSpecSyncMsg{p.robotId, p.station, p.displayName, p.robotConfigJson,
                                                             true, world_->startPoseOf(p.robotId)});
        }
    }
    for (const PeerSlot& d : disconnectedSlots_) {
        if (d.role != ClientRole::Spectator && d.robotId.valid()) {
            (void)link_->sendToPeer(peerId, RobotSpecSyncMsg{d.robotId, d.station, d.displayName, d.robotConfigJson,
                                                             true, world_->startPoseOf(d.robotId)});
        }
    }
}

void MultiplayerHost::broadcastRosterLocked() {
    RosterUpdateMsg msg;
    msg.hostPeerId = kHostPeerId;
    msg.spectatorsEnabled = spectatorsEnabled_;
    msg.matchPhase = static_cast<std::uint8_t>(controller_->phase());
    msg.entries.push_back({kHostPeerId, hostRobotId_, opts_.hostDisplayName, ClientRole::EmulatorPlayer,
                           opts_.hostStation, hostReady_, true});
    for (const auto& [pid, p] : peers_) {
        msg.entries.push_back({pid, p.robotId, p.displayName, p.role, p.station, p.ready, p.connected});
    }
    for (const PeerSlot& d : disconnectedSlots_) {
        msg.entries.push_back({kInvalidPeerId, d.robotId, d.displayName, d.role, d.station, false, false});
    }
    link_->broadcastReliable(msg);
}

void MultiplayerHost::broadcastMatchControlLocked(bool resetWorld) {
    MatchControlMsg msg;
    const auto phase = controller_->phase();
    msg.matchPhase = static_cast<std::uint8_t>(phase);
    msg.hostNetTimeUs = hostNetTimeUs_;
    msg.matchSimTimeUs = world_->clock().simTimeUs();
    msg.poseEpoch = poseEpoch_;
    msg.resetWorld = resetWorld;
    // Schedule upcoming timed enable transitions on the shared monotonic clock so every peer
    // enables at the exact same instant (eliminating host head-start on Auto & Teleop!).
    if (phase == core::match::MatchPhase::Countdown) {
        msg.scheduledTransitionNetTimeUs = hostNetTimeUs_ + sdk::secondsToUs(controller_->phaseRemainingS());
        msg.scheduledNextPhase = static_cast<std::uint8_t>(core::match::MatchPhase::Auto);
    } else if (phase == core::match::MatchPhase::Gap) {
        msg.scheduledTransitionNetTimeUs = hostNetTimeUs_ + sdk::secondsToUs(controller_->phaseRemainingS());
        msg.scheduledNextPhase = static_cast<std::uint8_t>(core::match::MatchPhase::Teleop);
    }
    msg.timeline = toWireTimeline(controller_->config());
    msg.gameSpecificMessage = world_->gameSpecificMessage().value_or(std::string{});
    lastBroadcastGameMsg_ = msg.gameSpecificMessage;
    if (world_->gameState()) {
        const auto [red, blue] = world_->gameState()->allianceScores();
        msg.redScore = red;
        msg.blueScore = blue;
    }
    link_->broadcastReliable(msg);
}

void MultiplayerHost::publishWorldBroadcastLocked(bool sendHud) {
    const std::uint32_t seq = ++snapshotSeq_;
    int red = 0;
    int blue = 0;
    if (world_->gameState()) {
        const auto [r, b] = world_->gameState()->allianceScores();
        red = r;
        blue = b;
    }

    // Build ONE snapshot to serve both the broadcast wire frame AND the host's local UI (no double build!).
    auto snap = world_->buildSnapshot(false, controller_->snapshotInfo(red, blue), hostRobotId_);

    WorldCoreSnapshotMsg coreMsg;
    coreMsg.snapshotSeq = seq;
    coreMsg.hostNetTimeUs = hostNetTimeUs_;
    coreMsg.matchSimTimeUs = world_->clock().simTimeUs();
    coreMsg.matchPhase = static_cast<std::uint8_t>(controller_->phase());
    coreMsg.phaseRemainingMs = static_cast<std::uint32_t>(std::max(0.0, controller_->phaseRemainingS() * 1000.0));
    coreMsg.poseEpoch = poseEpoch_;
    coreMsg.gameSpecificMessage = world_->gameSpecificMessage().value_or(std::string{});
    coreMsg.redScore = red;
    coreMsg.blueScore = blue;

    for (const sdk::RobotSnapshot& r : snap->robots()) {
        RobotStateWire rw;
        rw.robotId = r.id;
        rw.station = r.station;
        rw.connected = r.connected;
        rw.enabled = r.enabled;
        rw.pose = r.chassis.pose;
        rw.linearVelocity = r.chassis.linearVelocity;
        rw.angularVelocity = r.chassis.angularVelocity;
        if (world_->gameState()) {
            rw.heldGamePieces = world_->gameState()->robotHeldPieceCount(r.id);
        }
        for (const sdk::WheelSample& ws : r.wheels) {
            if (rw.wheelSteerRad.size() >= kMaxWheelsPerRobot) break;
            rw.wheelSteerRad.push_back(static_cast<float>(ws.steerAngleRad));
            rw.wheelSpinRad.push_back(static_cast<float>(ws.spinAngleRad));
        }
        for (const sdk::MechanismState& ms : r.mechanisms) {
            if (rw.mechanismPositions.size() >= kMaxMechanismsPerRobot) break;
            double pos = 0.0;
            for (const sdk::NamedValue& nv : ms.values) {
                if (nv.name == sdk::value_name::kPosition) {
                    pos = nv.value;
                    break;
                }
            }
            rw.mechanismPositions.push_back(static_cast<float>(pos));
        }
        coreMsg.robots.push_back(std::move(rw));
    }

    (void)link_->broadcastSnapshot(coreMsg);

    std::vector<sdk::ReplicatedEntity> entities;
    world_->exportEntities(entities);
    const auto batch = broadcaster_.buildEntityUpdates(seq, hostNetTimeUs_, entities);
    if (batch.lifecycle) {
        link_->broadcastReliable(*batch.lifecycle);
    }
    for (const WorldEntityChunkMsg& ch : batch.chunks) {
        (void)link_->broadcastSnapshot(ch);
    }

    if (sendHud) {
        WorldHudUpdateMsg hudMsg;
        hudMsg.hostNetTimeUs = hostNetTimeUs_;
        hudMsg.liveEntityCount = static_cast<std::uint16_t>(std::min<std::size_t>(entities.size(), 65535u));
        std::size_t approxBytes = 16;  // header + tag + count
        constexpr std::size_t kHudPayloadCapBytes = 1020;  // safely under relay 1172 B cap after AEAD overhead
        for (const sdk::HudValue& hv : snap->hud()) {
            if (hudMsg.entries.size() >= kMaxHudEntries) break;
            if (world_->gameState() && world_->gameState()->isRobotLocalHudKey(hv.key)) continue;
            if (hv.key.size() > 64) continue;
            if (hv.value.isNumber()) {
                const std::size_t entryBytes = 2 + hv.key.size() + 1 + 8;
                if (approxBytes + entryBytes > kHudPayloadCapBytes) continue;
                hudMsg.entries.push_back(HudEntryWire::number(hv.key, hv.value.asDouble(0.0)));
                approxBytes += entryBytes;
            } else if (hv.value.isBool()) {
                const std::size_t entryBytes = 2 + hv.key.size() + 1 + 1;
                if (approxBytes + entryBytes > kHudPayloadCapBytes) continue;
                hudMsg.entries.push_back(HudEntryWire::boolean(hv.key, hv.value.asBool(false)));
                approxBytes += entryBytes;
            } else if (hv.value.isString()) {
                std::string sv = hv.value.asString();
                if (sv.size() > 64) sv.resize(64);
                const std::size_t entryBytes = 2 + hv.key.size() + 1 + 2 + sv.size();
                if (approxBytes + entryBytes > kHudPayloadCapBytes) continue;
                hudMsg.entries.push_back(HudEntryWire::string(hv.key, std::move(sv)));
                approxBytes += entryBytes;
            }
        }
        (void)link_->broadcastSnapshot(hudMsg);
    }

    snapshotSlot_.publish(std::move(snap));
    ticksSinceUiSnapshot_ = 0;
}

void MultiplayerHost::stepOnce(bool advanceSim) {
    std::lock_guard lock(mutex_);
    std::vector<wnet::HostInboundEvent> events;
    link_->poll(events);
    for (const auto& ev : events) handleNetEvent(ev);

    const std::string gmsg = world_->gameSpecificMessage().value_or(std::string{});
    auto hostDs = controller_->dsForRobot(opts_.hostStation, true, gmsg);
    {
        std::lock_guard jlock(joystickMutex_);
        hostDs.joysticks = hostJoysticks_;
    }

    if (localRobotHook_) localRobotHook_(*world_, hostRobotId_, hostDs, RobotHookPhase::PreTick);

    if (!advanceSim) return;

    const auto prevPhase = controller_->phase();
    const sdk::SimTimeUs stepUs = world_->clock().fixedStepUs();
    world_->setCurrentNetTimeUs(hostNetTimeUs_);

    // Apply per-robot DS state (host + all remote peers + disconnected robots forced disabled)
    (void)world_->setRobotDriverStation(hostRobotId_, hostDs);
    for (const auto& [pid, p] : peers_) {
        if (p.role != ClientRole::Spectator && p.robotId.valid()) {
            (void)world_->setRobotDriverStation(p.robotId, controller_->dsForRobot(p.station, p.connected, gmsg));
        }
    }
    for (const PeerSlot& d : disconnectedSlots_) {
        if (d.robotId.valid()) {
            (void)world_->setRobotDriverStation(d.robotId, controller_->dsForRobot(d.station, false, gmsg));
        }
    }

    world_->tick();
    hostNetTimeUs_ += stepUs;
    controller_->step(stepUs, world_->clock().simTimeUs());

    // If any robot triggered out-of-bounds / NaN safety recovery, issue a reliable RobotTeleportMsg.
    const auto recovered = world_->takeSafetyRecoveredRobots();
    if (!recovered.empty()) {
        ++poseEpoch_;
        for (RobotId rid : recovered) {
            for (auto& [pid, p] : peers_) {
                if (p.robotId == rid && p.ownerSource) p.ownerSource->setPoseEpoch(poseEpoch_);
            }
            link_->broadcastReliable(RobotTeleportMsg{rid, poseEpoch_, world_->poseOf(rid)});
        }
    }

    if (localRobotHook_) {
        auto postDs = controller_->dsForRobot(opts_.hostStation, true,
                                              world_->gameSpecificMessage().value_or(std::string{}));
        {
            std::lock_guard jlock(joystickMutex_);
            postDs.joysticks = hostJoysticks_;
        }
        localRobotHook_(*world_, hostRobotId_, postDs, RobotHookPhase::PostTick);
    }

    bool forceHudBroadcast = false;
    const std::string postGameMsg = world_->gameSpecificMessage().value_or(std::string{});
    const bool phaseChanged = (controller_->phase() != prevPhase);
    const bool gameMsgChanged = (postGameMsg != lastBroadcastGameMsg_);
    if (phaseChanged || gameMsgChanged) {
        broadcastMatchControlLocked(/*resetWorld=*/false);
        if (phaseChanged) broadcastRosterLocked();
        forceHudBroadcast = true;
    }

    // Forward each newly triggered sound cue ONCE to remote peers and ONCE to host UI playback.
    const auto cues = simSoundQueue_.take(16);
    for (const SoundCue& c : cues) {
        link_->broadcastReliable(SoundCueEventMsg{c.id, hostNetTimeUs_});
        uiSoundQueue_.post(c);
    }

    ++ticksSinceBroadcast_;
    ++ticksSinceHud_;
    ++ticksSinceUiSnapshot_;
    if (forceHudBroadcast || ticksSinceBroadcast_ >= 4) {  // 50 Hz network broadcast + immediate on phase/FMS change
        ticksSinceBroadcast_ = 0;
        const bool sendHud = forceHudBroadcast || (ticksSinceHud_ >= 20);  // 10 Hz HUD update
        if (sendHud) ticksSinceHud_ = 0;
        publishWorldBroadcastLocked(sendHud);
        refreshUiStateLocked();
    } else if (ticksSinceUiSnapshot_ >= 2) {  // 100 Hz local UI snapshot (+ smooth 144 Hz frame interpolation)
        ticksSinceUiSnapshot_ = 0;
        int red = 0;
        int blue = 0;
        if (world_->gameState()) {
            const auto [r, b] = world_->gameState()->allianceScores();
            red = r;
            blue = b;
        }
        snapshotSlot_.publish(world_->buildSnapshot(false, controller_->snapshotInfo(red, blue), hostRobotId_));
    }
}

}  // namespace wpiemu::app::host
