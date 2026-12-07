#include "host/multiplayer_client.h"

#include <algorithm>
#include <cmath>
#include <thread>
#include <unordered_set>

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
using sdk::EntityGroupSample;
using sdk::HudValue;
using sdk::IPhysicsWorld;
using sdk::MatchSnapshotInfo;
using sdk::PhysicsConfig;
using sdk::Pose3;
using sdk::Quat;
using sdk::ReplicatedEntity;
using sdk::ReplicatedEntityGroupDesc;
using sdk::Result;
using sdk::RobotConfig;
using sdk::RobotId;
using sdk::RobotSnapshot;
using sdk::SimSnapshotData;
using sdk::SimTimeUs;
using sdk::SnapshotBuilder;
using sdk::SoundCue;
using sdk::Status;
using sdk::createDefaultField;
using sdk::kDefaultStepUs;
using namespace wpiemu::sdk::net;

std::string encodeCompactRobotJson(const RobotConfig& cfg) {
    core::config::RobotConfigCodec codec;
    core::config::JsonValueCodec json;
    return json.dump(codec.toValue(sdk::stripConfigForRemoteProxy(cfg)), false);
}

RobotConfig makeFallbackProxyConfig() {
    RobotConfig cfg;
    cfg.name = "Remote Robot";
    cfg.chassis.massKg = 52.f;
    cfg.chassis.sizeM = {0.75f, 0.75f, 0.22f};
    cfg.chassis.groundClearanceM = 0.04f;
    cfg.chassis.comHeightM = 0.18f;
    return cfg;
}

float smoothstep(float edge0, float edge1, float x) {
    const float t = std::clamp((x - edge0) / std::max(1e-4f, edge1 - edge0), 0.f, 1.f);
    return t * t * (3.f - 2.f * t);
}

Quat nlerpQuat(const Quat& a, const Quat& b, float t) {
    Quat target = b;
    if (a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0.f) {
        target = {-b.x, -b.y, -b.z, -b.w};
    }
    return Quat{a.x + (target.x - a.x) * t, a.y + (target.y - a.y) * t,
                a.z + (target.z - a.z) * t, a.w + (target.w - a.w) * t}
        .normalized();
}

class ClientLoopSleeper {
public:
    ClientLoopSleeper() {
#if defined(_WIN32)
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
        constexpr DWORD kHighRes = 0x00000002;
#else
        constexpr DWORD kHighRes = CREATE_WAITABLE_TIMER_HIGH_RESOLUTION;
#endif
        timer_ = CreateWaitableTimerExW(nullptr, nullptr, kHighRes, TIMER_ALL_ACCESS);
#endif
    }
    ~ClientLoopSleeper() {
#if defined(_WIN32)
        if (timer_ != nullptr) CloseHandle(timer_);
#endif
    }
    void sleepUs(std::int64_t us) {
        if (us <= 0) return;
#if defined(_WIN32)
        if (timer_ != nullptr) {
            LARGE_INTEGER due{};
            due.QuadPart = -us * 10;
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

MultiplayerClient::MultiplayerClient(HostMatchRegistries reg, ClientMatchOptions opts)
    : reg_(reg),
      opts_(std::move(opts)),
      wallClock_(opts_.wallClock != nullptr ? *opts_.wallClock : defaultWallClock_),
      uiState_(std::make_shared<ClientUiState>()) {}

MultiplayerClient::~MultiplayerClient() {
    stopLoop();
    if (link_) link_->close();
}

Result<std::unique_ptr<MultiplayerClient>> MultiplayerClient::create(const HostMatchRegistries& reg,
                                                                     ClientMatchOptions opts) {
    std::unique_ptr<MultiplayerClient> c(new MultiplayerClient(reg, std::move(opts)));
    if (Status s = c->init(); !s) return s.error();
    return c;
}

Status MultiplayerClient::init() {
    std::unique_ptr<wnet::IPacketSocket> sock = std::move(opts_.socket);
    if (!sock) {
        auto sres = wnet::openUdpSocket("0.0.0.0", 0);
        if (!sres) return sres.error();
        sock = std::move(sres).value();
    }
    wnet::ClientLinkConfig lcfg;
    lcfg.invite = opts_.invite;
    link_ = std::make_unique<wnet::ClientNetLink>(std::move(lcfg), std::move(sock), wallClock_);
    lastPingAt_ = wallClock_.now() - std::chrono::seconds{5};
    if (Status s = link_->start(); !s) return s;
    refreshUiStateLocked();
    return sdk::okStatus();
}

void MultiplayerClient::startLoop() {
    if (loopThread_.joinable()) return;
    loopThread_.resetStop();
    loopThread_.start([this](sdk::StopToken stop) {
        ClientLoopSleeper sleeper;
        const auto stepDur = std::chrono::microseconds(kDefaultStepUs);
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

void MultiplayerClient::stopLoop() { loopThread_.stop(); }

std::shared_ptr<const ClientUiState> MultiplayerClient::uiState() const {
    std::lock_guard lock(uiStateMutex_);
    return uiState_;
}

void MultiplayerClient::refreshUiStateLocked() {
    auto next = std::make_shared<ClientUiState>();
    next->sessionState = state_;
    next->statusDetail = statusDetail_;
    next->assignedRobotId = assignedRobotId_;
    next->assignedStation = assignedStation_;
    next->rejoinToken = rejoinToken_;
    next->gamePluginId = gamePluginId_;
    next->matchPhase = matchPhase_;
    next->rttMs = clockSync_.rttSampleCount() > 0 ? clockSync_.rttMs() : (link_ ? link_->stats().rttMs : 0.0);
    next->currentStartPose =
        (replica_ && assignedRobotId_.valid()) ? replica_->startPoseOf(assignedRobotId_) : currentStartPose_;
    next->lastSetupNotice = lastSetupNotice_;
    next->roster = roster_;

    std::lock_guard lock(uiStateMutex_);
    uiState_ = std::move(next);
}

void MultiplayerClient::setReady(bool ready) {
    std::lock_guard lock(mutex_);
    desiredReady_ = ready;
    if (state_ == ClientSessionState::Joined) (void)link_->sendToHost(ReadyStateMsg{ready});
}

void MultiplayerClient::setJoysticks(const std::array<proto::JoystickState, 6>& joysticks) {
    {
        std::lock_guard lock(joystickMutex_);
        localJoysticks_ = joysticks;
    }
    if (ownManualBrain_) ownManualBrain_->setExternalJoysticks(joysticks);
}

void MultiplayerClient::setInputMap(core::match::ManualInputMap map) {
    std::lock_guard lock(mutex_);
    opts_.inputMap = std::move(map);
    if (ownManualBrain_) ownManualBrain_->setInputMap(opts_.inputMap);
}

Status MultiplayerClient::requestLobbySetup(std::optional<sdk::Alliance> alliance,
                                            std::optional<sdk::RobotStartPose> startPose,
                                            bool resetStartPose) {
    std::lock_guard lock(mutex_);
    if (state_ != ClientSessionState::Joined) {
        return sdk::makeError(sdk::ErrorCode::InvalidState, "Not joined to a match");
    }
    if (opts_.role == ClientRole::Spectator) {
        return sdk::makeError(sdk::ErrorCode::InvalidState, "Spectators do not have a robot");
    }
    if (matchPhase_ != core::match::MatchPhase::Lobby) {
        return sdk::makeError(sdk::ErrorCode::InvalidState,
                              "Alliance and starting position can only be changed in the lobby");
    }
    ClientLobbySetupMsg msg;
    msg.changeAlliance = alliance.has_value();
    msg.preferredAlliance = alliance.value_or(proto::allianceOf(assignedStation_));
    msg.hasStartPose = startPose.has_value() && !resetStartPose;
    if (msg.hasStartPose) msg.startPose = *startPose;
    if (msg.hasStartPose && replica_) {
        const Status localCheck = replica_->validateStartPose(
            msg.preferredAlliance, msg.startPose, opts_.robotConfig.chassis, assignedRobotId_);
        if (!localCheck) return localCheck;
    }
    return link_->sendToHost(msg);
}

std::vector<sdk::StartPosition> MultiplayerClient::legalStartPresets() const {
    std::lock_guard lock(mutex_);
    if (replica_) return replica_->legalStartPresets(opts_.robotConfig.chassis);
    if (reg_.plugins != nullptr && !gamePluginId_.empty()) {
        if (const sdk::IGameModule* mod = reg_.plugins->find(gamePluginId_)) {
            return mod->legalStartPresets(opts_.robotConfig.chassis);
        }
    }
    return {};
}

Status MultiplayerClient::validateLocalStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose) const {
    std::lock_guard lock(mutex_);
    if (replica_) return replica_->validateStartPose(alliance, pose, opts_.robotConfig.chassis, assignedRobotId_);
    if (reg_.plugins != nullptr && !gamePluginId_.empty()) {
        if (const sdk::IGameModule* mod = reg_.plugins->find(gamePluginId_)) {
            return mod->validateStartPose(alliance, pose, opts_.robotConfig.chassis);
        }
    }
    return sdk::validateDefaultAllianceStartPose(alliance, pose, opts_.robotConfig.chassis, sdk::FieldFrame{});
}

void MultiplayerClient::clearSetupNotice() {
    std::lock_guard lock(mutex_);
    lastSetupNotice_.clear();
    refreshUiStateLocked();
}

void MultiplayerClient::setLocalRobotHook(LocalRobotHook hook) {
    std::lock_guard lock(mutex_);
    localRobotHook_ = std::move(hook);
}

void MultiplayerClient::applyLocalActuatorFrame(const proto::ActuatorFrame& frame) {
    std::lock_guard lock(mutex_);
    if (replica_ && assignedRobotId_.valid()) {
        if (auto* hub = replica_->hubOf(assignedRobotId_)) hub->onActuatorFrame(frame);
    }
}

bool MultiplayerClient::buildLocalSensorFrame(proto::SensorFrame& out, bool fullFrame) {
    std::lock_guard lock(mutex_);
    if (!replica_ || !assignedRobotId_.valid()) return false;
    return replica_->buildSensorFrameFor(assignedRobotId_, out, fullFrame);
}

proto::DsState MultiplayerClient::effectiveDriverStationLocked() const {
    proto::DsState ds;
    ds.dsAttached = (state_ == ClientSessionState::Joined);
    ds.fmsAttached = !core::match::isFreePlayPhase(matchPhase_) && (matchPhase_ != core::match::MatchPhase::Lobby);
    ds.station = assignedStation_;
    ds.gameSpecificMessage = gameSpecificMessage_;
    {
        std::lock_guard jlock(joystickMutex_);
        ds.joysticks = localJoysticks_;
    }
    if (matchPhase_ == core::match::MatchPhase::Auto) {
        ds.enabled = true;
        ds.mode = proto::RobotMode::Autonomous;
        ds.matchTimeS = phaseRemainingS_;
    } else if (matchPhase_ == core::match::MatchPhase::Gap) {
        ds.enabled = false;
        ds.mode = proto::RobotMode::Teleop;
        ds.matchTimeS = phaseRemainingS_;
    } else if (matchPhase_ == core::match::MatchPhase::Teleop) {
        ds.enabled = true;
        ds.mode = proto::RobotMode::Teleop;
        ds.matchTimeS = phaseRemainingS_;
    } else if (matchPhase_ == core::match::MatchPhase::FreeAuto) {
        ds.enabled = true;
        ds.mode = proto::RobotMode::Autonomous;
        ds.matchTimeS = -1.0;
    } else if (matchPhase_ == core::match::MatchPhase::FreeTeleop) {
        ds.enabled = true;
        ds.mode = proto::RobotMode::Teleop;
        ds.matchTimeS = -1.0;
    } else if (matchPhase_ == core::match::MatchPhase::FreeTest) {
        ds.enabled = true;
        ds.mode = proto::RobotMode::Test;
        ds.matchTimeS = -1.0;
    } else {
        ds.enabled = false;
        ds.mode = matchPhase_ == core::match::MatchPhase::Countdown ? proto::RobotMode::Autonomous
                                                                    : proto::RobotMode::Teleop;
        ds.matchTimeS = -1.0;
    }
    return ds;
}

proto::DsState MultiplayerClient::effectiveDriverStation() const {
    std::lock_guard lock(mutex_);
    return effectiveDriverStationLocked();
}

ClientNetMetrics MultiplayerClient::netMetrics() const {
    std::lock_guard lock(mutex_);
    ClientNetMetrics m = metrics_;
    m.rttMs = clockSync_.rttMs();
    m.jitterMs = static_cast<double>(clockSync_.jitterUs()) * 0.001;
    return m;
}

std::vector<SoundCue> MultiplayerClient::takeSoundCues(std::size_t maxCues) {
    return soundQueue_.take(maxCues);
}

void MultiplayerClient::buildReplicaWorldLocked() {
    if (opts_.role == ClientRole::Spectator) return;
    if (reg_.mechanisms == nullptr || reg_.drivetrains == nullptr || reg_.tireModels == nullptr) return;

    // Exact solo physics parity for the player's own robot (buildChassisBody + PhysicsCouplingDriver + sim.physics).
    PhysicsConfig pcfg = opts_.robotConfig.sim.physics;
    pcfg.workerCount = std::max(1, opts_.physicsWorkers);
    core::match::MatchWorldParts wparts;
    wparts.world = core::physics::createBox3dWorld(pcfg);
    wparts.mechanisms = reg_.mechanisms;
    wparts.drivetrains = reg_.drivetrains;
    wparts.tireModels = reg_.tireModels;
    wparts.plugins = reg_.plugins;
    wparts.gamePluginId = gamePluginId_;
    wparts.fallbackField = [](IPhysicsWorld& w) { return createDefaultField(w); };
    wparts.chassisBuilder = core::runtime::physicsChassisBuilder();
    wparts.couplingFactory = []() { return std::make_unique<core::runtime::PhysicsCouplingDriver>(); };
    wparts.replicaMode = true;  // local zones & HUD only; zero duplicate client Box3D game-piece bodies!
    auto wres = core::match::MatchWorld::build(std::move(wparts));
    if (!wres) return;
    replica_ = std::move(wres).value();
    ownManualBrain_ = nullptr;

    if (entityGroups_.empty()) {
        entityGroups_ = replica_->replicatedEntityGroups();
        interpolator_.setEntityGroupDescs(entityGroups_);
    }

    // Spawn own robot (isLocal = true, isProxy = false -> 100% solo simulation!)
    if (assignedRobotId_.valid()) {
        const auto spIt = knownStartPoses_.find(assignedRobotId_);
        ensureRobotInReplicaLocked(
            assignedRobotId_, assignedStation_, opts_.displayName, opts_.robotConfig,
            spIt != knownStartPoses_.end() ? std::optional(spIt->second) : opts_.preferredStartPose);
        currentStartPose_ = replica_->startPoseOf(assignedRobotId_);
    }
    // Spawn any already-synced remote proxies
    for (const auto& [rid, cfg] : knownSpecs_) {
        if (rid == assignedRobotId_ || !cfg) continue;
        const auto spIt = knownStartPoses_.find(rid);
        ensureRobotInReplicaLocked(rid, knownStations_[rid], knownNames_[rid], *cfg,
                                   spIt != knownStartPoses_.end() ? std::optional(spIt->second) : std::nullopt);
    }
}

void MultiplayerClient::ensureRobotInReplicaLocked(RobotId id, proto::AllianceStation station,
                                                   const std::string& name, const RobotConfig& cfg,
                                                   const std::optional<sdk::RobotStartPose>& startPose,
                                                   bool replaceConfigIfChanged) {
    if (!replica_ || !id.valid()) return;
    const bool isLocal = (id == assignedRobotId_);
    if (replica_->bodyOf(id).valid()) {
        if (!isLocal && replaceConfigIfChanged) {
            // Upgrade a fallback proxy hull once the real RobotSpecSyncMsg arrives.
            const Pose3 prevPose = replica_->poseOf(id);
            (void)replica_->removeRobot(id);
            core::match::RobotSpawnSpec spec;
            spec.id = id;
            spec.displayName = name;
            spec.station = station;
            spec.config = sdk::stripConfigForRemoteProxy(cfg);
            spec.startPose = startPose;
            spec.isLocal = false;
            spec.isProxy = true;
            if (replica_->addRobot(std::move(spec)).ok() && !startPose) {
                replica_->teleportRobot(id, prevPose);
            }
            return;
        }
        (void)replica_->setRobotStation(id, station);
        if (startPose) (void)replica_->setRobotStartPose(id, *startPose);
        return;
    }

    core::match::RobotSpawnSpec spec;
    spec.id = id;
    spec.displayName = name;
    spec.station = station;
    spec.config = isLocal ? cfg : sdk::stripConfigForRemoteProxy(cfg);
    spec.startPose = startPose;
    spec.isLocal = isLocal;
    spec.isProxy = !isLocal;  // remote robots are drivetrain-free collision proxies!
    if (isLocal && opts_.role == ClientRole::SimplifiedPlayer) {
        auto brain = std::make_unique<core::match::ManualBrain>(opts_.inputMap);
        {
            std::lock_guard jlock(joystickMutex_);
            brain->setExternalJoysticks(localJoysticks_);
        }
        ownManualBrain_ = brain.get();
        spec.actuatorSource = std::move(brain);
    }
    if (!replica_->addRobot(std::move(spec)).ok() && !isLocal) {
        // Fallback guarantee: a remote robot can NEVER fail to spawn and become invisible!
        core::match::RobotSpawnSpec fallback;
        fallback.id = id;
        fallback.displayName = name;
        fallback.station = station;
        fallback.config = makeFallbackProxyConfig();
        fallback.startPose = startPose;
        fallback.isLocal = false;
        fallback.isProxy = true;
        (void)replica_->addRobot(std::move(fallback));
    }
}

void MultiplayerClient::resetLocalWorldLocked() {
    // Notice: clockSync_ is NEVER reset because hostNetTimeUs is strictly monotonic for the room lifetime!
    lastHostHud_.clear();
    gameSpecificMessage_.clear();
    if (replica_) {
        replica_->reset();
        if (localRobotHook_ && assignedRobotId_.valid()) {
            localRobotHook_(*replica_, assignedRobotId_, effectiveDriverStationLocked(), RobotHookPhase::WorldReset);
        }
    }
}

void MultiplayerClient::handleJoinAccept(const JoinAcceptMsg& acc) {
    assignedPeerId_ = acc.assignedPeerId;
    assignedRobotId_ = acc.assignedRobotId;
    assignedStation_ = acc.assignedStation;
    rejoinToken_ = acc.rejoinToken;
    gamePluginId_ = acc.gamePluginId;
    timeline_ = acc.timeline;
    poseEpoch_ = std::max<std::uint32_t>(1u, acc.poseEpoch);
    entityGroups_ = acc.entityGroups;
    interpolator_.setEntityGroupDescs(entityGroups_);

    const auto nowWallUs = std::chrono::duration_cast<std::chrono::microseconds>(
                               wallClock_.now().time_since_epoch())
                               .count();
    if (acc.hostNetTimeUs > 0) clockSync_.seedFromHostTime(nowWallUs, acc.hostNetTimeUs);

    link_->enableBroadcastReceive(acc.broadcastKey, acc.hostSignPublicKey);
    state_ = ClientSessionState::Joined;
    statusDetail_ = "Joined match";
    if (desiredReady_) (void)link_->sendToHost(ReadyStateMsg{true});

    if (opts_.role != ClientRole::Spectator && assignedRobotId_.valid()) {
        knownSpecs_[assignedRobotId_] = std::make_shared<const RobotConfig>(opts_.robotConfig);
        knownNames_[assignedRobotId_] = opts_.displayName;
        knownStations_[assignedRobotId_] = assignedStation_;
        buildReplicaWorldLocked();
    }
    refreshUiStateLocked();
}

void MultiplayerClient::handleRobotSpecSync(const RobotSpecSyncMsg& spec) {
    if (!spec.robotId.valid()) return;
    RobotConfig cfg = makeFallbackProxyConfig();
    if (!spec.robotConfigJson.empty()) {
        core::config::JsonValueCodec json;
        core::config::RobotConfigCodec codec;
        if (auto pv = json.parse(spec.robotConfigJson); pv) {
            if (auto dc = codec.fromValue(pv.value()); dc) cfg = std::move(dc).value();
        }
    }
    cfg = sdk::stripConfigForRemoteProxy(std::move(cfg));
    const bool hadRealSpec = knownSpecs_.find(spec.robotId) != knownSpecs_.end();
    knownSpecs_[spec.robotId] = std::make_shared<const RobotConfig>(cfg);
    knownNames_[spec.robotId] = spec.displayName;
    knownStations_[spec.robotId] = spec.station;
    if (spec.hasStartPose) {
        knownStartPoses_[spec.robotId] = spec.startPose;
        if (spec.robotId == assignedRobotId_) currentStartPose_ = spec.startPose;
    }
    if (spec.robotId == assignedRobotId_) assignedStation_ = spec.station;
    if (replica_) {
        ensureRobotInReplicaLocked(spec.robotId, spec.station, spec.displayName, cfg,
                                   spec.hasStartPose ? std::optional(spec.startPose) : std::nullopt,
                                   /*replaceConfigIfChanged=*/!hadRealSpec);
    }
    refreshUiStateLocked();
}

void MultiplayerClient::handleRobotRemoved(const RobotRemovedMsg& msg) {
    if (!msg.robotId.valid() || msg.robotId == assignedRobotId_) return;
    knownSpecs_.erase(msg.robotId);
    knownNames_.erase(msg.robotId);
    knownStations_.erase(msg.robotId);
    knownStartPoses_.erase(msg.robotId);
    if (replica_) (void)replica_->removeRobot(msg.robotId);
    refreshUiStateLocked();
}

void MultiplayerClient::handleMatchControl(const MatchControlMsg& mc) {
    const auto prevPhase = matchPhase_;
    const auto nextPhase = static_cast<core::match::MatchPhase>(mc.matchPhase);
    if (mc.poseEpoch > poseEpoch_) poseEpoch_ = mc.poseEpoch;
    timeline_ = mc.timeline;
    const bool clearingPhase = mc.resetWorld || nextPhase == core::match::MatchPhase::Lobby ||
                               nextPhase == core::match::MatchPhase::Countdown ||
                               nextPhase == core::match::MatchPhase::Auto;
    if (!mc.gameSpecificMessage.empty() || clearingPhase) {
        gameSpecificMessage_ = mc.gameSpecificMessage;
    }
    redScore_ = mc.redScore;
    blueScore_ = mc.blueScore;
    matchPhase_ = nextPhase;

    if (nextPhase != prevPhase) {
        if (nextPhase == core::match::MatchPhase::Countdown) phaseRemainingS_ = static_cast<double>(timeline_.countdownS);
        else if (nextPhase == core::match::MatchPhase::Auto) phaseRemainingS_ = static_cast<double>(timeline_.autoS);
        else if (nextPhase == core::match::MatchPhase::Gap) phaseRemainingS_ = static_cast<double>(timeline_.gapS);
        else if (nextPhase == core::match::MatchPhase::Teleop) phaseRemainingS_ = static_cast<double>(timeline_.teleopS);
        else phaseRemainingS_ = 0.0;
    }

    if (mc.scheduledTransitionNetTimeUs > 0) {
        scheduledTransitionNetTimeUs_ = mc.scheduledTransitionNetTimeUs;
        scheduledNextPhase_ = static_cast<core::match::MatchPhase>(mc.scheduledNextPhase);
    } else {
        scheduledTransitionNetTimeUs_ = 0;
    }

    if (mc.resetWorld) {
        resetLocalWorldLocked();
    }
    refreshUiStateLocked();
}

void MultiplayerClient::handleRobotTeleport(const RobotTeleportMsg& tp) {
    if (tp.poseEpoch > poseEpoch_) poseEpoch_ = tp.poseEpoch;
    if (replica_ && tp.robotId.valid() && replica_->bodyOf(tp.robotId).valid()) {
        replica_->teleportRobot(tp.robotId, tp.pose);
        if (tp.robotId == assignedRobotId_) ++metrics_.appliedTeleports;
    }
}

void MultiplayerClient::handleCoreSnapshot(const WorldCoreSnapshotMsg& snap) {
    if (static_cast<std::int32_t>(snap.snapshotSeq - lastSnapSeq_) <= 0 && lastSnapSeq_ != 0) return;
    lastSnapSeq_ = snap.snapshotSeq;
    if (snap.poseEpoch > poseEpoch_) poseEpoch_ = snap.poseEpoch;

    const auto snapPhase = static_cast<core::match::MatchPhase>(snap.matchPhase);
    // Do not regress a locally executed scheduled phase transition back to the pre-transition phase
    // for the half-RTT while the host's post-transition packet is still in flight.
    if (scheduledTransitionNetTimeUs_ == 0 || snapPhase == scheduledNextPhase_ ||
        snapPhase == core::match::MatchPhase::Ended || snapPhase == core::match::MatchPhase::Lobby) {
        matchPhase_ = snapPhase;
        if (snapPhase == scheduledNextPhase_ || snapPhase == core::match::MatchPhase::Ended ||
            snapPhase == core::match::MatchPhase::Lobby) {
            scheduledTransitionNetTimeUs_ = 0;
        }
    }

    interpolator_.pushCoreSnapshot(snap);

    phaseRemainingS_ = static_cast<double>(snap.phaseRemainingMs) * 0.001;
    redScore_ = snap.redScore;
    blueScore_ = snap.blueScore;
    if (!snap.gameSpecificMessage.empty() || snapPhase == core::match::MatchPhase::Lobby ||
        snapPhase == core::match::MatchPhase::Countdown || snapPhase == core::match::MatchPhase::Auto) {
        gameSpecificMessage_ = snap.gameSpecificMessage;
    }
    ++metrics_.appliedSnapshots;

    if (!replica_) return;

    for (const RobotStateWire& rw : snap.robots) {
        if (!replica_->bodyOf(rw.robotId).valid()) {
            const auto it = knownSpecs_.find(rw.robotId);
            const RobotConfig cfg = (it != knownSpecs_.end() && it->second) ? *it->second : makeFallbackProxyConfig();
            const std::string name = knownNames_.count(rw.robotId)
                                         ? knownNames_[rw.robotId]
                                         : ("Robot " + std::to_string(rw.robotId.value));
            ensureRobotInReplicaLocked(rw.robotId, rw.station, name, cfg);
            if (rw.robotId != assignedRobotId_) replica_->teleportRobot(rw.robotId, rw.pose);
        }
        (void)replica_->setRobotConnected(rw.robotId, rw.connected);
        replica_->setRobotHeldPieceCount(rw.robotId, rw.heldGamePieces);

        // Notice: ZERO own-robot pose pullback! Your own robot is simulated 100% locally like solo.
        // Remote robots sync their mechanisms and wheels here while their physics proxy is steered smoothly
        // via driveProxyTowardTarget() inside stepOnce().
        if (rw.robotId != assignedRobotId_) {
            replica_->applyReplicatedMechanismPositions(rw.robotId, rw.mechanismPositions);
            replica_->applyReplicatedWheelAngles(rw.robotId, rw.wheelSteerRad, rw.wheelSpinRad);
        }
    }
}

void MultiplayerClient::handleHudUpdate(const WorldHudUpdateMsg& hud) {
    lastHostHud_ = hud.entries;
}

void MultiplayerClient::handleEntityLifecycle(const EntityLifecycleMsg& msg) {
    interpolator_.applyLifecycle(msg);
}

void MultiplayerClient::handleEntityChunk(const WorldEntityChunkMsg& chunk) {
    interpolator_.pushEntityChunk(chunk);
}

void MultiplayerClient::handleNetEvent(const wnet::ClientInboundEvent& ev) {
    switch (ev.kind) {
        case wnet::ClientInboundEvent::Kind::Connected: {
            JoinRequestMsg req;
            req.protocolVersion = kMatchProtocolVersion;
            req.appVersion = opts_.appVersion;
            req.displayName = opts_.displayName;
            req.role = opts_.role;
            req.preferredAlliance = opts_.preferredAlliance;
            if (opts_.rejoinToken) {
                req.hasRejoinToken = true;
                req.rejoinToken = *opts_.rejoinToken;
            }
            if (opts_.preferredStartPose) {
                req.hasStartPose = true;
                req.startPose = *opts_.preferredStartPose;
            }
            if (opts_.role != ClientRole::Spectator) {
                req.robotConfigJson = encodeCompactRobotJson(opts_.robotConfig);
            }
            if (auto st = link_->sendToHost(req); !st) {
                state_ = ClientSessionState::Rejected;
                statusDetail_ = "Failed to send join request: " + st.error().message;
                refreshUiStateLocked();
            }
            break;
        }
        case wnet::ClientInboundEvent::Kind::Disconnected:
            state_ = ClientSessionState::Disconnected;
            statusDetail_ = ev.reason.empty() ? "Disconnected" : ev.reason;
            refreshUiStateLocked();
            break;
        case wnet::ClientInboundEvent::Kind::Message: {
            if (const auto* acc = std::get_if<JoinAcceptMsg>(&ev.message)) {
                handleJoinAccept(*acc);
            } else if (const auto* rej = std::get_if<JoinRejectMsg>(&ev.message)) {
                state_ = ClientSessionState::Rejected;
                statusDetail_ = rej->detail.empty() ? "Join rejected" : rej->detail;
                refreshUiStateLocked();
            } else if (const auto* ros = std::get_if<RosterUpdateMsg>(&ev.message)) {
                roster_.clear();
                std::unordered_set<std::uint32_t> activeIds;
                for (const auto& e : ros->entries) {
                    roster_.push_back(
                        {e.peerId, e.robotId, e.displayName, e.role, e.station, e.ready, e.connected, 0.0});
                    if (e.robotId.valid()) activeIds.insert(e.robotId.value);
                    if (e.peerId == assignedPeerId_) assignedStation_ = e.station;
                }
                // Remove any remote robots no longer in the match roster (e.g. left or kicked).
                if (replica_) {
                    std::vector<RobotId> toRemove;
                    for (const auto& rv : replica_->robots()) {
                        if (rv.id != assignedRobotId_ && activeIds.find(rv.id.value) == activeIds.end()) {
                            toRemove.push_back(rv.id);
                        }
                    }
                    for (RobotId rid : toRemove) {
                        (void)replica_->removeRobot(rid);
                        knownSpecs_.erase(rid);
                        knownNames_.erase(rid);
                        knownStations_.erase(rid);
                        knownStartPoses_.erase(rid);
                    }
                }
                refreshUiStateLocked();
            } else if (const auto* sp = std::get_if<RobotSpecSyncMsg>(&ev.message)) {
                handleRobotSpecSync(*sp);
            } else if (const auto* rem = std::get_if<RobotRemovedMsg>(&ev.message)) {
                handleRobotRemoved(*rem);
            } else if (const auto* res = std::get_if<LobbySetupResultMsg>(&ev.message)) {
                assignedStation_ = res->assignedStation;
                currentStartPose_ = res->effectiveStartPose;
                lastSetupNotice_ = res->accepted ? std::string{} : res->detail;
                if (replica_ && assignedRobotId_.valid()) {
                    (void)replica_->setRobotStation(assignedRobotId_, assignedStation_);
                    (void)replica_->setRobotStartPose(assignedRobotId_, currentStartPose_);
                }
                refreshUiStateLocked();
            } else if (const auto* mc = std::get_if<MatchControlMsg>(&ev.message)) {
                handleMatchControl(*mc);
            } else if (const auto* tp = std::get_if<RobotTeleportMsg>(&ev.message)) {
                handleRobotTeleport(*tp);
            } else if (const auto* cue = std::get_if<SoundCueEventMsg>(&ev.message)) {
                soundQueue_.post({cue->cueId, cue->hostNetTimeUs});
            } else if (const auto* pong = std::get_if<ClockPongMsg>(&ev.message)) {
                const auto nowUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                       wallClock_.now().time_since_epoch())
                                       .count();
                clockSync_.recordSample(pong->clientWallUs, nowUs, pong->hostWallUs, pong->hostNetTimeUs);
                interpolator_.setInterpolationDelayUs(clockSync_.recommendedInterpDelayUs());
                refreshUiStateLocked();
            } else if (const auto* coreSnap = std::get_if<WorldCoreSnapshotMsg>(&ev.message)) {
                handleCoreSnapshot(*coreSnap);
            } else if (const auto* hud = std::get_if<WorldHudUpdateMsg>(&ev.message)) {
                handleHudUpdate(*hud);
            } else if (const auto* lc = std::get_if<EntityLifecycleMsg>(&ev.message)) {
                handleEntityLifecycle(*lc);
            } else if (const auto* chunk = std::get_if<WorldEntityChunkMsg>(&ev.message)) {
                handleEntityChunk(*chunk);
            }
            break;
        }
    }
}

void MultiplayerClient::streamOwnerRobotStateLocked() {
    if (state_ != ClientSessionState::Joined || opts_.role == ClientRole::Spectator) return;
    if (!replica_ || !assignedRobotId_.valid()) return;

    const auto nowWallUs = std::chrono::duration_cast<std::chrono::microseconds>(
                               wallClock_.now().time_since_epoch())
                               .count();
    OwnerRobotStateMsg msg;
    msg.sequence = ++outFrameSeq_;
    msg.poseEpoch = poseEpoch_;
    msg.clientNetTimeUs = clockSync_.synced() ? clockSync_.estimatedHostNetTimeUs(nowWallUs) : 0;
    msg.pose = replica_->poseOf(assignedRobotId_);
    msg.linearVelocity = replica_->linearVelocityOf(assignedRobotId_);
    msg.angularVelocity = replica_->angularVelocityOf(assignedRobotId_);
    for (const sdk::WheelSample& ws : replica_->wheelsOf(assignedRobotId_)) {
        if (msg.wheelSteerRad.size() >= kMaxWheelsPerRobot) break;
        msg.wheelSteerRad.push_back(static_cast<float>(ws.steerAngleRad));
        msg.wheelSpinRad.push_back(static_cast<float>(ws.spinAngleRad));
    }
    for (const sdk::MechanismState& ms : replica_->mechanismsOf(assignedRobotId_)) {
        if (msg.mechanisms.size() >= kMaxMechanismsPerRobot) break;
        MechanismAxisStateWire wire;
        wire.mechanismId = ms.id;
        for (const sdk::NamedValue& nv : ms.values) {
            if (nv.name == sdk::value_name::kPosition) wire.position = static_cast<float>(nv.value);
            else if (nv.name == sdk::value_name::kVelocity) wire.velocity = static_cast<float>(nv.value);
            else if (nv.name == sdk::value_name::kVoltage) wire.voltageV = static_cast<float>(nv.value);
        }
        msg.mechanisms.push_back(std::move(wire));
    }
    if (link_->sendToHost(msg).ok()) ++metrics_.sentOwnerFrames;
}

void MultiplayerClient::appendInterpolatedEntityGroupsLocked(SimTimeUs renderHostNetTimeUs,
                                                             SimSnapshotData& out) const {
    std::vector<ReplicatedEntity> ents;
    interpolator_.sampleEntities(renderHostNetTimeUs, ents);
    if (ents.empty()) return;

    // Group dynamically by ReplicatedEntity::group using game-provided ReplicatedEntityGroupDesc metadata
    // so ANY future game plugin (spheres, boxes, multiple piece kinds) renders automatically!
    std::map<std::uint8_t, std::size_t> groupToIndex;
    std::map<std::uint8_t, bool> groupOriented;
    for (const ReplicatedEntityGroupDesc& desc : entityGroups_) {
        EntityGroupSample s;
        s.group = desc.name.empty() ? ("group_" + std::to_string(desc.group)) : desc.name;
        s.shape = desc.shape.empty() ? "sphere" : desc.shape;
        s.radiusM = desc.radiusM;
        s.halfExtentsM = desc.halfExtentsM;
        s.color = desc.color.empty() ? "#ffd000" : desc.color;
        groupToIndex[desc.group] = out.entityGroups.size();
        groupOriented[desc.group] = desc.oriented;
        out.entityGroups.push_back(std::move(s));
    }
    for (const ReplicatedEntity& e : ents) {
        auto it = groupToIndex.find(e.group);
        if (it == groupToIndex.end()) {
            EntityGroupSample s;
            s.group = "entity_" + std::to_string(e.group);
            s.shape = "sphere";
            s.radiusM = 0.075f;
            s.color = "#ffd000";
            groupToIndex[e.group] = out.entityGroups.size();
            groupOriented[e.group] = false;
            out.entityGroups.push_back(std::move(s));
            it = groupToIndex.find(e.group);
        }
        EntityGroupSample& g = out.entityGroups[it->second];
        g.positions.push_back(e.position);
        g.entityIds.push_back(e.id);
        if (groupOriented[e.group]) g.orientations.push_back(e.orientation);
    }
}

void MultiplayerClient::publishClientSnapshotLocked() {
    MatchSnapshotInfo minfo;
    minfo.active = (matchPhase_ != core::match::MatchPhase::Lobby && matchPhase_ != core::match::MatchPhase::Ended);
    minfo.phase = core::match::matchPhaseName(matchPhase_);
    minfo.phaseRemainingS = phaseRemainingS_;
    minfo.redScore = redScore_;
    minfo.blueScore = blueScore_;

    const auto nowWallUs = std::chrono::duration_cast<std::chrono::microseconds>(
                               wallClock_.now().time_since_epoch())
                               .count();
    const SimTimeUs renderHostNetTimeUs =
        (interpolator_.hasSnapshot() && clockSync_.synced())
            ? std::max<SimTimeUs>(0, clockSync_.estimatedHostNetTimeUs(nowWallUs) -
                                         interpolator_.interpolationDelayUs())
            : (interpolator_.hasSnapshot() ? interpolator_.latestCore()->hostNetTimeUs : 0);

    if (replica_) {
        auto base = replica_->buildSnapshot(false, minfo, assignedRobotId_);
        SnapshotBuilder b;
        SimSnapshotData& d = b.data();
        d.tick = base->tick();
        d.simTimeUs = base->simTimeUs();
        d.paused = false;
        d.robotConnected = (state_ == ClientSessionState::Joined);
        d.chassis = base->chassis();
        d.wheels.assign(base->wheels().begin(), base->wheels().end());
        d.mechanisms.assign(base->mechanisms().begin(), base->mechanisms().end());
        d.zones.assign(base->zones().begin(), base->zones().end());
        d.cameras.assign(base->cameras().begin(), base->cameras().end());
        d.sensors.assign(base->sensors().begin(), base->sensors().end());
        d.devices.assign(base->devices().begin(), base->devices().end());
        d.warnings.assign(base->warnings().begin(), base->warnings().end());
        d.batteryVoltageV = base->batteryVoltageV();
        d.batteryCurrentA = base->batteryCurrentA();
        d.drivetrainCurrentA = base->drivetrainCurrentA();
        d.mechanismCurrentA = base->mechanismCurrentA();
        d.brownedOut = base->brownedOut();
        d.brownoutCount = base->brownoutCount();
        d.driverStation = base->driverStation();
        d.physicsStats = base->physicsStats();
        d.robots.assign(base->robots().begin(), base->robots().end());

        // Game-agnostic ballistic/Hermite interpolated dynamic game pieces from host!
        appendInterpolatedEntityGroupsLocked(renderHostNetTimeUs, d);

        // Smoothly interpolate OTHER (remote) robots from the jitter-buffered cubic Hermite interpolator,
        // continuously blending toward the contact-resolved Box3D proxy during bumper-to-bumper contact
        // (smoothstep over [0.85 m, 1.35 m] — zero hard distance cliff!).
        if (interpolator_.hasSnapshot()) {
            WorldCoreSnapshotMsg sampled;
            if (interpolator_.sampleCore(renderHostNetTimeUs, sampled)) {
                const Pose3 ownPose = replica_->poseOf(assignedRobotId_);
                for (RobotSnapshot& rs : d.robots) {
                    if (rs.id == assignedRobotId_) continue;
                    for (const RobotStateWire& rw : sampled.robots) {
                        if (rw.robotId != rs.id) continue;
                        const float distToOwn = std::hypot(rs.chassis.pose.position.x - ownPose.position.x,
                                                           rs.chassis.pose.position.y - ownPose.position.y);
                        const float alpha = smoothstep(0.85f, 1.35f, distToOwn);
                        if (alpha >= 0.999f) {
                            rs.chassis.pose = rw.pose;
                            rs.chassis.linearVelocity = rw.linearVelocity;
                            rs.chassis.angularVelocity = rw.angularVelocity;
                        } else if (alpha > 0.001f) {
                            rs.chassis.pose.position =
                                rs.chassis.pose.position + (rw.pose.position - rs.chassis.pose.position) * alpha;
                            rs.chassis.pose.rotation = nlerpQuat(rs.chassis.pose.rotation, rw.pose.rotation, alpha);
                            rs.chassis.linearVelocity =
                                rs.chassis.linearVelocity + (rw.linearVelocity - rs.chassis.linearVelocity) * alpha;
                            rs.chassis.angularVelocity =
                                rs.chassis.angularVelocity + (rw.angularVelocity - rs.chassis.angularVelocity) * alpha;
                        }
                        const std::size_t nw = std::min(rs.wheels.size(), rw.wheelSteerRad.size());
                        for (std::size_t i = 0; i < nw; ++i) {
                            rs.wheels[i].airborne = true;  // always render at chassis-local hub
                            rs.wheels[i].steerAngleRad = rw.wheelSteerRad[i];
                            if (i < rw.wheelSpinRad.size()) rs.wheels[i].spinAngleRad = rw.wheelSpinRad[i];
                        }
                        break;
                    }
                }
            }
        }

        d.matchInfo = minfo;
        for (const HudValue& hv : base->hud()) b.setHud(hv.key, hv.value);
        // Host-authoritative field-wide HUD entries (numbers, bools, strings) overwrite local estimates,
        // while robot-local keys (inventory, shots, own-hub status) stay local!
        for (const HudEntryWire& he : lastHostHud_) {
            if (replica_->gameState() && replica_->gameState()->isRobotLocalHudKey(he.key)) continue;
            switch (he.kind) {
                case HudWireKind::Number: b.setHud(he.key, he.numberValue); break;
                case HudWireKind::Bool: b.setHud(he.key, he.boolValue); break;
                case HudWireKind::String: b.setHud(he.key, he.stringValue); break;
            }
        }
        snapshotSlot_.publish(b.build());
        return;
    }

    // Spectator: pure smooth Hermite + ballistic interpolated snapshot (zero physics simulation!)
    if (!interpolator_.hasSnapshot()) return;
    WorldCoreSnapshotMsg sampled;
    if (!interpolator_.sampleCore(renderHostNetTimeUs, sampled)) return;

    SnapshotBuilder b;
    SimSnapshotData& d = b.data();
    d.tick = sampled.snapshotSeq;
    d.simTimeUs = sampled.matchSimTimeUs;
    d.robotConnected = (state_ == ClientSessionState::Joined);
    d.matchInfo = minfo;

    for (const RobotStateWire& rw : sampled.robots) {
        RobotSnapshot rs;
        rs.id = rw.robotId;
        rs.displayName =
            knownNames_.count(rw.robotId) ? knownNames_[rw.robotId] : ("Robot " + std::to_string(rw.robotId.value));
        rs.station = rw.station;
        rs.isLocal = false;
        rs.connected = rw.connected;
        rs.enabled = rw.enabled;
        rs.chassis.name = rs.displayName;
        rs.chassis.pose = rw.pose;
        rs.chassis.linearVelocity = rw.linearVelocity;
        rs.chassis.angularVelocity = rw.angularVelocity;
        if (const auto it = knownSpecs_.find(rw.robotId); it != knownSpecs_.end() && it->second) {
            rs.config = it->second;
            const auto& wheelSpecs = it->second->drivetrain.spec.wheels;
            const std::size_t nw = std::min(wheelSpecs.size(), rw.wheelSteerRad.size());
            rs.wheels.reserve(nw);
            for (std::size_t i = 0; i < nw; ++i) {
                sdk::WheelSample ws;
                ws.name = wheelSpecs[i].name;
                ws.airborne = true;
                ws.steerAngleRad = rw.wheelSteerRad[i];
                if (i < rw.wheelSpinRad.size()) ws.spinAngleRad = rw.wheelSpinRad[i];
                rs.wheels.push_back(std::move(ws));
            }
        }
        b.addRobot(std::move(rs));
    }

    appendInterpolatedEntityGroupsLocked(renderHostNetTimeUs, d);
    for (const HudEntryWire& he : lastHostHud_) {
        switch (he.kind) {
            case HudWireKind::Number: b.setHud(he.key, he.numberValue); break;
            case HudWireKind::Bool: b.setHud(he.key, he.boolValue); break;
            case HudWireKind::String: b.setHud(he.key, he.stringValue); break;
        }
    }
    snapshotSlot_.publish(b.build());
}

void MultiplayerClient::stepOnce(bool advanceSim) {
    std::lock_guard lock(mutex_);
    std::vector<wnet::ClientInboundEvent> events;
    link_->poll(events);
    for (const auto& ev : events) handleNetEvent(ev);

    // Rapid ClockPing warmup (10 Hz for first 6 samples -> converges in <0.6s even at 120ms RTT),
    // then 2 Hz steady-state drift/jitter tracking.
    const auto now = wallClock_.now();
    const auto pingInterval =
        clockSync_.rttSampleCount() < 6 ? std::chrono::milliseconds{100} : std::chrono::milliseconds{500};
    if (state_ == ClientSessionState::Joined && (now - lastPingAt_) >= pingInterval) {
        lastPingAt_ = now;
        const auto wallUs = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
        (void)link_->sendToHost(ClockPingMsg{++pingSeq_, wallUs});
    }

    // Apply synchronized scheduled phase transitions (Countdown->Auto, Gap->Teleop) at exact netClockUs!
    if (scheduledTransitionNetTimeUs_ > 0 && clockSync_.synced()) {
        const auto nowWallUs = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
        if (clockSync_.estimatedHostNetTimeUs(nowWallUs) >= scheduledTransitionNetTimeUs_) {
            matchPhase_ = scheduledNextPhase_;
            if (matchPhase_ == core::match::MatchPhase::Auto) phaseRemainingS_ = static_cast<double>(timeline_.autoS);
            else if (matchPhase_ == core::match::MatchPhase::Teleop) phaseRemainingS_ = static_cast<double>(timeline_.teleopS);
            scheduledTransitionNetTimeUs_ = 0;
            refreshUiStateLocked();
        }
    }

    if (replica_ && assignedRobotId_.valid() && localRobotHook_) {
        localRobotHook_(*replica_, assignedRobotId_, effectiveDriverStationLocked(), RobotHookPhase::PreTick);
    }

    if (!advanceSim) return;

    if (replica_ && assignedRobotId_.valid()) {
        // Steer drivetrain-free remote collision proxies smoothly toward the host trajectory
        // (zero 0V wheel braking, zero close-range setPose teleports!).
        if (interpolator_.hasSnapshot()) {
            const auto nowWallUs =
                std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
            const SimTimeUs physHostNetTimeUs = clockSync_.synced()
                                                    ? clockSync_.estimatedHostNetTimeUs(nowWallUs)
                                                    : interpolator_.latestCore()->hostNetTimeUs;
            WorldCoreSnapshotMsg sampled;
            if (interpolator_.sampleCore(physHostNetTimeUs, sampled)) {
                for (const RobotStateWire& rw : sampled.robots) {
                    if (rw.robotId != assignedRobotId_ && replica_->bodyOf(rw.robotId).valid()) {
                        replica_->driveProxyTowardTarget(rw.robotId, rw.pose, rw.linearVelocity, rw.angularVelocity,
                                                         /*allowFarSnap=*/true);
                    }
                }
            }
        }

        const proto::DsState ds = effectiveDriverStationLocked();
        (void)replica_->setRobotDriverStation(assignedRobotId_, ds);
        replica_->tick();
        if (localRobotHook_) localRobotHook_(*replica_, assignedRobotId_, ds, RobotHookPhase::PostTick);
    }

    ++ticksSinceStream_;
    if (ticksSinceStream_ >= 4) {  // 50 Hz owner-state stream
        ticksSinceStream_ = 0;
        streamOwnerRobotStateLocked();
    }

    ++ticksSinceSnapshot_;
    if (ticksSinceSnapshot_ >= 2) {  // 100 Hz UI snapshot (+ smooth 144 Hz frame interpolation)
        ticksSinceSnapshot_ = 0;
        publishClientSnapshotLocked();
    }
}

}  // namespace wpiemu::app::host
