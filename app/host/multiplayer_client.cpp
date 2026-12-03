#include "host/multiplayer_client.h"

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
using sdk::Result;
using sdk::RobotConfig;
using sdk::RobotId;
using sdk::RobotSnapshot;
using sdk::SimSnapshotData;
using sdk::SimTimeUs;
using sdk::SnapshotBuilder;
using sdk::SoundCue;
using sdk::Status;
using sdk::clampRemoteRobotSpec;
using sdk::createDefaultField;
using sdk::kDefaultStepUs;
using namespace wpiemu::sdk::net;

std::string encodeRobotJson(const RobotConfig& cfg) {
    core::config::RobotConfigCodec codec;
    core::config::JsonValueCodec json;
    return json.dump(codec.toValue(cfg), false);
}

std::string encodeInputMapJson(const core::match::ManualInputMap& map) {
    core::config::JsonValueCodec json;
    return json.dump(map.toValue(), false);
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
      wallClock_(opts_.wallClock != nullptr ? *opts_.wallClock : defaultWallClock_) {}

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
    return link_->start();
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
            while (now >= nextTick && steps < 8) {
                stepOnce(true);
                nextTick += stepDur;
                ++steps;
            }
            if (steps == 0) stepOnce(false);
            if (now - nextTick > std::chrono::milliseconds{50}) nextTick = now;

            const auto remUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                   nextTick - std::chrono::steady_clock::now())
                                   .count();
            sleeper.sleepUs(std::clamp<std::int64_t>(remUs, 500, 1500));
        }
    });
}

void MultiplayerClient::stopLoop() { loopThread_.stop(); }

void MultiplayerClient::setReady(bool ready) {
    std::lock_guard lock(mutex_);
    desiredReady_ = ready;
    if (state_ == ClientSessionState::Joined) (void)link_->sendToHost(ReadyStateMsg{ready});
}

void MultiplayerClient::setJoysticks(const std::array<proto::JoystickState, 6>& joysticks) {
    std::lock_guard lock(mutex_);
    localJoysticks_ = joysticks;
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
        return sdk::makeError(sdk::ErrorCode::InvalidState, "Alliance and starting position can only be changed in the lobby");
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

sdk::RobotStartPose MultiplayerClient::currentStartPose() const {
    std::lock_guard lock(mutex_);
    if (replica_ && assignedRobotId_.valid()) return replica_->startPoseOf(assignedRobotId_);
    return currentStartPose_;
}

std::string MultiplayerClient::lastSetupNotice() const {
    std::lock_guard lock(mutex_);
    return lastSetupNotice_;
}

void MultiplayerClient::clearSetupNotice() {
    std::lock_guard lock(mutex_);
    lastSetupNotice_.clear();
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
    ds.joysticks = localJoysticks_;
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

ClientSessionState MultiplayerClient::sessionState() const {
    std::lock_guard lock(mutex_);
    return state_;
}
std::string MultiplayerClient::statusDetail() const {
    std::lock_guard lock(mutex_);
    return statusDetail_;
}
RobotId MultiplayerClient::assignedRobotId() const {
    std::lock_guard lock(mutex_);
    return assignedRobotId_;
}
proto::AllianceStation MultiplayerClient::assignedStation() const {
    std::lock_guard lock(mutex_);
    return assignedStation_;
}
std::array<std::uint8_t, 16> MultiplayerClient::rejoinToken() const {
    std::lock_guard lock(mutex_);
    return rejoinToken_;
}
std::string MultiplayerClient::gamePluginId() const {
    std::lock_guard lock(mutex_);
    return gamePluginId_;
}
std::vector<RosterMemberInfo> MultiplayerClient::roster() const {
    std::lock_guard lock(mutex_);
    return roster_;
}
core::match::MatchPhase MultiplayerClient::matchPhase() const {
    std::lock_guard lock(mutex_);
    return matchPhase_;
}
double MultiplayerClient::rttMs() const {
    std::lock_guard lock(mutex_);
    return clockSync_.synced() ? clockSync_.rttMs() : link_->stats().rttMs;
}
ReconciliationMetrics MultiplayerClient::reconciliationMetrics() const {
    std::lock_guard lock(mutex_);
    return metrics_;
}
std::vector<SoundCue> MultiplayerClient::takeSoundCues(std::size_t maxCues) {
    return soundQueue_.take(maxCues);
}

void MultiplayerClient::buildReplicaWorldLocked() {
    if (opts_.role == ClientRole::Spectator) return;
    if (reg_.mechanisms == nullptr || reg_.drivetrains == nullptr || reg_.tireModels == nullptr) return;

    PhysicsConfig pcfg;
    pcfg.workerCount = std::max(1, opts_.physicsWorkers);
    core::match::MatchWorldParts wparts;
    wparts.world = core::physics::createBox3dWorld(pcfg);
    wparts.mechanisms = reg_.mechanisms;
    wparts.drivetrains = reg_.drivetrains;
    wparts.tireModels = reg_.tireModels;
    wparts.plugins = reg_.plugins;
    wparts.gamePluginId = gamePluginId_;
    wparts.fallbackField = [](IPhysicsWorld& w) { return createDefaultField(w); };
    wparts.replicaMode = true;
    // Replica does not emit its own sound cues (host broadcasts authoritative SoundCueEventMsg).
    auto wres = core::match::MatchWorld::build(std::move(wparts));
    if (!wres) return;
    replica_ = std::move(wres).value();
    ownManualBrain_ = nullptr;

    // Spawn own robot immediately
    if (assignedRobotId_.valid()) {
        const auto spIt = knownStartPoses_.find(assignedRobotId_);
        ensureRobotInReplicaLocked(assignedRobotId_, assignedStation_, opts_.displayName, opts_.robotConfig,
                                   spIt != knownStartPoses_.end() ? std::optional(spIt->second) : opts_.preferredStartPose);
        currentStartPose_ = replica_->startPoseOf(assignedRobotId_);
    }
    // Spawn any already-synced peers
    for (const auto& [rid, cfg] : knownSpecs_) {
        if (rid == assignedRobotId_ || !cfg) continue;
        const auto spIt = knownStartPoses_.find(rid);
        ensureRobotInReplicaLocked(rid, knownStations_[rid], knownNames_[rid], *cfg,
                                   spIt != knownStartPoses_.end() ? std::optional(spIt->second) : std::nullopt);
    }
}

void MultiplayerClient::ensureRobotInReplicaLocked(RobotId id, proto::AllianceStation station,
                                                   const std::string& name, const RobotConfig& cfg,
                                                   const std::optional<sdk::RobotStartPose>& startPose) {
    if (!replica_ || !id.valid()) return;
    if (replica_->bodyOf(id).valid()) {
        (void)replica_->setRobotStation(id, station);
        if (startPose) (void)replica_->setRobotStartPose(id, *startPose);
        return;
    }
    core::match::RobotSpawnSpec spec;
    spec.id = id;
    spec.displayName = name;
    spec.station = station;
    spec.config = cfg;
    spec.startPose = startPose;
    spec.isLocal = (id == assignedRobotId_);
    if (spec.isLocal && opts_.role == ClientRole::SimplifiedPlayer) {
        auto brain = std::make_unique<core::match::ManualBrain>(opts_.inputMap);
        brain->setExternalJoysticks(localJoysticks_);
        ownManualBrain_ = brain.get();
        spec.actuatorSource = std::move(brain);
    }
    (void)replica_->addRobot(std::move(spec));
}

void MultiplayerClient::handleJoinAccept(const JoinAcceptMsg& acc) {
    assignedPeerId_ = acc.assignedPeerId;
    assignedRobotId_ = acc.assignedRobotId;
    assignedStation_ = acc.assignedStation;
    rejoinToken_ = acc.rejoinToken;
    gamePluginId_ = acc.gamePluginId;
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
}

void MultiplayerClient::handleRobotSpecSync(const RobotSpecSyncMsg& spec) {
    if (!spec.robotId.valid()) return;
    RobotConfig cfg;
    if (!spec.robotConfigJson.empty()) {
        core::config::JsonValueCodec json;
        core::config::RobotConfigCodec codec;
        if (auto pv = json.parse(spec.robotConfigJson); pv) {
            if (auto dc = codec.fromValue(pv.value()); dc) cfg = std::move(dc).value();
        }
    }
    clampRemoteRobotSpec(cfg);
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
                                   spec.hasStartPose ? std::optional(spec.startPose) : std::nullopt);
    }
}

void MultiplayerClient::applyMatchPhaseLocked(core::match::MatchPhase next) {
    // Only reset the replica when the host itself resets the field (starting a Practice countdown,
    // or returning to Lobby from a timed match/Ended state — NOT when disabling untimed free-play!).
    const bool enteringResetPhase =
        (next == core::match::MatchPhase::Countdown && matchPhase_ != core::match::MatchPhase::Countdown) ||
        (next == core::match::MatchPhase::Lobby && matchPhase_ != core::match::MatchPhase::Lobby &&
         !core::match::isFreePlayPhase(matchPhase_));
    if (enteringResetPhase) {
        interpolator_.reset();
        ownPoseHistory_.clear();
        if (replica_) replica_->reset();
    }
    matchPhase_ = next;
}

void MultiplayerClient::handleCoreSnapshot(const WorldCoreSnapshotMsg& snap) {
    if (static_cast<std::int32_t>(snap.snapshotSeq - lastSnapSeq_) <= 0 && lastSnapSeq_ != 0) return;
    lastSnapSeq_ = snap.snapshotSeq;
    applyMatchPhaseLocked(static_cast<core::match::MatchPhase>(snap.matchPhase));
    interpolator_.pushCoreSnapshot(snap);

    phaseRemainingS_ = static_cast<double>(snap.phaseRemainingMs) * 0.001;
    redScore_ = snap.redScore;
    blueScore_ = snap.blueScore;
    gameSpecificMessage_ = snap.gameSpecificMessage;
    lastHostHud_ = snap.hudNumbers;

    if (!replica_) return;

    // Forward-extrapolate host pose by estimated one-way latency before reconciling with local replica!
    const float extrapS = static_cast<float>(std::clamp<std::int64_t>(clockSync_.oneWayLatencyUs(), 0, 120'000)) * 1e-6f;
    ++metrics_.appliedSnapshots;

    for (const RobotStateWire& rw : snap.robots) {
        if (!replica_->bodyOf(rw.robotId).valid()) {
            const auto it = knownSpecs_.find(rw.robotId);
            if (it != knownSpecs_.end() && it->second) {
                ensureRobotInReplicaLocked(rw.robotId, rw.station, knownNames_[rw.robotId], *it->second);
            }
            continue;
        }
        (void)replica_->setRobotConnected(rw.robotId, rw.connected);
        replica_->reconcileRobotHeldPieces(rw.robotId, rw.heldGamePieces);

        Pose3 target = rw.pose;
        target.position = target.position + rw.linearVelocity * extrapS;
        const float dyaw = rw.angularVelocity.z * extrapS;
        if (std::abs(dyaw) > 1e-5f) target.rotation = Quat::fromYaw(dyaw) * target.rotation;

        if (rw.robotId == assignedRobotId_) {
            // Lag-compensated reconciliation: compare the host's authoritative pose against our OWN
            // historical pose at `rw.lastProcessedClientSeq` so normal driving, acceleration, braking,
            // and turning NEVER incur round-trip pullback. Only genuine host-side divergence (e.g. a
            // robot-vs-robot collision or wall impact) is applied as a smooth delta onto our current pose!
            const Pose3 localNow = replica_->poseOf(assignedRobotId_);
            const sdk::Vec3 localVel = replica_->linearVelocityOf(assignedRobotId_);
            const sdk::Vec3 localAngVel = replica_->angularVelocityOf(assignedRobotId_);

            const OwnPoseRecord* matched = nullptr;
            if (rw.lastProcessedClientSeq != 0) {
                for (auto it = ownPoseHistory_.rbegin(); it != ownPoseHistory_.rend(); ++it) {
                    if (it->seq16 == rw.lastProcessedClientSeq) {
                        matched = &(*it);
                        break;
                    }
                }
            }

            if (matched != nullptr) {
                const sdk::Vec3 errPos{rw.pose.position.x - matched->pose.position.x,
                                       rw.pose.position.y - matched->pose.position.y, 0.f};
                const float errYaw = static_cast<float>(sdk::wrapAngleRad(
                    static_cast<double>(rw.pose.rotation.yaw()) - static_cast<double>(matched->pose.rotation.yaw())));
                Pose3 corrected = localNow;
                corrected.position.x += errPos.x;
                corrected.position.y += errPos.y;
                if (std::abs(errYaw) > 1e-5f) {
                    corrected.rotation = (Quat::fromYaw(errYaw) * localNow.rotation).normalized();
                }

                core::match::ReconcileParams p = opts_.ownReconcile;
                if (opts_.role == ClientRole::EmulatorPlayer) {
                    p.positionDeadbandM = std::max(p.positionDeadbandM, 0.15f);
                    p.yawDeadbandRad = std::max(p.yawDeadbandRad, 0.175f);  // ~10 deg
                    p.positionBlendAlpha = 0.25f;
                    p.velocityBlendAlpha = 0.0f;  // never yank client-authoritative velocity during blend
                    p.positionSnapThresholdM = std::max(p.positionSnapThresholdM, 0.75f);
                } else {
                    p.positionDeadbandM = std::max(p.positionDeadbandM, 0.08f);
                    p.yawDeadbandRad = std::max(p.yawDeadbandRad, 0.09f);  // ~5 deg
                    p.positionBlendAlpha = 0.30f;
                    p.velocityBlendAlpha = 0.05f;
                    p.positionSnapThresholdM = std::max(p.positionSnapThresholdM, 0.65f);
                }
                const auto res = replica_->reconcileRobot(rw.robotId, corrected, localVel, localAngVel, p);
                metrics_.lastOwnErrorM = res.positionErrorM;
                metrics_.maxOwnErrorM = std::max(metrics_.maxOwnErrorM, res.positionErrorM);
                if (res.snapped) ++metrics_.ownSnaps;
                if (res.blended) ++metrics_.ownBlends;
            } else {
                // Before the first client frame echoes back, only correct large start/reset mismatches.
                const float dist = sdk::length(
                    sdk::Vec3{rw.pose.position.x - localNow.position.x, rw.pose.position.y - localNow.position.y, 0.f});
                if (dist > 0.65f) {
                    const auto res = replica_->reconcileRobot(rw.robotId, rw.pose, rw.linearVelocity,
                                                              rw.angularVelocity, opts_.ownReconcile);
                    metrics_.lastOwnErrorM = res.positionErrorM;
                    metrics_.maxOwnErrorM = std::max(metrics_.maxOwnErrorM, res.positionErrorM);
                    if (res.snapped) ++metrics_.ownSnaps;
                    if (res.blended) ++metrics_.ownBlends;
                }
            }
        } else {
            // Remote robots in the client replica are steered smoothly via traction-limited forces inside
            // stepOnce() so we never teleport a remote robot into our own robot's collider (which causes
            // explosive Baumgarte bounce). Still sync mechanism positions and snap when far away & clear.
            const Pose3 localOwn = replica_->poseOf(assignedRobotId_);
            const float distToOwn = std::hypot(target.position.x - localOwn.position.x,
                                               target.position.y - localOwn.position.y);
            if (distToOwn > 1.35f) {
                (void)replica_->reconcileRobot(rw.robotId, target, rw.linearVelocity, rw.angularVelocity,
                                               opts_.remoteReconcile);
            }
            replica_->applyReplicatedMechanismPositions(rw.robotId, rw.mechanismPositions);
        }
    }
}

void MultiplayerClient::handleEntityChunk(const WorldEntityChunkMsg& chunk) {
    interpolator_.pushEntityChunk(chunk);
    const auto stale = interpolator_.pruneStaleEntities();
    if (!replica_) return;

    if (!chunk.despawnedIds.empty()) {
        replica_->despawnEntities(chunk.despawnedIds);
    }
    if (!stale.empty()) {
        replica_->despawnEntities(stale);
    }

    // Forward-extrapolate moving game pieces by estimated one-way latency so client physics is never
    // yanked backwards in time on every 50 Hz snapshot.
    const float extrapS = static_cast<float>(std::clamp<std::int64_t>(clockSync_.oneWayLatencyUs(), 0, 80'000)) * 1e-6f;
    constexpr float kGravityMps2 = 9.81f;
    constexpr float kFloorMinZM = 0.075f;

    std::vector<ReplicatedEntity> auth;
    auth.reserve(chunk.entities.size());
    for (const EntityStateWire& e : chunk.entities) {
        sdk::Vec3 pos = e.position;
        sdk::Vec3 vel = e.velocity;
        if (!e.sleeping && extrapS > 0.f) {
            pos = pos + vel * extrapS;
            if (pos.z > kFloorMinZM + 0.02f || std::abs(vel.z) > 0.15f) {
                pos.z -= 0.5f * kGravityMps2 * extrapS * extrapS;
                vel.z -= kGravityMps2 * extrapS;
            }
            if (pos.z < kFloorMinZM) pos.z = kFloorMinZM;
        }
        auth.push_back({e.id, e.group, pos, vel, e.sleeping});
    }
    if (!auth.empty() || chunk.completeSweep) {
        replica_->reconcileEntities(auth, chunk.completeSweep, 0.30f, 0.45f);
    }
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
                req.robotConfigJson = encodeRobotJson(opts_.robotConfig);
                if (opts_.role == ClientRole::SimplifiedPlayer) {
                    req.manualInputMapJson = encodeInputMapJson(opts_.inputMap);
                }
            }
            if (auto st = link_->sendToHost(req); !st) {
                state_ = ClientSessionState::Rejected;
                statusDetail_ = "Failed to send join request: " + st.error().message;
            }
            break;
        }
        case wnet::ClientInboundEvent::Kind::Disconnected:
            state_ = ClientSessionState::Disconnected;
            statusDetail_ = ev.reason.empty() ? "Disconnected" : ev.reason;
            break;
        case wnet::ClientInboundEvent::Kind::Message: {
            if (const auto* acc = std::get_if<JoinAcceptMsg>(&ev.message)) {
                handleJoinAccept(*acc);
            } else if (const auto* rej = std::get_if<JoinRejectMsg>(&ev.message)) {
                state_ = ClientSessionState::Rejected;
                statusDetail_ = rej->detail.empty() ? "Join rejected" : rej->detail;
            } else if (const auto* ros = std::get_if<RosterUpdateMsg>(&ev.message)) {
                roster_.clear();
                for (const auto& e : ros->entries) {
                    roster_.push_back({e.peerId, e.robotId, e.displayName, e.role, e.station, e.ready, e.connected, 0.0});
                    if (e.peerId == assignedPeerId_) assignedStation_ = e.station;
                }
                applyMatchPhaseLocked(static_cast<core::match::MatchPhase>(ros->matchPhase));
            } else if (const auto* sp = std::get_if<RobotSpecSyncMsg>(&ev.message)) {
                handleRobotSpecSync(*sp);
            } else if (const auto* res = std::get_if<LobbySetupResultMsg>(&ev.message)) {
                assignedStation_ = res->assignedStation;
                currentStartPose_ = res->effectiveStartPose;
                lastSetupNotice_ = res->accepted ? std::string{} : res->detail;
                if (replica_ && assignedRobotId_.valid()) {
                    (void)replica_->setRobotStation(assignedRobotId_, assignedStation_);
                    (void)replica_->setRobotStartPose(assignedRobotId_, currentStartPose_);
                }
            } else if (const auto* mc = std::get_if<MatchControlMsg>(&ev.message)) {
                applyMatchPhaseLocked(static_cast<core::match::MatchPhase>(mc->matchPhase));
                gameSpecificMessage_ = mc->gameSpecificMessage;
                redScore_ = mc->redScore;
                blueScore_ = mc->blueScore;
            } else if (const auto* cue = std::get_if<SoundCueEventMsg>(&ev.message)) {
                soundQueue_.post({cue->cueId, cue->hostSimTimeUs});
            } else if (const auto* pong = std::get_if<ClockPongMsg>(&ev.message)) {
                const auto nowUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                       wallClock_.now().time_since_epoch())
                                       .count();
                clockSync_.recordSample(pong->clientWallUs, nowUs, pong->hostWallUs, pong->hostSimTimeUs);
            } else if (const auto* coreSnap = std::get_if<WorldCoreSnapshotMsg>(&ev.message)) {
                handleCoreSnapshot(*coreSnap);
            } else if (const auto* chunk = std::get_if<WorldEntityChunkMsg>(&ev.message)) {
                handleEntityChunk(*chunk);
            }
            break;
        }
    }
}

void MultiplayerClient::streamInputsOrActuatorsLocked() {
    if (state_ != ClientSessionState::Joined || opts_.role == ClientRole::Spectator) return;

    const SimTimeUs simUs = replica_ ? replica_->clock().simTimeUs() : 0;
    if (opts_.role == ClientRole::SimplifiedPlayer) {
        ClientInputFrameMsg inp;
        inp.sequence = ++outFrameSeq_;
        inp.clientSimTimeUs = simUs;
        inp.lastReceivedSnapSeq = lastSnapSeq_;
        inp.joysticks = localJoysticks_;
        if (replica_ && assignedRobotId_.valid()) {
            ownPoseHistory_.push_back({static_cast<std::uint16_t>(inp.sequence & 0xFFFFu),
                                       replica_->poseOf(assignedRobotId_)});
            while (ownPoseHistory_.size() > 128) ownPoseHistory_.pop_front();
        }
        (void)link_->sendToHost(inp);
    } else if (opts_.role == ClientRole::EmulatorPlayer && replica_ && assignedRobotId_.valid()) {
        ClientActuatorFrameMsg act;
        act.sequence = ++outFrameSeq_;
        act.clientSimTimeUs = simUs;
        act.lastReceivedSnapSeq = lastSnapSeq_;
        // Full wpiemu_app simulates its own motors/PIDs/mechanisms locally at 200 Hz and streams
        // chassis kinematics, wheel angles, and mechanism states; the host applies them directly
        // without re-simulating motor voltages while keeping collisions, fuel, and scoring authoritative.
        act.hasLocalState = true;
        act.localPose = replica_->poseOf(assignedRobotId_);
        act.localLinearVelocity = replica_->linearVelocityOf(assignedRobotId_);
        act.localAngularVelocity = replica_->angularVelocityOf(assignedRobotId_);
        for (const sdk::WheelSample& ws : replica_->wheelsOf(assignedRobotId_)) {
            if (act.wheelSteerRad.size() >= kMaxWheelsPerRobot) break;
            act.wheelSteerRad.push_back(static_cast<float>(ws.steerAngleRad));
            act.wheelSpinRad.push_back(static_cast<float>(ws.spinAngleRad));
        }
        for (const sdk::MechanismState& ms : replica_->mechanismsOf(assignedRobotId_)) {
            if (act.mechanisms.size() >= kMaxMechanismsPerRobot) break;
            MechanismAxisStateWire wire;
            wire.mechanismId = ms.id;
            for (const sdk::NamedValue& nv : ms.values) {
                if (nv.name == sdk::value_name::kPosition) wire.position = static_cast<float>(nv.value);
                else if (nv.name == sdk::value_name::kVelocity) wire.velocity = static_cast<float>(nv.value);
                else if (nv.name == sdk::value_name::kVoltage) wire.voltageV = static_cast<float>(nv.value);
            }
            act.mechanisms.push_back(std::move(wire));
        }
        ownPoseHistory_.push_back({static_cast<std::uint16_t>(act.sequence & 0xFFFFu), act.localPose});
        while (ownPoseHistory_.size() > 128) ownPoseHistory_.pop_front();
        (void)link_->sendToHost(act);
    }
}

void MultiplayerClient::publishClientSnapshotLocked() {
    MatchSnapshotInfo minfo;
    minfo.active = (matchPhase_ != core::match::MatchPhase::Lobby && matchPhase_ != core::match::MatchPhase::Ended);
    minfo.phase = core::match::matchPhaseName(matchPhase_);
    minfo.phaseRemainingS = phaseRemainingS_;
    minfo.redScore = redScore_;
    minfo.blueScore = blueScore_;

    if (replica_) {
        // Playing client: build from local predictive replica and overlay host-authoritative scores & HUD!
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
        d.entityGroups.assign(base->entityGroups().begin(), base->entityGroups().end());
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

        // Smoothly interpolate OTHER (remote) robots from the jitter-buffered SnapshotInterpolator so they
        // glide at 144-200 FPS between 50 Hz network packets with zero tire-friction stair-stepping!
        if (interpolator_.hasSnapshot()) {
            const auto nowWallUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                       wallClock_.now().time_since_epoch())
                                       .count();
            const SimTimeUs renderHostTimeUs =
                clockSync_.synced()
                    ? std::max<SimTimeUs>(0, clockSync_.estimatedHostSimTimeUs(nowWallUs) -
                                                 interpolator_.interpolationDelayUs())
                    : interpolator_.latestCore()->hostSimTimeUs;
            WorldCoreSnapshotMsg sampled;
            if (interpolator_.sampleCore(renderHostTimeUs, sampled)) {
                const Pose3 ownPose = replica_->poseOf(assignedRobotId_);
                for (RobotSnapshot& rs : d.robots) {
                    if (rs.id == assignedRobotId_) continue;
                    for (const RobotStateWire& rw : sampled.robots) {
                        if (rw.robotId != rs.id) continue;
                        // During bumper-to-bumper contact with our own robot, render the replica's Box3D
                        // non-penetrating pose; when separated, render the smooth interpolated host pose.
                        const float distToOwn = std::hypot(rs.chassis.pose.position.x - ownPose.position.x,
                                                           rs.chassis.pose.position.y - ownPose.position.y);
                        if (distToOwn > 1.25f) {
                            rs.chassis.pose = rw.pose;
                            rs.chassis.linearVelocity = rw.linearVelocity;
                            rs.chassis.angularVelocity = rw.angularVelocity;
                        }
                        const std::size_t nw = std::min(rs.wheels.size(), rw.wheelSteerRad.size());
                        for (std::size_t i = 0; i < nw; ++i) {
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
        // Host-authoritative field-wide HUD numbers (scores, hubs, timers) overwrite local estimates,
        // while robot-local keys (this robot's own fuel storage, capacity, shots) stay owned by this robot!
        for (const HudNumberWire& hn : lastHostHud_) {
            if (replica_->gameState() && replica_->gameState()->isRobotLocalHudKey(hn.key)) continue;
            b.setHud(hn.key, hn.value);
        }
        snapshotSlot_.publish(b.build());
        return;
    }

    // Spectator: smooth interpolated snapshot from SnapshotInterpolator (zero physics simulation!)
    if (!interpolator_.hasSnapshot()) return;
    const auto nowWallUs = std::chrono::duration_cast<std::chrono::microseconds>(
                               wallClock_.now().time_since_epoch())
                               .count();
    const SimTimeUs renderHostTimeUs =
        clockSync_.synced() ? std::max<SimTimeUs>(0, clockSync_.estimatedHostSimTimeUs(nowWallUs) -
                                                         interpolator_.interpolationDelayUs())
                            : interpolator_.latestCore()->hostSimTimeUs;

    WorldCoreSnapshotMsg sampled;
    if (!interpolator_.sampleCore(renderHostTimeUs, sampled)) return;

    SnapshotBuilder b;
    SimSnapshotData& d = b.data();
    d.tick = sampled.snapshotSeq;
    d.simTimeUs = sampled.hostSimTimeUs;
    d.robotConnected = (state_ == ClientSessionState::Joined);
    d.matchInfo = minfo;

    for (const RobotStateWire& rw : sampled.robots) {
        RobotSnapshot rs;
        rs.id = rw.robotId;
        rs.displayName = knownNames_.count(rw.robotId) ? knownNames_[rw.robotId] : ("Robot " + std::to_string(rw.robotId.value));
        rs.station = rw.station;
        rs.isLocal = false;  // spectator has no local robot
        rs.connected = rw.connected;
        rs.enabled = rw.enabled;
        rs.chassis.name = rs.displayName;
        rs.chassis.pose = rw.pose;
        rs.chassis.linearVelocity = rw.linearVelocity;
        rs.chassis.angularVelocity = rw.angularVelocity;
        if (const auto it = knownSpecs_.find(rw.robotId); it != knownSpecs_.end()) rs.config = it->second;
        b.addRobot(std::move(rs));
    }

    std::vector<ReplicatedEntity> ents;
    interpolator_.sampleEntities(renderHostTimeUs, ents);
    if (!ents.empty()) {
        EntityGroupSample fuel;
        fuel.group = "fuel";
        fuel.shape = "sphere";
        fuel.radiusM = 0.075f;
        fuel.color = "#ffd000";
        fuel.positions.reserve(ents.size());
        fuel.entityIds.reserve(ents.size());
        for (const ReplicatedEntity& e : ents) {
            fuel.positions.push_back(e.position);
            fuel.entityIds.push_back(e.id);
        }
        b.addEntityGroup(std::move(fuel));
    }
    for (const HudNumberWire& hn : lastHostHud_) b.setHud(hn.key, hn.value);
    snapshotSlot_.publish(b.build());
}

void MultiplayerClient::stepOnce(bool advanceSim) {
    std::lock_guard lock(mutex_);
    std::vector<wnet::ClientInboundEvent> events;
    link_->poll(events);
    for (const auto& ev : events) handleNetEvent(ev);

    // Periodic ClockPing (2 Hz) for NTP-style RTT & host sim-time estimation
    const auto now = wallClock_.now();
    if (state_ == ClientSessionState::Joined && (now - lastPingAt_) >= std::chrono::milliseconds{500}) {
        lastPingAt_ = now;
        const auto wallUs = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();
        (void)link_->sendToHost(ClockPingMsg{++pingSeq_, wallUs});
    }

    if (replica_ && assignedRobotId_.valid() && localRobotHook_) {
        localRobotHook_(*replica_, assignedRobotId_, effectiveDriverStationLocked(), /*preTick=*/true);
    }

    if (!advanceSim) return;

    if (replica_ && assignedRobotId_.valid()) {
        // Steer remote robot physics bodies toward the host trajectory via traction-limited forces
        // (never close-range setPose teleports) so bumper-to-bumper contact stays damped and realistic.
        if (interpolator_.hasSnapshot()) {
            const auto nowWallUs = std::chrono::duration_cast<std::chrono::microseconds>(
                                       wallClock_.now().time_since_epoch())
                                       .count();
            const SimTimeUs physHostTimeUs =
                clockSync_.synced() ? std::max<SimTimeUs>(0, clockSync_.estimatedHostSimTimeUs(nowWallUs))
                                    : interpolator_.latestCore()->hostSimTimeUs;
            WorldCoreSnapshotMsg sampled;
            if (interpolator_.sampleCore(physHostTimeUs, sampled)) {
                for (const RobotStateWire& rw : sampled.robots) {
                    if (rw.robotId != assignedRobotId_ && replica_->bodyOf(rw.robotId).valid()) {
                        replica_->driveRobotTowardTarget(rw.robotId, rw.pose, rw.linearVelocity, rw.angularVelocity,
                                                         /*allowFarSnap=*/true);
                    }
                }
            }
        }

        // Update own DS state from host match phase (real-time, never paused)
        const proto::DsState ds = effectiveDriverStationLocked();
        (void)replica_->setRobotDriverStation(assignedRobotId_, ds);
        replica_->tick();
        if (localRobotHook_) localRobotHook_(*replica_, assignedRobotId_, ds, /*preTick=*/false);
    }

    ++ticksSinceStream_;
    if (ticksSinceStream_ >= 4) {  // 50 Hz input / actuator stream
        ticksSinceStream_ = 0;
        streamInputsOrActuatorsLocked();
    }

    ++ticksSinceSnapshot_;
    if (ticksSinceSnapshot_ >= 1) {  // 200 Hz UI snapshot for 144+ FPS smooth rendering (incl. spectators!)
        ticksSinceSnapshot_ = 0;
        publishClientSnapshotLocked();
    }
}

}  // namespace wpiemu::app::host
