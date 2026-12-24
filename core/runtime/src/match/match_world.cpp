#include "wpiemu/core/match/match_world.h"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <utility>

#include "wpiemu/sdk/core/units.h"

namespace wpiemu::core::match {
namespace {

using namespace wpiemu::sdk;

constexpr float kDefaultFieldLengthM = 16.541f;
constexpr float kDefaultFieldWidthM = 8.069f;

}  // namespace

RobotStartPose defaultStationStartPose(proto::AllianceStation station, const FieldFrame& frame) {
    const float length = frame.lengthM > 1.f ? frame.lengthM : kDefaultFieldLengthM;
    const float width = frame.widthM > 1.f ? frame.widthM : kDefaultFieldWidthM;
    const int num = proto::stationNumberOf(station);  // 1..3
    const bool blue = proto::allianceOf(station) == Alliance::Blue;
    const float xBlue = std::min(3.1f, length * 0.20f);
    const float x = blue ? xBlue : (length - xBlue);
    const float yFrac = (static_cast<float>(num) * 0.25f);  // 0.25, 0.50, 0.75 of field width
    const float y = blue ? (width * yFrac) : (width * (1.0f - yFrac));
    const float heading = blue ? 0.0f : kPiF;
    return RobotStartPose{x, y, heading};
}

struct ProxyBuffer {
    mutable std::mutex mutex;
    std::uint32_t activePoseEpoch = 1;
    bool hasAccepted = false;
    std::uint32_t lastSequence = 0;
    sdk::SimTimeUs lastReceiveNetUs = 0;
    RemoteOwnerStateFrame latest;

    void setPoseEpoch(std::uint32_t epoch) {
        std::lock_guard lock(mutex);
        if (epoch > activePoseEpoch) {
            activePoseEpoch = epoch;
            hasAccepted = false;
            lastSequence = 0;
            latest = RemoteOwnerStateFrame{};
        }
    }

    bool push(RemoteOwnerStateFrame frame, sdk::SimTimeUs receiveNetTimeUs) {
        std::lock_guard lock(mutex);
        if (frame.poseEpoch < activePoseEpoch) return false;
        if (hasAccepted && frame.poseEpoch == latest.poseEpoch &&
            static_cast<std::int32_t>(frame.sequence - lastSequence) <= 0) {
            return false;
        }
        hasAccepted = true;
        lastSequence = frame.sequence;
        lastReceiveNetUs = receiveNetTimeUs;
        latest = std::move(frame);
        return true;
    }

    std::uint32_t lastSeq() const {
        std::lock_guard lock(mutex);
        return hasAccepted ? lastSequence : 0;
    }

    void reset() {
        std::lock_guard lock(mutex);
        hasAccepted = false;
        lastSequence = 0;
        lastReceiveNetUs = 0;
        latest = RemoteOwnerStateFrame{};
    }
};

struct MatchWorld::RobotSlot {
    RobotId id;
    std::string displayName;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    bool isLocal = false;
    bool isProxy = false;
    bool connected = true;
    std::optional<RobotStartPose> startOverride;
    RobotStartPose resolvedStartPose;

    std::unique_ptr<runtime::RobotSimulation> sim;
    std::unique_ptr<IActuatorSource> actuatorSource;
    ProxyBuffer proxyBuffer;

    RobotActuatorOutput actuatorOut;
    bool hasOwnerKinematics = false;
    Pose3 ownerPose;
    Vec3 ownerLinearVelocity;
    SimTimeUs ownerActionNetTimeUs = 0;
};

MatchWorld::MatchWorld(MatchWorldParts& parts)
    : logger_(parts.logger != nullptr ? parts.logger : &nullLogger_),
      sounds_(parts.sounds),
      mechanismFactory_(parts.mechanisms),
      drivetrains_(parts.drivetrains),
      tireModels_(parts.tireModels),
      baselineCurrentA_(parts.baselineCurrentA),
      proxyHoldTimeoutUs_(parts.proxyHoldTimeoutUs),
      replicaMode_(parts.replicaMode),
      clock_(parts.stepUs),
      rng_(parts.seed),
      seed_(parts.seed),
      fallbackHub_(logger_) {}

MatchWorld::~MatchWorld() {
    // Destroy game state and robots before field & world (box3d requires bodies destroyed before world).
    gameState_.reset();
    slots_.clear();
    views_.clear();
    field_.reset();
    world_.reset();
}

Result<std::unique_ptr<MatchWorld>> MatchWorld::build(MatchWorldParts parts) {
    if (!parts.world) return makeError(ErrorCode::InvalidArgument, "MatchWorld needs a physics world");
    if (parts.mechanisms == nullptr) return makeError(ErrorCode::InvalidArgument, "MatchWorld needs a mechanism factory");
    if (parts.stepUs <= 0) return makeError(ErrorCode::InvalidArgument, "MatchWorld stepUs must be positive");
    std::unique_ptr<MatchWorld> mw(new MatchWorld(parts));
    if (Status s = mw->init(parts); !s) return s.error();
    return mw;
}

Status MatchWorld::init(MatchWorldParts& parts) {
    world_ = std::move(parts.world);

    if (parts.plugins != nullptr && !parts.gamePluginId.empty()) {
        module_ = parts.plugins->find(parts.gamePluginId);
        if (module_ == nullptr) {
            logger_->warn("match_world", "game plugin '" + parts.gamePluginId + "' not found; using fallback field");
        }
    }

    if (module_ != nullptr) {
        Result<std::unique_ptr<IField>> f = module_->createField(*world_);
        if (!f) return makeError(f.error().code, "plugin field: " + f.error().message);
        field_ = std::move(f).value();
        fieldFrame_ = module_->fieldFrame();
    } else if (parts.fallbackField) {
        Result<std::unique_ptr<IField>> f = parts.fallbackField(*world_);
        if (!f) return makeError(f.error().code, "default field: " + f.error().message);
        field_ = std::move(f).value();
    }

    worldCtx_ = std::make_unique<SimContext>(SimContextServices{
        *world_, clock_, fallbackHub_, *logger_, fallbackConfig_, rng_, worldDs_, BodyId{}, nullptr, nullptr, sounds_,
        this});

    if (module_ != nullptr) {
        Result<std::unique_ptr<IGameState>> gs = module_->createGameState(*worldCtx_);
        if (!gs) return makeError(gs.error().code, "plugin game state: " + gs.error().message);
        gameState_ = std::move(gs).value();
        gameState_->setReplicaMode(parts.replicaMode);
        worldCtx_->bindGameState(gameState_.get());
        gameState_->reset(*worldCtx_);
    }

    return okStatus();
}

Pose3 MatchWorld::spawnPoseFor(const RobotSlot& r) const {
    return Pose3{{r.resolvedStartPose.xM, r.resolvedStartPose.yM, r.sim->chassis().spawnPose.position.z},
                 Quat::fromYaw(r.resolvedStartPose.headingRad)};
}

std::vector<StartPosition> MatchWorld::legalStartPresets(const ChassisSpec& chassis) const {
    if (module_ != nullptr) return module_->legalStartPresets(chassis);
    return {};
}

RobotStartPose MatchWorld::defaultStartPoseFor(proto::AllianceStation station, const ChassisSpec& chassis,
                                               RobotId ignoreRobot) const {
    const Alliance alliance = proto::allianceOf(station);
    const int num = proto::stationNumberOf(station);  // 1..3
    const auto presets = legalStartPresets(chassis);
    std::vector<RobotStartPose> candidates;
    for (const StartPosition& sp : presets) {
        if (sp.alliance == alliance) candidates.push_back(sp.pose);
    }
    if (!candidates.empty()) {
        // Prefer widely separated slots (e.g. indices 0, 2, 4 when 5 presets exist) first, then any remaining free preset.
        const std::size_t n = candidates.size();
        const std::size_t preferred =
            (n >= 5) ? static_cast<std::size_t>((num - 1) * 2) : static_cast<std::size_t>(num - 1) % n;
        if (validateStartPose(alliance, candidates[preferred], chassis, ignoreRobot).ok()) {
            return candidates[preferred];
        }
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t idx = (preferred + i) % n;
            if (validateStartPose(alliance, candidates[idx], chassis, ignoreRobot).ok()) {
                return candidates[idx];
            }
        }
        return candidates[preferred];
    }
    return defaultStationStartPose(station, fieldFrame_);
}

Status MatchWorld::validateStartPose(Alliance alliance, const RobotStartPose& pose,
                                     const ChassisSpec& chassis, RobotId ignoreRobot) const {
    const Status gameCheck = module_ != nullptr
                                 ? module_->validateStartPose(alliance, pose, chassis)
                                 : validateDefaultAllianceStartPose(alliance, pose, chassis, fieldFrame_);
    if (!gameCheck) return gameCheck;

    // Ensure the robot footprint does not overlap any other robot's starting placement.
    const auto cornersA = robotFootprintCorners(pose, chassisFootprintXY(chassis));
    const float cA = std::cos(pose.headingRad), sA = std::sin(pose.headingRad);
    for (const auto& other : slots_) {
        if (!other || other->id == ignoreRobot) continue;
        const RobotStartPose& otherPose = other->resolvedStartPose;
        const auto cornersB = robotFootprintCorners(otherPose, chassisFootprintXY(other->sim->config().chassis));
        const float cB = std::cos(otherPose.headingRad), sB = std::sin(otherPose.headingRad);

        // 2D SAT across the 4 face normals of both oriented footprints (with 3 cm separation pad).
        const std::array<std::pair<float, float>, 4> axes = {{{cA, sA}, {-sA, cA}, {cB, sB}, {-sB, cB}}};
        bool separated = false;
        for (const auto& [ax, ay] : axes) {
            float minA = 1e9f, maxA = -1e9f;
            for (const Vec3& p : cornersA) {
                const float pr = p.x * ax + p.y * ay;
                minA = std::min(minA, pr);
                maxA = std::max(maxA, pr);
            }
            float minB = 1e9f, maxB = -1e9f;
            for (const Vec3& p : cornersB) {
                const float pr = p.x * ax + p.y * ay;
                minB = std::min(minB, pr);
                maxB = std::max(maxB, pr);
            }
            constexpr float kPadM = 0.03f;
            if (maxA + kPadM <= minB || maxB + kPadM <= minA) {
                separated = true;
                break;
            }
        }
        if (!separated) {
            return makeError(ErrorCode::InvalidArgument,
                             "Starting position overlaps another robot (" + other->displayName + ")");
        }
    }
    return okStatus();
}

Result<RobotId> MatchWorld::addRobot(RobotSpawnSpec spec) {
    if (slots_.size() >= kMaxRobotsPerMatch)
        return makeError(ErrorCode::InvalidArgument, "match world already has the maximum 6 robots");

    RobotId id = spec.id;
    if (!id.valid()) {
        id = RobotId{nextRobotId_++};
    } else {
        if (findSlot(id) != nullptr)
            return makeError(ErrorCode::InvalidArgument, "duplicate RobotId in MatchWorld");
        if (id.value >= nextRobotId_) nextRobotId_ = id.value + 1;
    }

    auto slot = std::make_unique<RobotSlot>();
    slot->id = id;
    slot->displayName = spec.displayName.empty() ? ("Robot " + std::to_string(id.value)) : std::move(spec.displayName);
    slot->station = spec.station;
    slot->isLocal = spec.isLocal;
    slot->isProxy = spec.isProxy;
    slot->connected = spec.connected;
    slot->startOverride = spec.startPose;
    slot->actuatorSource = std::move(spec.actuatorSource);

    runtime::RobotSimulationParts simParts;
    simParts.config = std::make_shared<RobotConfig>(std::move(spec.config));
    simParts.world = world_.get();
    simParts.clock = &clock_;
    simParts.rng = &rng_;
    simParts.mechanisms = mechanismFactory_;
    simParts.drivetrains = drivetrains_;
    simParts.tireModels = tireModels_;
    simParts.logger = logger_;
    simParts.sounds = sounds_;
    simParts.robotDirectory = this;
    simParts.gameState = gameState_.get();
    simParts.aprilTagLayout = module_ != nullptr ? module_->aprilTagLayout() : AprilTagLayout{};
    simParts.baselineCurrentA = baselineCurrentA_;
    simParts.isProxy = slot->isProxy;

    slot->proxyBuffer.setPoseEpoch(poseEpoch_);

    auto builtSim = runtime::RobotSimulation::build(std::move(simParts));
    if (!builtSim) return builtSim.error();
    slot->sim = std::move(builtSim).value();
    slot->sim->driverStation().station = slot->station;

    // Place at resolved start pose
    slot->resolvedStartPose =
        slot->startOverride ? *slot->startOverride : defaultStartPoseFor(slot->station, slot->sim->config().chassis, id);
    world_->setPose(slot->sim->chassisBody(), spawnPoseFor(*slot));

    slots_.push_back(std::move(slot));
    rebuildViews();

    if (gameState_) {
        if (const RobotView* v = find(id)) gameState_->onRobotAdded(*worldCtx_, *v);
    }
    return id;
}

bool MatchWorld::removeRobot(RobotId id) {
    const auto it = std::find_if(slots_.begin(), slots_.end(), [&](const auto& s) { return s->id == id; });
    if (it == slots_.end()) return false;
    if (gameState_) gameState_->onRobotRemoved(*worldCtx_, id);
    slots_.erase(it);
    rebuildViews();
    return true;
}

bool MatchWorld::setRobotConnected(RobotId id, bool connected) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    s->connected = connected;
    if (!connected) s->sim->driverStation().enabled = false;
    rebuildViews();
    return true;
}

bool MatchWorld::setRobotStation(RobotId id, proto::AllianceStation station) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    const bool allianceChanged = proto::allianceOf(s->station) != proto::allianceOf(station);
    s->station = station;
    s->sim->driverStation().station = station;
    if (allianceChanged && s->startOverride &&
        !validateStartPose(proto::allianceOf(station), *s->startOverride, s->sim->config().chassis, id).ok()) {
        s->startOverride.reset();
    }
    s->resolvedStartPose =
        s->startOverride ? *s->startOverride : defaultStartPoseFor(s->station, s->sim->config().chassis, id);
    if (s->sim->chassisBody().valid()) {
        world_->setPose(s->sim->chassisBody(), spawnPoseFor(*s));
        world_->setLinearVelocity(s->sim->chassisBody(), Vec3{});
        world_->setAngularVelocity(s->sim->chassisBody(), Vec3{});
    }
    rebuildViews();
    return true;
}

bool MatchWorld::setRobotStartPose(RobotId id, const std::optional<RobotStartPose>& pose) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    s->startOverride = pose;
    s->resolvedStartPose =
        s->startOverride ? *s->startOverride : defaultStartPoseFor(s->station, s->sim->config().chassis, id);
    if (s->sim->chassisBody().valid()) {
        world_->setPose(s->sim->chassisBody(), spawnPoseFor(*s));
        world_->setLinearVelocity(s->sim->chassisBody(), Vec3{});
        world_->setAngularVelocity(s->sim->chassisBody(), Vec3{});
    }
    return true;
}

RobotStartPose MatchWorld::startPoseOf(RobotId id) const {
    const RobotSlot* s = findSlot(id);
    return s ? s->resolvedStartPose : RobotStartPose{};
}

bool MatchWorld::setRobotDriverStation(RobotId id, const proto::DsState& ds) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    s->sim->driverStation() = ds;
    s->sim->driverStation().station = s->station;
    if (!s->connected) s->sim->driverStation().enabled = false;
    if (s->isLocal || slots_.size() == 1) worldDs_ = s->sim->driverStation();
    return true;
}

bool MatchWorld::setRobotActuatorSource(RobotId id, std::unique_ptr<IActuatorSource> source) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    s->actuatorSource = std::move(source);
    return true;
}

void MatchWorld::rebuildViews() {
    views_.clear();
    views_.reserve(slots_.size());
    for (const auto& s : slots_) {
        RobotView v;
        v.id = s->id;
        v.displayName = s->displayName;
        v.station = s->station;
        v.chassisBody = s->sim->chassisBody();
        v.config = &s->sim->config();
        v.mechanisms = &s->sim->mechanisms();
        v.driverStation = &s->sim->driverStation();
        v.connected = s->connected;
        v.isLocal = s->isLocal;
        v.hasOwnerKinematics = s->hasOwnerKinematics;
        v.ownerPose = s->ownerPose;
        v.ownerLinearVelocity = s->ownerLinearVelocity;
        v.actionNetTimeUs = s->hasOwnerKinematics ? s->ownerActionNetTimeUs : currentNetTimeUs_;
        views_.push_back(std::move(v));
    }
    if (const RobotView* p = primary()) {
        worldCtx_->bindChassisBody(p->chassisBody);
        worldCtx_->bindMechanisms(p->mechanisms);
    } else {
        worldCtx_->bindChassisBody(BodyId{});
        worldCtx_->bindMechanisms(nullptr);
    }
}

void MatchWorld::syncViewsKinematics() {
    const std::size_t n = std::min(slots_.size(), views_.size());
    for (std::size_t i = 0; i < n; ++i) {
        const RobotSlot& s = *slots_[i];
        RobotView& v = views_[i];
        v.connected = s.connected;
        v.hasOwnerKinematics = s.hasOwnerKinematics;
        v.ownerPose = s.ownerPose;
        v.ownerLinearVelocity = s.ownerLinearVelocity;
        v.actionNetTimeUs = s.hasOwnerKinematics ? s.ownerActionNetTimeUs : currentNetTimeUs_;
    }
}

MatchWorld::RobotSlot* MatchWorld::findSlot(RobotId id) {
    for (auto& s : slots_)
        if (s->id == id) return s.get();
    return nullptr;
}

const MatchWorld::RobotSlot* MatchWorld::findSlot(RobotId id) const {
    for (const auto& s : slots_)
        if (s->id == id) return s.get();
    return nullptr;
}

runtime::DeviceHub* MatchWorld::hubOf(RobotId id) {
    auto* s = findSlot(id);
    return s ? &s->sim->hub() : nullptr;
}
const runtime::DeviceHub* MatchWorld::hubOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? &s->sim->hub() : nullptr;
}
BodyId MatchWorld::bodyOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? s->sim->chassisBody() : BodyId{};
}
Pose3 MatchWorld::poseOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? world_->pose(s->sim->chassisBody()) : Pose3{};
}
Vec3 MatchWorld::linearVelocityOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? world_->linearVelocity(s->sim->chassisBody()) : Vec3{};
}
Vec3 MatchWorld::angularVelocityOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? world_->angularVelocity(s->sim->chassisBody()) : Vec3{};
}
const proto::DsState* MatchWorld::driverStationOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? &s->sim->driverStation() : nullptr;
}
const RobotConfig* MatchWorld::configOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? &s->sim->config() : nullptr;
}

std::vector<MechanismState> MatchWorld::mechanismsOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? s->sim->mechanismStates() : std::vector<MechanismState>{};
}

std::vector<WheelSample> MatchWorld::wheelsOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? s->sim->wheelSamples() : std::vector<WheelSample>{};
}

std::optional<VisionSetup> MatchWorld::visionSetupOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? s->sim->visionSetup() : std::nullopt;
}

bool MatchWorld::batteryBrownedOut(RobotId id) const {
    const auto* s = findSlot(id);
    return s != nullptr && s->sim->battery().brownedOut();
}

void MatchWorld::stepRobotPrePhysics(RobotSlot& r, double dt) {
    // 1. Proxy robot path (drivetrain-free dynamic body tracked smoothly from remote owner state)
    if (r.isProxy) {
        r.hasOwnerKinematics = false;
        if (!replicaMode_) {
            const auto& ds = r.sim->driverStation();
            bool hasFreshFrame = false;
            RemoteOwnerStateFrame frame;
            SimTimeUs receiveNetUs = 0;
            if (r.connected && ds.enabled && !ds.eStop) {
                std::lock_guard lock(r.proxyBuffer.mutex);
                if (r.proxyBuffer.hasAccepted &&
                    (currentNetTimeUs_ - r.proxyBuffer.lastReceiveNetUs) <= proxyHoldTimeoutUs_) {
                    hasFreshFrame = true;
                    frame = r.proxyBuffer.latest;
                    receiveNetUs = r.proxyBuffer.lastReceiveNetUs;
                }
            }
            if (hasFreshFrame) {
                Pose3 clampedPose = frame.pose;
                Vec3 clampedLinVel = frame.linearVelocity;
                Vec3 clampedAngVel = frame.angularVelocity;
                clampOwnerKinematics(clampedPose, clampedLinVel, clampedAngVel);

                r.hasOwnerKinematics = true;
                r.ownerPose = clampedPose;
                r.ownerLinearVelocity = clampedLinVel;
                r.ownerActionNetTimeUs = frame.clientNetTimeUs > 0 ? frame.clientNetTimeUs : receiveNetUs;
                if (!frame.wheelSteerRad.empty() || !frame.wheelSpinRad.empty()) {
                    r.sim->applyReplicatedWheelAngles(frame.wheelSteerRad, frame.wheelSpinRad);
                }
                for (const ReplicatedMechanismAxis& rm : frame.mechanismStates) {
                    (void)r.sim->applyReplicatedMechanismAxis(rm.id, rm.position, rm.velocity, rm.voltageV);
                }
                driveProxyTowardTarget(r.id, clampedPose, clampedLinVel, clampedAngVel, /*allowFarSnap=*/false);
            } else {
                // Disabled / disconnected / timed-out remote proxy: gently damp horizontal velocity & keep upright.
                const Pose3 cur = world_->pose(r.sim->chassisBody());
                driveProxyTowardTarget(r.id, cur, Vec3{}, Vec3{}, /*allowFarSnap=*/false);
            }
        }
        r.sim->beforePhysicsStep(dt);
        return;
    }

    // 2. Owned local robot path (identical to solo SimulationSession: full drivetrain, mechanisms, coupling)
    std::span<const WheelCommand> directWheels;
    bool forceNeutralWheels = false;
    if (r.actuatorSource) {
        const RobotActuationContext actCtx{r.sim->config(),      r.sim->driverStation(),
                                           world_->pose(r.sim->chassisBody()),
                                           r.sim->drivetrain(),  &r.sim->mechanisms(),
                                           dt,                   clock_.simTimeUs(),
                                           currentNetTimeUs_,    r.connected};
        r.actuatorOut.wheelCommands.clear();
        r.actuatorOut.slotVoltages.clear();
        r.actuatorOut.neutral = false;
        r.actuatorSource->produce(actCtx, r.actuatorOut);
        r.sim->hub().clearDirectSlotVoltages();
        if (!r.actuatorOut.neutral) {
            for (const auto& [slotAddr, volts] : r.actuatorOut.slotVoltages)
                r.sim->hub().setDirectSlotVoltage(slotAddr, volts);
            if (!r.actuatorOut.wheelCommands.empty()) directWheels = r.actuatorOut.wheelCommands;
        } else {
            forceNeutralWheels = true;
        }
    } else {
        const auto& ds = r.sim->driverStation();
        if (!r.connected || !ds.enabled || ds.eStop) forceNeutralWheels = true;
    }

    r.sim->beforePhysicsStep(dt, directWheels, forceNeutralWheels);
}

bool MatchWorld::isPoseWithinFieldBounds(const Pose3& pose) const {
    if (!finite(pose)) return false;
    const float length = fieldFrame_.lengthM > 1.f ? fieldFrame_.lengthM : kDefaultFieldLengthM;
    const float width = fieldFrame_.widthM > 1.f ? fieldFrame_.widthM : kDefaultFieldWidthM;
    return pose.position.x >= -0.5f && pose.position.x <= length + 0.5f &&
           pose.position.y >= -0.5f && pose.position.y <= width + 0.5f &&
           pose.position.z >= -0.15f && pose.position.z <= 2.5f;
}

void MatchWorld::clampOwnerKinematics(Pose3& pose, Vec3& linearVel, Vec3& angularVel) const {
    const float fieldLen = fieldFrame_.lengthM > 1.f ? fieldFrame_.lengthM : kDefaultFieldLengthM;
    const float fieldWid = fieldFrame_.widthM > 1.f ? fieldFrame_.widthM : kDefaultFieldWidthM;
    if (!finite(pose)) pose = Pose3{{fieldLen * 0.5f, fieldWid * 0.5f, 0.2f}, Quat::identity()};
    pose.position.x = std::clamp(pose.position.x, 0.25f, fieldLen - 0.25f);
    pose.position.y = std::clamp(pose.position.y, 0.25f, fieldWid - 0.25f);
    pose.position.z = std::clamp(pose.position.z, 0.04f, 1.8f);
    pose.rotation = pose.rotation.normalized();

    if (!finite(linearVel)) linearVel = Vec3{};
    constexpr float kMaxOwnerSpeedMps = 7.5f;
    const float linMag = sdk::length(linearVel);
    if (linMag > kMaxOwnerSpeedMps && linMag > 1e-4f) linearVel = linearVel * (kMaxOwnerSpeedMps / linMag);

    if (!finite(angularVel)) angularVel = Vec3{};
    constexpr float kMaxOwnerAngVelRadS = 16.0f;
    const float angMag = sdk::length(angularVel);
    if (angMag > kMaxOwnerAngVelRadS && angMag > 1e-4f) angularVel = angularVel * (kMaxOwnerAngVelRadS / angMag);
}

void MatchWorld::enforceBodySafety() {
    const float fieldLen = fieldFrame_.lengthM > 1.f ? fieldFrame_.lengthM : kDefaultFieldLengthM;
    const float fieldWid = fieldFrame_.widthM > 1.f ? fieldFrame_.widthM : kDefaultFieldWidthM;
    constexpr float kMaxBodySpeedMps = 10.0f;
    constexpr float kMaxBodyAngVelRadS = 20.0f;

    for (auto& r : slots_) {
        if (!r || !r->sim->chassisBody().valid()) continue;
        const BodyId body = r->sim->chassisBody();
        const Pose3 p = world_->pose(body);
        const Vec3 lv = world_->linearVelocity(body);
        const Vec3 av = world_->angularVelocity(body);

        if (!finite(p) || !finite(lv) || !finite(av) || !isPoseWithinFieldBounds(p)) {
            const float safeX = finite(p.position) ? std::clamp(p.position.x, 0.6f, fieldLen - 0.6f)
                                                   : r->resolvedStartPose.xM;
            const float safeY = finite(p.position) ? std::clamp(p.position.y, 0.6f, fieldWid - 0.6f)
                                                   : r->resolvedStartPose.yM;
            const float safeYaw = finite(p.rotation) ? p.rotation.yaw() : r->resolvedStartPose.headingRad;
            const Pose3 recovered{{safeX, safeY, r->sim->chassis().spawnPose.position.z}, Quat::fromYaw(safeYaw)};
            world_->setPose(body, recovered);
            world_->setLinearVelocity(body, Vec3{});
            world_->setAngularVelocity(body, Vec3{});
            safetyRecovered_.push_back(r->id);
            continue;
        }

        const float linMag = sdk::length(lv);
        if (linMag > kMaxBodySpeedMps) {
            world_->setLinearVelocity(body, lv * (kMaxBodySpeedMps / linMag));
        }
        const float angMag = sdk::length(av);
        if (angMag > kMaxBodyAngVelRadS) {
            world_->setAngularVelocity(body, av * (kMaxBodyAngVelRadS / angMag));
        }
    }
}

std::vector<RobotId> MatchWorld::takeSafetyRecoveredRobots() {
    std::vector<RobotId> out;
    out.swap(safetyRecovered_);
    return out;
}

void MatchWorld::tick() {
    const double dt = clock_.fixedStepSeconds();

    // Update worldDs_ from primary/any active robot so gameState_ sees match time & enable state.
    if (const RobotView* p = primary(); p && p->driverStation) {
        worldDs_ = *p->driverStation;
    }

    for (auto& r : slots_) stepRobotPrePhysics(*r, dt);

    world_->step(static_cast<float>(dt));
    enforceBodySafety();

    for (auto& r : slots_) r->sim->afterPhysicsStep();

    syncViewsKinematics();
    if (gameState_) gameState_->step(*worldCtx_, dt);
    if (module_ != nullptr) module_->onTick(*worldCtx_, dt);

    clock_.advance();
    for (auto& r : slots_) r->sim->samplePostPhysics(dt, clock_.simTimeUs(), gameState_.get(), r->id);
}

bool MatchWorld::buildSensorFrameFor(RobotId id, proto::SensorFrame& out, bool fullFrame) {
    RobotSlot* r = findSlot(id);
    if (!r) return false;
    const std::uint64_t tick = clock_.tickIndex() > 0 ? clock_.tickIndex() - 1 : 0;
    r->sim->fillSensorFrame(out, tick, clock_.simTimeUs(), clock_.fixedStepUs(), fullFrame);
    return true;
}

void MatchWorld::reset() {
    clock_.reset();
    rng_.seed(seed_);
    safetyRecovered_.clear();
    for (auto& r : slots_) {
        r->sim->reset(spawnPoseFor(*r));
        r->hasOwnerKinematics = false;
        if (r->actuatorSource) r->actuatorSource->reset();
        r->proxyBuffer.reset();
    }
    syncViewsKinematics();
    if (gameState_) gameState_->reset(*worldCtx_);
}

bool MatchWorld::pushRemoteOwnerState(RobotId id, RemoteOwnerStateFrame frame, SimTimeUs receiveNetTimeUs) {
    RobotSlot* r = findSlot(id);
    if (!r || !r->isProxy) return false;
    return r->proxyBuffer.push(std::move(frame), receiveNetTimeUs);
}

std::uint32_t MatchWorld::lastRemoteOwnerSequence(RobotId id) const {
    const RobotSlot* r = findSlot(id);
    return r ? r->proxyBuffer.lastSeq() : 0;
}

std::uint32_t MatchWorld::advancePoseEpoch() {
    setPoseEpoch(poseEpoch_ + 1u);
    return poseEpoch_;
}

void MatchWorld::setPoseEpoch(std::uint32_t epoch) {
    if (epoch <= poseEpoch_) return;
    poseEpoch_ = epoch;
    for (auto& r : slots_) r->proxyBuffer.setPoseEpoch(poseEpoch_);
}

std::vector<ReplicatedEntityGroupDesc> MatchWorld::replicatedEntityGroups() const {
    return gameState_ ? gameState_->replicatedEntityGroups() : std::vector<ReplicatedEntityGroupDesc>{};
}

void MatchWorld::exportEntities(std::vector<ReplicatedEntity>& out) const {
    out.clear();
    if (gameState_) gameState_->exportEntities(out);
}

void MatchWorld::applyEntities(std::span<const ReplicatedEntity> entities, bool replaceAll) {
    if (gameState_) gameState_->applyEntities(*worldCtx_, entities, replaceAll);
}

void MatchWorld::despawnEntities(std::span<const std::uint32_t> ids) {
    if (gameState_ && !ids.empty()) gameState_->despawnEntities(*worldCtx_, ids);
}

void MatchWorld::setRobotHeldPieceCount(RobotId id, std::uint16_t authoritativeCount) {
    if (gameState_ && id.valid()) gameState_->setRobotHeldPieceCount(id, authoritativeCount);
}

void MatchWorld::applyReplicatedMechanismPositions(RobotId id, std::span<const float> positions) {
    RobotSlot* r = findSlot(id);
    if (r) r->sim->applyReplicatedMechanismPositions(positions);
}

void MatchWorld::applyReplicatedWheelAngles(RobotId id, std::span<const float> steerRad,
                                            std::span<const float> spinRad) {
    RobotSlot* r = findSlot(id);
    if (r) r->sim->applyReplicatedWheelAngles(steerRad, spinRad);
}

void MatchWorld::teleportRobot(RobotId id, const Pose3& pose) {
    RobotSlot* r = findSlot(id);
    if (!r || !r->sim->chassisBody().valid() || !finite(pose)) return;
    const BodyId body = r->sim->chassisBody();
    Pose3 safe = pose;
    safe.position.z = std::max(safe.position.z, r->sim->chassis().spawnPose.position.z);
    safe.rotation = Quat::fromYaw(safe.rotation.yaw());
    world_->setPose(body, safe);
    world_->setLinearVelocity(body, Vec3{});
    world_->setAngularVelocity(body, Vec3{});
    r->sim->resetVelocityAndDrivetrain();
}

void MatchWorld::driveProxyTowardTarget(RobotId id, const Pose3& targetPose, const Vec3& targetLinearVel,
                                        const Vec3& targetAngularVel, bool allowFarSnap) {
    RobotSlot* r = findSlot(id);
    if (!r || !r->sim->chassisBody().valid() || !finite(targetPose) || !finite(targetLinearVel) ||
        !finite(targetAngularVel)) {
        return;
    }

    const BodyId body = r->sim->chassisBody();
    const Pose3 curPose = world_->pose(body);
    const Vec3 curVel = world_->linearVelocity(body);
    const Vec3 curAngVel = world_->angularVelocity(body);

    Vec3 posErr{targetPose.position.x - curPose.position.x, targetPose.position.y - curPose.position.y, 0.f};
    const float errDist = std::hypot(posErr.x, posErr.y);

    // Optional snap when very far away (e.g. lobby teleport) ONLY if target is inside field bounds
    // AND clear of every other robot so we never trigger Baumgarte depenetration explosions.
    if (allowFarSnap && errDist > 1.5f && isPoseWithinFieldBounds(targetPose)) {
        bool targetClear = true;
        for (const auto& other : slots_) {
            if (!other || other->id == id || !other->sim->chassisBody().valid()) continue;
            const Vec3 op = world_->pose(other->sim->chassisBody()).position;
            if (std::hypot(targetPose.position.x - op.x, targetPose.position.y - op.y) < 1.35f) {
                targetClear = false;
                break;
            }
        }
        if (targetClear) {
            Pose3 snapped{{targetPose.position.x, targetPose.position.y,
                           std::max(curPose.position.z, r->sim->chassis().spawnPose.position.z)},
                          Quat::fromYaw(targetPose.rotation.yaw())};
            world_->setPose(body, snapped);
            world_->setLinearVelocity(body,
                                      {std::clamp(targetLinearVel.x, -6.5f, 6.5f),
                                       std::clamp(targetLinearVel.y, -6.5f, 6.5f), 0.f});
            world_->setAngularVelocity(body, {0.f, 0.f, std::clamp(targetAngularVel.z, -12.f, 12.f)});
            return;
        }
    }

    // Never let position-lag spring error push deeper into an adjacent robot's bumper during contact.
    for (const auto& other : slots_) {
        if (!other || other->id == id || !other->sim->chassisBody().valid()) continue;
        const Vec3 op = world_->pose(other->sim->chassisBody()).position;
        const float dx = op.x - curPose.position.x;
        const float dy = op.y - curPose.position.y;
        const float d = std::hypot(dx, dy);
        if (d > 1e-4f && d < 1.15f) {
            const float nx = dx / d;
            const float ny = dy / d;
            const float into = posErr.x * nx + posErr.y * ny;
            if (into > 0.f) {
                posErr.x -= nx * into;
                posErr.y -= ny * into;
            }
        }
    }

    const float desVx = std::clamp(targetLinearVel.x + posErr.x * 4.5f, -6.5f, 6.5f);
    const float desVy = std::clamp(targetLinearVel.y + posErr.y * 4.5f, -6.5f, 6.5f);
    const float yawErr = static_cast<float>(wrapAngleRad(
        static_cast<double>(targetPose.rotation.yaw()) - static_cast<double>(curPose.rotation.yaw())));
    const float desWz = std::clamp(targetAngularVel.z + yawErr * 6.5f, -12.0f, 12.0f);

    const float mass = std::max(10.f, r->sim->chassis().baseMass.massKg);
    constexpr float kTauS = 0.030f;
    float fx = mass * (desVx - curVel.x) / kTauS;
    float fy = mass * (desVy - curVel.y) / kTauS;
    // Cap horizontal tracking force to realistic FRC carpet tire traction (~1.15 g).
    const float fMax = 1.15f * mass * 9.81f;
    const float fMag = std::hypot(fx, fy);
    if (fMag > fMax && fMag > 1e-4f) {
        const float s = fMax / fMag;
        fx *= s;
        fy *= s;
    }
    world_->applyForceToCenter(body, {fx, fy, 0.f});

    const float sx = std::max(0.3f, r->sim->config().chassis.sizeM.x);
    const float sy = std::max(0.3f, r->sim->config().chassis.sizeM.y);
    const float iz = std::max(1.5f, mass * (sx * sx + sy * sy) / 12.0f);
    const float tMax = fMax * 0.45f;
    const float tz = std::clamp(iz * (desWz - curAngVel.z) / kTauS, -tMax, tMax);

    // Upright roll/pitch spring-damper stabilization so a drivetrain-free proxy body never tips over.
    const Vec3 bodyUp = curPose.rotation.rotate({0.f, 0.f, 1.f});
    const Vec3 tiltErr = cross(bodyUp, Vec3{0.f, 0.f, 1.f});
    const float kRollPitchP = mass * 14.0f;
    const float kRollPitchD = mass * 2.5f;
    const float tx = std::clamp(tiltErr.x * kRollPitchP - curAngVel.x * kRollPitchD, -tMax, tMax);
    const float ty = std::clamp(tiltErr.y * kRollPitchP - curAngVel.y * kRollPitchD, -tMax, tMax);
    world_->applyTorque(body, {tx, ty, tz});
}

std::shared_ptr<const ISimSnapshot> MatchWorld::buildSnapshot(bool paused, const MatchSnapshotInfo& matchInfo,
                                                              RobotId focusRobot) const {
    SnapshotBuilder builder;
    SimSnapshotData& d = builder.data();
    d.tick = clock_.tickIndex();
    d.simTimeUs = clock_.simTimeUs();
    d.paused = paused;
    d.physicsStats = world_->stats();
    builder.setMatchInfo(matchInfo);

    const RobotSlot* focus = focusRobot.valid() ? findSlot(focusRobot) : nullptr;
    if (!focus) {
        for (const auto& s : slots_) {
            if (s->isLocal) {
                focus = s.get();
                break;
            }
        }
    }
    if (!focus && !slots_.empty()) focus = slots_.front().get();

    for (const auto& s : slots_) {
        RobotSnapshot rs;
        rs.id = s->id;
        rs.displayName = s->displayName;
        rs.station = s->station;
        rs.isLocal = s->isLocal;
        rs.connected = s->connected;
        const auto& ds = s->sim->driverStation();
        rs.enabled = ds.enabled && s->connected && !ds.eStop;
        rs.chassis.name = s->displayName;
        rs.chassis.pose = world_->pose(s->sim->chassisBody());
        rs.chassis.linearVelocity = world_->linearVelocity(s->sim->chassisBody());
        rs.chassis.angularVelocity = world_->angularVelocity(s->sim->chassisBody());
        rs.wheels = s->sim->wheelSamples();
        rs.mechanisms = s->sim->mechanismStates();
        rs.config = s->sim->sharedConfig();
        builder.addRobot(std::move(rs));
    }

    if (focus) {
        focus->sim->populateSnapshotFocus(builder, focus->connected);
    }

    if (gameState_) gameState_->publish(builder);
    return builder.build();
}

}  // namespace wpiemu::core::match
