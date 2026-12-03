#include "wpiemu/core/match/match_world.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "wpiemu/core/runtime/motion_link_graph.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/mechanisms/attachment.h"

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

class MatchWorld::MechanismDirectory final : public IMechanismDirectory {
public:
    MechanismDirectory(const RobotConfig& config, const MechanismFactory& factory,
                       std::vector<std::unique_ptr<IMechanism>>& instances)
        : config_(config), factory_(factory), instances_(instances) {}

    IMechanism* find(std::string_view id) override {
        for (const auto& m : instances_)
            if (m->id() == id) return m.get();
        return nullptr;
    }
    std::vector<IMechanism*> all() override {
        std::vector<IMechanism*> out;
        out.reserve(instances_.size());
        for (const auto& m : instances_) out.push_back(m.get());
        return out;
    }
    std::optional<Pose3> linkPoseInChassis(std::string_view mechanismId, std::string_view link) const override {
        return resolveLinkPoseInChassis(config_, mechanismId, link,
                                        [this](std::string_view id, std::string_view l) { return rootRelative(id, l); });
    }

private:
    std::optional<Pose3> rootRelative(std::string_view id, std::string_view link) const {
        for (const auto& m : instances_)
            if (m->id() == id) {
                if (const std::optional<Pose3> live = m->linkPose(link)) return live;
                break;
            }
        if (link == kRootLink) return Pose3{};
        if (const MechanismConfig* cfg = config_.findMechanism(id))
            if (const MechanismTemplateInfo* info = factory_.templateInfo(cfg->type))
                for (const LinkSpec& spec : info->links)
                    if (spec.name == link) return spec.local;
        return std::nullopt;
    }

    const RobotConfig& config_;
    const MechanismFactory& factory_;
    std::vector<std::unique_ptr<IMechanism>>& instances_;
};

struct MatchWorld::RobotSlot {
    RobotId id;
    std::string displayName;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    bool isLocal = false;
    bool isProxy = false;
    bool connected = true;
    std::shared_ptr<RobotConfig> config;
    std::optional<RobotStartPose> startOverride;
    RobotStartPose resolvedStartPose;

    runtime::DeviceHub hub;
    runtime::BatteryModel battery;
    proto::DsState ds;
    runtime::ChassisInfo chassis;
    std::unique_ptr<runtime::ICouplingDriver> coupling;
    std::unique_ptr<ITireModel> tire;
    std::unique_ptr<IDrivetrain> drivetrain;
    std::vector<std::unique_ptr<IMechanism>> mechanisms;
    std::unique_ptr<MechanismDirectory> mechDir;
    std::unique_ptr<SimContext> ctx;
    std::unique_ptr<runtime::VisionSystem> vision;
    std::unique_ptr<runtime::SensorSystem> sensors;
    std::unique_ptr<IActuatorSource> actuatorSource;

    std::vector<WheelCommand> wheelCommands;
    RobotActuatorOutput actuatorOut;
    std::vector<float> replicatedWheelSteer;
    std::vector<float> replicatedWheelSpin;
    bool hasOwnerKinematics = false;
    Pose3 ownerPose;
    Vec3 ownerLinearVelocity;
    SimTimeUs ownerActionNetTimeUs = 0;
    Vec3 lastVelocity;
    double lastDrivetrainCurrentA = 0.0;
    double lastMechanismCurrentA = 0.0;

    std::vector<MotionAxisBinding> motionAxes;
    std::vector<PlantState> motionStarts;
    std::vector<std::optional<std::size_t>> motionSources;
    std::vector<double> motionRatios;
    std::vector<std::size_t> motionOrder;
    std::vector<bool> motionMechanisms;
    bool motionDrivetrain = false;

    RobotSlot(ILogger* logger, const BatteryConfig& batCfg) : hub(logger), battery(batCfg) {}
};

MatchWorld::MatchWorld(MatchWorldParts& parts)
    : logger_(parts.logger != nullptr ? parts.logger : &nullLogger_),
      sounds_(parts.sounds),
      mechanismFactory_(parts.mechanisms),
      drivetrains_(parts.drivetrains),
      tireModels_(parts.tireModels),
      chassisBuilder_(std::move(parts.chassisBuilder)),
      couplingFactory_(std::move(parts.couplingFactory)),
      baselineCurrentA_(parts.baselineCurrentA),
      clock_(parts.stepUs),
      rng_(parts.seed),
      seed_(parts.seed),
      fallbackHub_(logger_) {
    if (!chassisBuilder_) chassisBuilder_ = runtime::buildReferenceChassis;
}

MatchWorld::~MatchWorld() {
    // Destroy game state and robots before field & world (box3d requires bodies destroyed before world).
    gameState_.reset();
    for (auto& slot : slots_) {
        if (slot && slot->coupling) slot->coupling->reset();
        if (slot && slot->chassis.body.valid() && world_) world_->destroyBody(slot->chassis.body);
    }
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
    return Pose3{{r.resolvedStartPose.xM, r.resolvedStartPose.yM, r.chassis.spawnPose.position.z},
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
        const auto cornersB = robotFootprintCorners(otherPose, chassisFootprintXY(other->config->chassis));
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

    auto slot = std::make_unique<RobotSlot>(logger_, spec.config.battery);
    slot->id = id;
    slot->displayName = spec.displayName.empty() ? ("Robot " + std::to_string(id.value)) : std::move(spec.displayName);
    slot->station = spec.station;
    slot->isLocal = spec.isLocal;
    slot->isProxy = spec.isProxy;
    slot->connected = spec.connected;
    slot->config = std::make_shared<RobotConfig>(std::move(spec.config));
    slot->startOverride = spec.startPose;
    slot->actuatorSource = std::move(spec.actuatorSource);
    slot->ds.station = slot->station;
    slot->hub.setBatteryVoltage(slot->battery.voltageV());

    // 1. Build chassis rigid body in the shared world
    Result<runtime::ChassisInfo> ch = chassisBuilder_(*world_, slot->config->chassis, slot->config->drivetrain.spec);
    if (!ch) return makeError(ch.error().code, "robot chassis: " + ch.error().message);
    slot->chassis = ch.value();

    if (!slot->isProxy && couplingFactory_) {
        slot->coupling = couplingFactory_();
        if (slot->coupling) slot->coupling->bind(*world_, slot->chassis.body, slot->chassis.baseMass);
    }

    slot->ctx = std::make_unique<SimContext>(SimContextServices{
        *world_, clock_, slot->hub, *logger_, *slot->config, rng_, slot->ds, slot->chassis.body, nullptr,
        slot->coupling ? &slot->coupling->service() : nullptr, sounds_, this});
    if (gameState_) slot->ctx->bindGameState(gameState_.get());

    // 2. Drivetrain (owned local robots ONLY — remote proxies never run local 0 V braking tires!)
    if (!slot->isProxy && !slot->config->drivetrain.spec.wheels.empty()) {
        if (drivetrains_ == nullptr || tireModels_ == nullptr) {
            world_->destroyBody(slot->chassis.body);
            return makeError(ErrorCode::InvalidArgument, "drivetrain and tire model registries are required");
        }
        Result<std::unique_ptr<ITireModel>> tire = tireModels_->create(slot->config->drivetrain.spec.tireModel);
        if (!tire) {
            world_->destroyBody(slot->chassis.body);
            return makeError(tire.error().code, "tire model: " + tire.error().message);
        }
        slot->tire = std::move(tire).value();
        const DrivetrainBuildArgs args{slot->config->drivetrain.spec, slot->config->chassis, *world_,
                                       slot->chassis.body, *slot->tire};
        Result<std::unique_ptr<IDrivetrain>> dt = drivetrains_->create(slot->config->drivetrain.spec.kind, args);
        if (!dt) {
            world_->destroyBody(slot->chassis.body);
            return makeError(dt.error().code, "drivetrain: " + dt.error().message);
        }
        slot->drivetrain = std::move(dt).value();
        slot->wheelCommands.assign(slot->config->drivetrain.spec.wheels.size(), WheelCommand{});
    } else if (slot->isProxy) {
        const std::size_t nw = slot->config->drivetrain.spec.wheels.size();
        slot->replicatedWheelSteer.assign(nw, 0.f);
        slot->replicatedWheelSpin.assign(nw, 0.f);
    }
    if (slot->coupling) slot->coupling->attachDrivetrain(slot->drivetrain.get());

    // 3. Slots & persisted mappings
    if (slot->drivetrain) slot->hub.declareSlots(slot_owner::kDrivetrain, slot->drivetrain->slotSpecs());
    slot->hub.declareSlots(slot_owner::kRobot, robotSlotSpecs());
    for (const SensorConfig& s : slot->config->sensors)
        if (!s.id.empty()) slot->hub.declareSlots(s.id, {sensorSlotSpec(s.kind)});
    for (MechanismConfig& m : slot->config->mechanisms)
        if (const MechanismTemplateInfo* info = mechanismFactory_->templateInfo(m.type)) {
            applyDefaults(info->properties, m.properties);
            slot->hub.declareSlots(m.id, mechanismFactory_->slotSpecsFor(m.type, m.properties));
        }
    if (!slot->isProxy) (void)slot->hub.loadMappings(slot->config->allMappings());

    // 4. Mechanisms & motion links (for proxies, gracefully skip unknown/malformed templates so robots never fail to spawn)
    slot->mechDir = std::make_unique<MechanismDirectory>(*slot->config, *mechanismFactory_, slot->mechanisms);
    slot->ctx->bindMechanisms(slot->mechDir.get());
    for (const MechanismConfig& m : slot->config->mechanisms) {
        Result<std::unique_ptr<IMechanism>> mech = mechanismFactory_->create(m.type, MechanismBuildContext{m, *slot->ctx});
        if (!mech) {
            if (slot->isProxy) {
                logger_->warn("match_world", "skipping remote proxy mechanism '" + m.id + "': " + mech.error().message);
                continue;
            }
            world_->destroyBody(slot->chassis.body);
            return makeError(mech.error().code, "mechanism '" + m.id + "': " + mech.error().message);
        }
        slot->mechanisms.push_back(std::move(mech).value());
    }
    if (!slot->isProxy && !slot->config->motionLinks.empty()) {
        Result<runtime::MotionLinkGraph> graph =
            runtime::MotionLinkGraph::build(*slot->config, slot->drivetrain.get(), slot->mechanisms);
        if (!graph) {
            world_->destroyBody(slot->chassis.body);
            return graph.error();
        }
        slot->motionAxes = std::move(graph.value().axes);
        slot->motionStarts = std::move(graph.value().starts);
        slot->motionSources = std::move(graph.value().sources);
        slot->motionRatios = std::move(graph.value().ratios);
        slot->motionOrder = std::move(graph.value().order);
        slot->motionMechanisms = std::move(graph.value().mechanismHasAxes);
        slot->motionDrivetrain = graph.value().drivetrainHasAxes;
    }

    if (!slot->isProxy) {
        slot->vision = std::make_unique<runtime::VisionSystem>(
            *slot->config, module_ != nullptr ? module_->aprilTagLayout() : AprilTagLayout{});
        slot->sensors = std::make_unique<runtime::SensorSystem>(*slot->config);
    }

    // 5. Place at resolved start pose
    slot->resolvedStartPose =
        slot->startOverride ? *slot->startOverride : defaultStartPoseFor(slot->station, slot->config->chassis, id);
    world_->setPose(slot->chassis.body, spawnPoseFor(*slot));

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
    if ((*it)->coupling) (*it)->coupling->reset();
    if ((*it)->chassis.body.valid()) world_->destroyBody((*it)->chassis.body);
    slots_.erase(it);
    rebuildViews();
    return true;
}

bool MatchWorld::setRobotConnected(RobotId id, bool connected) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    s->connected = connected;
    if (!connected) s->ds.enabled = false;
    rebuildViews();
    return true;
}

bool MatchWorld::setRobotStation(RobotId id, proto::AllianceStation station) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    const bool allianceChanged = proto::allianceOf(s->station) != proto::allianceOf(station);
    s->station = station;
    s->ds.station = station;
    if (allianceChanged && s->startOverride &&
        !validateStartPose(proto::allianceOf(station), *s->startOverride, s->config->chassis, id).ok()) {
        s->startOverride.reset();
    }
    s->resolvedStartPose = s->startOverride ? *s->startOverride : defaultStartPoseFor(s->station, s->config->chassis, id);
    if (s->chassis.body.valid()) {
        world_->setPose(s->chassis.body, spawnPoseFor(*s));
        world_->setLinearVelocity(s->chassis.body, Vec3{});
        world_->setAngularVelocity(s->chassis.body, Vec3{});
    }
    rebuildViews();
    return true;
}

bool MatchWorld::setRobotStartPose(RobotId id, const std::optional<RobotStartPose>& pose) {
    RobotSlot* s = findSlot(id);
    if (!s) return false;
    s->startOverride = pose;
    s->resolvedStartPose = s->startOverride ? *s->startOverride : defaultStartPoseFor(s->station, s->config->chassis, id);
    if (s->chassis.body.valid()) {
        world_->setPose(s->chassis.body, spawnPoseFor(*s));
        world_->setLinearVelocity(s->chassis.body, Vec3{});
        world_->setAngularVelocity(s->chassis.body, Vec3{});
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
    s->ds = ds;
    s->ds.station = s->station;
    if (!s->connected) s->ds.enabled = false;
    if (s->isLocal || slots_.size() == 1) worldDs_ = s->ds;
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
        v.chassisBody = s->chassis.body;
        v.config = s->config.get();
        v.mechanisms = s->mechDir.get();
        v.driverStation = &s->ds;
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
    return s ? &s->hub : nullptr;
}
const runtime::DeviceHub* MatchWorld::hubOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? &s->hub : nullptr;
}
BodyId MatchWorld::bodyOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? s->chassis.body : BodyId{};
}
Pose3 MatchWorld::poseOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? world_->pose(s->chassis.body) : Pose3{};
}
Vec3 MatchWorld::linearVelocityOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? world_->linearVelocity(s->chassis.body) : Vec3{};
}
Vec3 MatchWorld::angularVelocityOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? world_->angularVelocity(s->chassis.body) : Vec3{};
}
const proto::DsState* MatchWorld::driverStationOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? &s->ds : nullptr;
}
const RobotConfig* MatchWorld::configOf(RobotId id) const {
    const auto* s = findSlot(id);
    return s ? s->config.get() : nullptr;
}

std::vector<MechanismState> MatchWorld::mechanismsOf(RobotId id) const {
    std::vector<MechanismState> out;
    const auto* s = findSlot(id);
    if (!s) return out;
    out.reserve(s->mechanisms.size());
    for (const auto& m : s->mechanisms) out.push_back(m->state());
    return out;
}

std::vector<WheelSample> MatchWorld::wheelsOf(RobotId id) const {
    std::vector<WheelSample> out;
    const auto* s = findSlot(id);
    if (!s || !s->config) return out;
    const auto& wheels = s->config->drivetrain.spec.wheels;
    if (s->isProxy || !s->drivetrain) {
        // Remote proxies never simulate local wheel contact; mark airborne = true so RobotRig
        // always renders wheels at their chassis-local hubs rotated by replicated steer/spin angles.
        out.reserve(wheels.size());
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            WheelSample w;
            w.name = wheels[i].name;
            w.airborne = true;
            w.steerAngleRad =
                i < s->replicatedWheelSteer.size() ? static_cast<double>(s->replicatedWheelSteer[i]) : 0.0;
            w.spinAngleRad =
                i < s->replicatedWheelSpin.size() ? static_cast<double>(s->replicatedWheelSpin[i]) : 0.0;
            out.push_back(std::move(w));
        }
        return out;
    }
    const auto states = s->drivetrain->wheelStates();
    out.reserve(std::min(wheels.size(), states.size()));
    for (std::size_t i = 0; i < wheels.size() && i < states.size(); ++i) {
        WheelSample w;
        w.name = wheels[i].name;
        w.contactPoint = states[i].contactPoint;
        w.steerAngleRad = states[i].steerAngleRad;
        w.spinAngleRad = states[i].driveWheelAngleRad;
        w.normalLoadN = states[i].normalLoadN;
        w.slipRatio = states[i].slipRatio;
        w.slipAngleTan = states[i].slipAngleTan;
        w.airborne = states[i].airborne;
        w.driveMotorCurrentA = states[i].driveMotorCurrentA;
        w.steerMotorCurrentA = states[i].steerMotorCurrentA;
        w.force = states[i].force;
        out.push_back(std::move(w));
    }
    return out;
}

std::optional<VisionSetup> MatchWorld::visionSetupOf(RobotId id) const {
    const auto* s = findSlot(id);
    if (!s || !s->vision) return std::nullopt;
    return s->vision->setup();
}

bool MatchWorld::batteryBrownedOut(RobotId id) const {
    const auto* s = findSlot(id);
    return s != nullptr && s->battery.brownedOut();
}

void MatchWorld::stepRobotPrePhysics(RobotSlot& r, double dt) {
    // 1. Proxy robot path (drivetrain-free dynamic body tracked smoothly from remote owner state)
    if (r.isProxy) {
        r.hasOwnerKinematics = false;
        if (r.actuatorSource) {
            const RobotActuationContext actCtx{*r.config,          r.ds,           world_->pose(r.chassis.body),
                                               nullptr,            r.mechDir.get(), dt,
                                               clock_.simTimeUs(), currentNetTimeUs_, r.connected};
            r.actuatorOut.wheelCommands.clear();
            r.actuatorOut.slotVoltages.clear();
            r.actuatorOut.hasOwnerState = false;
            r.actuatorOut.wheelSteerRad.clear();
            r.actuatorOut.wheelSpinRad.clear();
            r.actuatorOut.mechanismStates.clear();
            r.actuatorOut.neutral = false;
            r.actuatorSource->produce(actCtx, r.actuatorOut);

            if (!r.actuatorOut.neutral && r.actuatorOut.hasOwnerState && r.connected && r.ds.enabled && !r.ds.eStop) {
                Pose3 clampedPose = r.actuatorOut.ownerPose;
                Vec3 clampedLinVel = r.actuatorOut.ownerLinearVelocity;
                Vec3 clampedAngVel = r.actuatorOut.ownerAngularVelocity;
                clampOwnerKinematics(clampedPose, clampedLinVel, clampedAngVel);

                r.hasOwnerKinematics = true;
                r.ownerPose = clampedPose;
                r.ownerLinearVelocity = clampedLinVel;
                r.ownerActionNetTimeUs = r.actuatorOut.ownerActionNetTimeUs;
                if (!r.actuatorOut.wheelSteerRad.empty()) r.replicatedWheelSteer = r.actuatorOut.wheelSteerRad;
                if (!r.actuatorOut.wheelSpinRad.empty()) r.replicatedWheelSpin = r.actuatorOut.wheelSpinRad;

                for (const ReplicatedMechanismAxis& rm : r.actuatorOut.mechanismStates) {
                    for (auto& m : r.mechanisms) {
                        if (m->id() == rm.id) {
                            (void)m->applyReplicatedAxisState(rm.position, rm.velocity, rm.voltageV);
                            break;
                        }
                    }
                }
                driveProxyTowardTarget(r.id, clampedPose, clampedLinVel, clampedAngVel, /*allowFarSnap=*/false);
            } else {
                // Disabled / disconnected / timed-out remote proxy: gently damp horizontal velocity & keep upright.
                const Pose3 cur = world_->pose(r.chassis.body);
                driveProxyTowardTarget(r.id, cur, Vec3{}, Vec3{}, /*allowFarSnap=*/false);
            }
        }
        r.lastMechanismCurrentA = 0.0;
        r.lastDrivetrainCurrentA = 0.0;
        return;
    }

    // 2. Owned local robot path (identical to solo SimulationSession: full drivetrain, mechanisms, coupling)
    bool useDirectWheels = false;
    if (r.actuatorSource) {
        const RobotActuationContext actCtx{*r.config,          r.ds,           world_->pose(r.chassis.body),
                                           r.drivetrain.get(), r.mechDir.get(), dt,
                                           clock_.simTimeUs(), currentNetTimeUs_, r.connected};
        r.actuatorOut.wheelCommands.clear();
        r.actuatorOut.slotVoltages.clear();
        r.actuatorOut.hasOwnerState = false;
        r.actuatorOut.wheelSteerRad.clear();
        r.actuatorOut.wheelSpinRad.clear();
        r.actuatorOut.mechanismStates.clear();
        r.actuatorOut.neutral = false;
        r.actuatorSource->produce(actCtx, r.actuatorOut);
        r.hub.clearDirectSlotVoltages();
        if (!r.actuatorOut.neutral) {
            for (const auto& [slotAddr, volts] : r.actuatorOut.slotVoltages)
                r.hub.setDirectSlotVoltage(slotAddr, volts);
            if (!r.actuatorOut.wheelCommands.empty()) useDirectWheels = true;
        } else if (r.drivetrain) {
            r.wheelCommands.assign(r.drivetrain->spec().wheels.size(), WheelCommand{});
            useDirectWheels = true;
        }
    }

    double mechanismCurrentA = 0.0;
    if (!r.motionOrder.empty()) {
        if (r.motionDrivetrain && r.drivetrain) r.drivetrain->prepareMotionStep(static_cast<float>(dt));
        for (const auto i : r.motionOrder) {
            std::optional<PlantState> motion;
            if (const auto source = r.motionSources[i]) {
                motion = linkedMotion(r.motionAxes[*source].state(), r.motionStarts[*source], r.motionStarts[i],
                                      r.motionRatios[i]);
                if (!std::isfinite(motion->position) || !std::isfinite(motion->velocity))
                    motion = PlantState{r.motionAxes[i].state().position, 0.0};
            }
            r.motionAxes[i].advance(*r.ctx, dt, motion);
        }
    }
    for (std::size_t i = 0; i < r.mechanisms.size(); ++i) {
        if (!r.motionMechanisms.empty() && r.motionMechanisms[i]) r.mechanisms[i]->finishMotionTick(*r.ctx, dt);
        else r.mechanisms[i]->tick(*r.ctx, dt);
        mechanismCurrentA += std::max(0.0, r.mechanisms[i]->batteryCurrentA());
    }

    double drivetrainCurrentA = 0.0;
    if (r.drivetrain) {
        const auto& wheels = r.drivetrain->spec().wheels;
        if (useDirectWheels && r.actuatorOut.wheelCommands.size() == wheels.size()) {
            r.wheelCommands = r.actuatorOut.wheelCommands;
        } else if (!useDirectWheels) {
            r.wheelCommands.resize(wheels.size());
            if (!r.connected || !r.ds.enabled || r.ds.eStop) {
                for (WheelCommand& wc : r.wheelCommands) wc = WheelCommand{};
            } else {
                for (std::size_t i = 0; i < wheels.size(); ++i)
                    r.wheelCommands[i] = wheelCommandFromHub(r.hub, wheels[i]);
            }
        }
        if (!r.motionDrivetrain) r.drivetrain->step(r.wheelCommands, static_cast<float>(dt));

        const auto states = r.drivetrain->wheelStates();
        for (std::size_t i = 0; i < wheels.size() && i < states.size(); ++i) {
            const WheelSpec& w = wheels[i];
            const WheelState& st = states[i];
            drivetrainCurrentA += std::abs(st.driveMotorCurrentA) + std::abs(st.steerMotorCurrentA);
            MotorFeedback drive;
            drive.shaftPositionRad = st.driveWheelAngleRad;
            drive.shaftVelocityRadPerS = st.driveWheelOmegaRadPerSec;
            for (int m = 0; m < std::clamp(w.driveMotorCount, 1, kMaxMotorsPerAxis); ++m)
                r.hub.writeMotorFeedback({slot_owner::kDrivetrain, driveSlotName(w.name, m)}, drive);
            const SlotAddress steerSlot{slot_owner::kDrivetrain, steerSlotName(w.name)};
            if (r.hub.isDeclared(steerSlot)) {
                MotorFeedback steer;
                steer.shaftPositionRad = st.steerAngleRad;
                steer.shaftVelocityRadPerS = st.steerOmegaRadPerSec;
                r.hub.writeMotorFeedback(steerSlot, steer);
                r.hub.writeEncoder({slot_owner::kDrivetrain, steerEncoderSlotName(w.name)},
                                   {st.steerAngleRad, st.steerOmegaRadPerSec});
            }
        }
    }
    r.lastMechanismCurrentA = mechanismCurrentA;
    r.lastDrivetrainCurrentA = drivetrainCurrentA;

    if (r.coupling) r.coupling->beforeStep(*world_, r.chassis.body, r.chassis.baseMass);
}

void MatchWorld::stepRobotPostPhysics(RobotSlot& r, double dt) {
    if (r.isProxy) return;

    if (r.sensors) r.sensors->stepForRobot(r.id, gameState_.get(), r.hub);

    // IMU feedback
    const Pose3 pose = world_->pose(r.chassis.body);
    const Quat q = pose.rotation;
    ImuFeedback imu;
    imu.yawRad = q.yaw();
    imu.pitchRad = std::asin(std::clamp(2.f * (q.w * q.y - q.z * q.x), -1.f, 1.f));
    imu.rollRad = std::atan2(2.f * (q.w * q.x + q.y * q.z), 1.f - 2.f * (q.x * q.x + q.y * q.y));
    const Quat toBody = q.conjugate();
    imu.angularVelocityRadPerSec = toBody.rotate(world_->angularVelocity(r.chassis.body));
    const Vec3 v = world_->linearVelocity(r.chassis.body);
    const Vec3 accelWorld = dt > 0.0 ? (v - r.lastVelocity) / static_cast<float>(dt) : Vec3{};
    r.lastVelocity = v;
    imu.accelerationMps2 = toBody.rotate(accelWorld - r.config->sim.physics.gravity);
    r.hub.writeImu({slot_owner::kRobot, slot_owner::kRobotImuSlot}, imu);

    r.hub.setBatteryVoltage(r.battery.update(baselineCurrentA_ + r.lastMechanismCurrentA + r.lastDrivetrainCurrentA));
    if (r.vision) r.vision->step(clock_.simTimeUs(), pose, r.mechDir.get(), rng_);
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
        if (!r || !r->chassis.body.valid()) continue;
        const Pose3 p = world_->pose(r->chassis.body);
        const Vec3 lv = world_->linearVelocity(r->chassis.body);
        const Vec3 av = world_->angularVelocity(r->chassis.body);

        if (!finite(p) || !finite(lv) || !finite(av) || !isPoseWithinFieldBounds(p)) {
            const float safeX = finite(p.position) ? std::clamp(p.position.x, 0.6f, fieldLen - 0.6f)
                                                   : r->resolvedStartPose.xM;
            const float safeY = finite(p.position) ? std::clamp(p.position.y, 0.6f, fieldWid - 0.6f)
                                                   : r->resolvedStartPose.yM;
            const float safeYaw = finite(p.rotation) ? p.rotation.yaw() : r->resolvedStartPose.headingRad;
            const Pose3 recovered{{safeX, safeY, r->chassis.spawnPose.position.z}, Quat::fromYaw(safeYaw)};
            world_->setPose(r->chassis.body, recovered);
            world_->setLinearVelocity(r->chassis.body, Vec3{});
            world_->setAngularVelocity(r->chassis.body, Vec3{});
            safetyRecovered_.push_back(r->id);
            continue;
        }

        const float linMag = sdk::length(lv);
        if (linMag > kMaxBodySpeedMps) {
            world_->setLinearVelocity(r->chassis.body, lv * (kMaxBodySpeedMps / linMag));
        }
        const float angMag = sdk::length(av);
        if (angMag > kMaxBodyAngVelRadS) {
            world_->setAngularVelocity(r->chassis.body, av * (kMaxBodyAngVelRadS / angMag));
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

    for (auto& r : slots_)
        if (r->coupling) r->coupling->afterStep();

    syncViewsKinematics();
    if (gameState_) gameState_->step(*worldCtx_, dt);
    if (module_ != nullptr) module_->onTick(*worldCtx_, dt);

    clock_.advance();
    for (auto& r : slots_) stepRobotPostPhysics(*r, dt);
}

bool MatchWorld::buildSensorFrameFor(RobotId id, proto::SensorFrame& out, bool fullFrame) {
    RobotSlot* r = findSlot(id);
    if (!r) return false;
    out.tick = clock_.tickIndex() > 0 ? clock_.tickIndex() - 1 : 0;
    out.simTimeUs = clock_.simTimeUs();
    out.stepUs = static_cast<std::uint32_t>(clock_.fixedStepUs());
    out.batteryCurrentA = r->battery.currentA();
    r->hub.buildSensorFrame(out, fullFrame);
    if (r->vision) out.vision = r->vision->collectDue(clock_.simTimeUs());
    return true;
}

void MatchWorld::reset() {
    clock_.reset();
    rng_.seed(seed_);
    safetyRecovered_.clear();
    for (auto& r : slots_) {
        r->hub.resetSignalHistory();
        const Pose3 spawn = spawnPoseFor(*r);
        world_->setPose(r->chassis.body, spawn);
        world_->setLinearVelocity(r->chassis.body, Vec3{});
        world_->setAngularVelocity(r->chassis.body, Vec3{});
        world_->setMassProperties(r->chassis.body, r->chassis.baseMass);
        if (r->coupling) r->coupling->reset();
        if (r->drivetrain) r->drivetrain->reset();
        for (auto& m : r->mechanisms) m->reset();
        for (std::size_t i = 0; i < r->motionAxes.size(); ++i) r->motionStarts[i] = r->motionAxes[i].state();
        r->battery.reset();
        r->hub.setBatteryVoltage(r->battery.voltageV());
        r->lastVelocity = Vec3{};
        r->lastDrivetrainCurrentA = 0.0;
        r->lastMechanismCurrentA = 0.0;
        r->hasOwnerKinematics = false;
        std::fill(r->replicatedWheelSteer.begin(), r->replicatedWheelSteer.end(), 0.f);
        std::fill(r->replicatedWheelSpin.begin(), r->replicatedWheelSpin.end(), 0.f);
        if (r->vision) r->vision->reset();
        if (r->actuatorSource) r->actuatorSource->reset();
    }
    syncViewsKinematics();
    if (gameState_) gameState_->reset(*worldCtx_);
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
    if (!r) return;
    const std::size_t n = std::min(r->mechanisms.size(), positions.size());
    for (std::size_t i = 0; i < n; ++i) {
        (void)r->mechanisms[i]->applyReplicatedAxisState(static_cast<double>(positions[i]), 0.0, 0.0);
    }
}

void MatchWorld::applyReplicatedWheelAngles(RobotId id, std::span<const float> steerRad,
                                            std::span<const float> spinRad) {
    RobotSlot* r = findSlot(id);
    if (!r) return;
    r->replicatedWheelSteer.assign(steerRad.begin(), steerRad.end());
    r->replicatedWheelSpin.assign(spinRad.begin(), spinRad.end());
}

void MatchWorld::teleportRobot(RobotId id, const Pose3& pose) {
    RobotSlot* r = findSlot(id);
    if (!r || !r->chassis.body.valid() || !finite(pose)) return;
    Pose3 safe = pose;
    safe.position.z = std::max(safe.position.z, r->chassis.spawnPose.position.z);
    safe.rotation = Quat::fromYaw(safe.rotation.yaw());
    world_->setPose(r->chassis.body, safe);
    world_->setLinearVelocity(r->chassis.body, Vec3{});
    world_->setAngularVelocity(r->chassis.body, Vec3{});
    r->lastVelocity = Vec3{};
    if (r->drivetrain) r->drivetrain->reset();
}

void MatchWorld::driveProxyTowardTarget(RobotId id, const Pose3& targetPose, const Vec3& targetLinearVel,
                                        const Vec3& targetAngularVel, bool allowFarSnap) {
    RobotSlot* r = findSlot(id);
    if (!r || !r->chassis.body.valid() || !finite(targetPose) || !finite(targetLinearVel) ||
        !finite(targetAngularVel)) {
        return;
    }

    const Pose3 curPose = world_->pose(r->chassis.body);
    const Vec3 curVel = world_->linearVelocity(r->chassis.body);
    const Vec3 curAngVel = world_->angularVelocity(r->chassis.body);

    Vec3 posErr{targetPose.position.x - curPose.position.x, targetPose.position.y - curPose.position.y, 0.f};
    const float errDist = std::hypot(posErr.x, posErr.y);

    // Optional snap when very far away (e.g. lobby teleport) ONLY if target is inside field bounds
    // AND clear of every other robot so we never trigger Baumgarte depenetration explosions.
    if (allowFarSnap && errDist > 1.5f && isPoseWithinFieldBounds(targetPose)) {
        bool targetClear = true;
        for (const auto& other : slots_) {
            if (!other || other->id == id || !other->chassis.body.valid()) continue;
            const Vec3 op = world_->pose(other->chassis.body).position;
            if (std::hypot(targetPose.position.x - op.x, targetPose.position.y - op.y) < 1.35f) {
                targetClear = false;
                break;
            }
        }
        if (targetClear) {
            Pose3 snapped{{targetPose.position.x, targetPose.position.y,
                           std::max(curPose.position.z, r->chassis.spawnPose.position.z)},
                          Quat::fromYaw(targetPose.rotation.yaw())};
            world_->setPose(r->chassis.body, snapped);
            world_->setLinearVelocity(r->chassis.body,
                                      {std::clamp(targetLinearVel.x, -6.5f, 6.5f),
                                       std::clamp(targetLinearVel.y, -6.5f, 6.5f), 0.f});
            world_->setAngularVelocity(r->chassis.body, {0.f, 0.f, std::clamp(targetAngularVel.z, -12.f, 12.f)});
            return;
        }
    }

    // Never let position-lag spring error push deeper into an adjacent robot's bumper during contact.
    for (const auto& other : slots_) {
        if (!other || other->id == id || !other->chassis.body.valid()) continue;
        const Vec3 op = world_->pose(other->chassis.body).position;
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

    const float mass = std::max(10.f, r->chassis.baseMass.massKg);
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
    world_->applyForceToCenter(r->chassis.body, {fx, fy, 0.f});

    const float sx = r->config ? std::max(0.3f, r->config->chassis.sizeM.x) : 0.75f;
    const float sy = r->config ? std::max(0.3f, r->config->chassis.sizeM.y) : 0.75f;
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
    world_->applyTorque(r->chassis.body, {tx, ty, tz});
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
        rs.enabled = s->ds.enabled && s->connected && !s->ds.eStop;
        rs.chassis.name = s->displayName;
        rs.chassis.pose = world_->pose(s->chassis.body);
        rs.chassis.linearVelocity = world_->linearVelocity(s->chassis.body);
        rs.chassis.angularVelocity = world_->angularVelocity(s->chassis.body);
        rs.wheels = wheelsOf(s->id);
        rs.mechanisms = mechanismsOf(s->id);
        rs.config = s->config;
        builder.addRobot(std::move(rs));
    }

    if (focus) {
        d.robotConnected = focus->connected;
        d.chassis.name = "chassis";
        d.chassis.pose = world_->pose(focus->chassis.body);
        d.chassis.linearVelocity = world_->linearVelocity(focus->chassis.body);
        d.chassis.angularVelocity = world_->angularVelocity(focus->chassis.body);
        d.wheels = wheelsOf(focus->id);
        d.mechanisms = mechanismsOf(focus->id);
        const auto devices = focus->hub.discovered();
        d.devices.assign(devices.begin(), devices.end());
        const auto hubWarnings = focus->hub.warnings();
        d.warnings.assign(hubWarnings.begin(), hubWarnings.end());
        if (focus->sensors) {
            const auto sensorWarnings = focus->sensors->warnings();
            d.warnings.insert(d.warnings.end(), sensorWarnings.begin(), sensorWarnings.end());
        }
        d.batteryVoltageV = focus->battery.voltageV();
        d.batteryCurrentA = focus->battery.currentA();
        d.drivetrainCurrentA = focus->lastDrivetrainCurrentA;
        d.mechanismCurrentA = focus->lastMechanismCurrentA;
        d.brownedOut = focus->battery.brownedOut();
        d.brownoutCount = focus->battery.brownoutCount();
        d.driverStation = focus->ds;
        if (focus->vision) focus->vision->publish(builder);
        if (focus->sensors) focus->sensors->publish(builder);
    }

    if (gameState_) gameState_->publish(builder);
    return builder.build();
}

}  // namespace wpiemu::core::match
