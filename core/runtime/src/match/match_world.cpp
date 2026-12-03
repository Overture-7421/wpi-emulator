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

Quat slerpQuat(const Quat& a, const Quat& b, float t) {
    float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    Quat target = b;
    if (dot < 0.f) {
        dot = -dot;
        target = {-b.x, -b.y, -b.z, -b.w};
    }
    Quat out{
        a.x + (target.x - a.x) * t,
        a.y + (target.y - a.y) * t,
        a.z + (target.z - a.z) * t,
        a.w + (target.w - a.w) * t,
    };
    const float len = std::sqrt(out.x * out.x + out.y * out.y + out.z * out.z + out.w * out.w);
    if (len > 1e-6f) {
        out.x /= len;
        out.y /= len;
        out.z /= len;
        out.w /= len;
    } else {
        out = Quat{};
    }
    return out;
}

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

    if (couplingFactory_) {
        slot->coupling = couplingFactory_();
        if (slot->coupling) slot->coupling->bind(*world_, slot->chassis.body, slot->chassis.baseMass);
    }

    slot->ctx = std::make_unique<SimContext>(SimContextServices{
        *world_, clock_, slot->hub, *logger_, *slot->config, rng_, slot->ds, slot->chassis.body, nullptr,
        slot->coupling ? &slot->coupling->service() : nullptr, sounds_, this});
    if (gameState_) slot->ctx->bindGameState(gameState_.get());

    // 2. Drivetrain
    if (!slot->config->drivetrain.spec.wheels.empty()) {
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
    (void)slot->hub.loadMappings(slot->config->allMappings());

    // 4. Mechanisms & motion links
    slot->mechDir = std::make_unique<MechanismDirectory>(*slot->config, *mechanismFactory_, slot->mechanisms);
    slot->ctx->bindMechanisms(slot->mechDir.get());
    for (const MechanismConfig& m : slot->config->mechanisms) {
        Result<std::unique_ptr<IMechanism>> mech = mechanismFactory_->create(m.type, MechanismBuildContext{m, *slot->ctx});
        if (!mech) {
            world_->destroyBody(slot->chassis.body);
            return makeError(mech.error().code, "mechanism '" + m.id + "': " + mech.error().message);
        }
        slot->mechanisms.push_back(std::move(mech).value());
    }
    if (!slot->config->motionLinks.empty()) {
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

    slot->vision = std::make_unique<runtime::VisionSystem>(
        *slot->config, module_ != nullptr ? module_->aprilTagLayout() : AprilTagLayout{});
    slot->sensors = std::make_unique<runtime::SensorSystem>(*slot->config);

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
    if (!s || !s->drivetrain) return out;
    const auto& wheels = s->drivetrain->spec().wheels;
    const auto states = s->drivetrain->wheelStates();
    for (std::size_t i = 0; i < wheels.size() && i < states.size(); ++i) {
        WheelSample w;
        w.name = wheels[i].name;
        w.contactPoint = states[i].contactPoint;
        w.steerAngleRad = i < s->replicatedWheelSteer.size() ? static_cast<double>(s->replicatedWheelSteer[i])
                                                             : states[i].steerAngleRad;
        w.spinAngleRad = i < s->replicatedWheelSpin.size() ? static_cast<double>(s->replicatedWheelSpin[i])
                                                           : states[i].driveWheelAngleRad;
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
    // 1. Pull external actuator source (manual brain / network stream) if attached
    bool useDirectWheels = false;
    bool useKinematicDrive = false;
    bool hasReplicatedMechs = false;
    if (r.actuatorSource) {
        const RobotActuationContext actCtx{*r.config,      r.ds,           world_->pose(r.chassis.body),
                                           r.drivetrain.get(), r.mechDir.get(), dt,
                                           clock_.simTimeUs(), r.connected};
        r.actuatorOut.wheelCommands.clear();
        r.actuatorOut.slotVoltages.clear();
        r.actuatorOut.hasKinematicTarget = false;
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
            if (r.actuatorOut.hasKinematicTarget && r.connected && r.ds.enabled && !r.ds.eStop) {
                useKinematicDrive = true;
                r.replicatedWheelSteer = r.actuatorOut.wheelSteerRad;
                r.replicatedWheelSpin = r.actuatorOut.wheelSpinRad;
            }
            if (!r.actuatorOut.mechanismStates.empty()) hasReplicatedMechs = true;
        } else if (r.drivetrain) {
            r.wheelCommands.assign(r.drivetrain->spec().wheels.size(), WheelCommand{});
            useDirectWheels = true;
        }
    }

    // 2. Mechanisms + motion links
    double mechanismCurrentA = 0.0;
    if (hasReplicatedMechs) {
        // Apply client-authoritative mechanism positions & velocities (clamped inside physical stops)
        // so closed-loop mechanisms, TorqueCurrentFOC motors, intakes, shooters, hoods & turrets match the client.
        std::vector<bool> applied(r.mechanisms.size(), false);
        for (const ReplicatedMechanismAxis& rm : r.actuatorOut.mechanismStates) {
            for (std::size_t i = 0; i < r.mechanisms.size(); ++i) {
                if (r.mechanisms[i]->id() == rm.id) {
                    if (r.mechanisms[i]->applyReplicatedAxisState(rm.position, rm.velocity, rm.voltageV)) {
                        applied[i] = true;
                    }
                    break;
                }
            }
        }
        for (std::size_t i = 0; i < r.mechanisms.size(); ++i) {
            if (!applied[i]) r.mechanisms[i]->tick(*r.ctx, dt);
            mechanismCurrentA += std::max(0.0, r.mechanisms[i]->batteryCurrentA());
        }
    } else {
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
    }

    // 3. Drivetrain (or host-physics-safe traction-limited force tracking for remote EmulatorPlayer)
    double drivetrainCurrentA = 0.0;
    if (useKinematicDrive) {
        driveRobotTowardTarget(r.id, r.actuatorOut.targetPose, r.actuatorOut.targetLinearVelocity,
                               r.actuatorOut.targetAngularVelocity, /*allowFarSnap=*/false);
    } else if (r.drivetrain) {
        r.replicatedWheelSteer.clear();
        r.replicatedWheelSpin.clear();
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
    r.sensors->stepForRobot(r.id, gameState_.get(), r.hub);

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
    r.vision->step(clock_.simTimeUs(), pose, r.mechDir.get(), rng_);
}

void MatchWorld::tick() {
    const double dt = clock_.fixedStepSeconds();

    // Update worldDs_ from primary/any active robot so gameState_ sees match time & enable state.
    if (const RobotView* p = primary(); p && p->driverStation) {
        worldDs_ = *p->driverStation;
    }

    for (auto& r : slots_) stepRobotPrePhysics(*r, dt);

    world_->step(static_cast<float>(dt));

    for (auto& r : slots_)
        if (r->coupling) r->coupling->afterStep();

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
    out.vision = r->vision->collectDue(clock_.simTimeUs());
    return true;
}

void MatchWorld::reset() {
    clock_.reset();
    rng_.seed(seed_);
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
        r->vision->reset();
        if (r->actuatorSource) r->actuatorSource->reset();
    }
    if (gameState_) gameState_->reset(*worldCtx_);
}

void MatchWorld::exportEntities(std::vector<ReplicatedEntity>& out) const {
    out.clear();
    if (gameState_) gameState_->exportEntities(out);
}

void MatchWorld::reconcileEntities(std::span<const ReplicatedEntity> authoritative, bool completeSet,
                                   float blendAlpha, float snapThresholdM) {
    if (gameState_) gameState_->reconcileEntities(*worldCtx_, authoritative, completeSet, blendAlpha, snapThresholdM);
}

void MatchWorld::despawnEntities(std::span<const std::uint32_t> ids) {
    if (gameState_ && !ids.empty()) gameState_->despawnEntities(*worldCtx_, ids);
}

void MatchWorld::reconcileRobotHeldPieces(RobotId id, std::uint16_t authoritativeCount) {
    if (gameState_ && id.valid()) gameState_->reconcileRobotHeldPieces(id, authoritativeCount);
}

void MatchWorld::applyReplicatedMechanismPositions(RobotId id, std::span<const float> positions) {
    RobotSlot* r = findSlot(id);
    if (!r) return;
    const std::size_t n = std::min(r->mechanisms.size(), positions.size());
    for (std::size_t i = 0; i < n; ++i) {
        (void)r->mechanisms[i]->applyReplicatedAxisState(static_cast<double>(positions[i]), 0.0, 0.0);
    }
}

void MatchWorld::setRobotPoseAndVelocity(RobotId id, const Pose3& pose, const Vec3& linearVel, const Vec3& angularVel) {
    RobotSlot* r = findSlot(id);
    if (!r || !r->chassis.body.valid()) return;
    world_->setPose(r->chassis.body, pose);
    world_->setLinearVelocity(r->chassis.body, linearVel);
    world_->setAngularVelocity(r->chassis.body, angularVel);
}

void MatchWorld::driveRobotTowardTarget(RobotId id, const Pose3& targetPose, const Vec3& targetLinearVel,
                                        const Vec3& targetAngularVel, bool allowFarSnap) {
    RobotSlot* r = findSlot(id);
    if (!r || !r->chassis.body.valid()) return;

    const Pose3 curPose = world_->pose(r->chassis.body);
    const Vec3 curVel = world_->linearVelocity(r->chassis.body);
    const Vec3 curAngVel = world_->angularVelocity(r->chassis.body);

    Vec3 posErr{targetPose.position.x - curPose.position.x, targetPose.position.y - curPose.position.y, 0.f};
    const float errDist = std::hypot(posErr.x, posErr.y);

    // Optional snap when very far away (e.g. lobby teleport) ONLY if target is clear of every other robot.
    if (allowFarSnap && errDist > 1.0f) {
        bool targetClear = true;
        for (const auto& other : slots_) {
            if (!other || other->id == id || !other->chassis.body.valid()) continue;
            const Vec3 op = world_->pose(other->chassis.body).position;
            if (std::hypot(targetPose.position.x - op.x, targetPose.position.y - op.y) < 1.15f) {
                targetClear = false;
                break;
            }
        }
        if (targetClear) {
            Pose3 snapped = targetPose;
            snapped.position.z = curPose.position.z;
            world_->setPose(r->chassis.body, snapped);
            world_->setLinearVelocity(r->chassis.body, {targetLinearVel.x, targetLinearVel.y, curVel.z});
            world_->setAngularVelocity(r->chassis.body, {curAngVel.x, curAngVel.y, targetAngularVel.z});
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

    const float desVx = std::clamp(targetLinearVel.x + posErr.x * 4.0f, -6.5f, 6.5f);
    const float desVy = std::clamp(targetLinearVel.y + posErr.y * 4.0f, -6.5f, 6.5f);
    const float yawErr = static_cast<float>(wrapAngleRad(
        static_cast<double>(targetPose.rotation.yaw()) - static_cast<double>(curPose.rotation.yaw())));
    const float desWz = std::clamp(targetAngularVel.z + yawErr * 6.0f, -12.0f, 12.0f);

    const float mass = std::max(10.f, r->chassis.baseMass.massKg);
    constexpr float kTauS = 0.035f;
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
    world_->applyTorque(r->chassis.body, {0.f, 0.f, tz});
}

ReconcileResult MatchWorld::reconcileRobot(RobotId id, const Pose3& targetPose, const Vec3& targetLinearVel,
                                           const Vec3& targetAngularVel, const ReconcileParams& params) {
    ReconcileResult res;
    RobotSlot* r = findSlot(id);
    if (!r || !r->chassis.body.valid()) return res;

    const Pose3 localPose = world_->pose(r->chassis.body);
    const Vec3 deltaPos = targetPose.position - localPose.position;
    res.positionErrorM = length(deltaPos);
    res.yawErrorRad = static_cast<float>(std::abs(wrapAngleRad(
        static_cast<double>(targetPose.rotation.yaw()) - static_cast<double>(localPose.rotation.yaw()))));

    if (res.positionErrorM > params.positionSnapThresholdM || res.yawErrorRad > params.yawSnapThresholdRad) {
        world_->setPose(r->chassis.body, targetPose);
        world_->setLinearVelocity(r->chassis.body, targetLinearVel);
        world_->setAngularVelocity(r->chassis.body, targetAngularVel);
        res.snapped = true;
        return res;
    }

    if (res.positionErrorM > params.positionDeadbandM || res.yawErrorRad > params.yawDeadbandRad) {
        Pose3 blended;
        blended.position = localPose.position + deltaPos * params.positionBlendAlpha;
        blended.rotation = slerpQuat(localPose.rotation, targetPose.rotation, params.positionBlendAlpha);
        world_->setPose(r->chassis.body, blended);
        const Vec3 lv = world_->linearVelocity(r->chassis.body);
        const Vec3 av = world_->angularVelocity(r->chassis.body);
        world_->setLinearVelocity(r->chassis.body, lv + (targetLinearVel - lv) * params.velocityBlendAlpha);
        world_->setAngularVelocity(r->chassis.body, av + (targetAngularVel - av) * params.velocityBlendAlpha);
        res.blended = true;
    }
    return res;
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
        const auto sensorWarnings = focus->sensors->warnings();
        d.warnings.insert(d.warnings.end(), sensorWarnings.begin(), sensorWarnings.end());
        d.batteryVoltageV = focus->battery.voltageV();
        d.batteryCurrentA = focus->battery.currentA();
        d.drivetrainCurrentA = focus->lastDrivetrainCurrentA;
        d.mechanismCurrentA = focus->lastMechanismCurrentA;
        d.brownedOut = focus->battery.brownedOut();
        d.brownoutCount = focus->battery.brownoutCount();
        d.driverStation = focus->ds;
        focus->vision->publish(builder);
        focus->sensors->publish(builder);
    }

    if (gameState_) gameState_->publish(builder);
    return builder.build();
}

}  // namespace wpiemu::core::match
