#include "wpiemu/core/runtime/robot_simulation.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "wpiemu/core/runtime/motion_link_graph.h"
#include "wpiemu/sdk/core/environment.h"
#include "wpiemu/sdk/mechanisms/attachment.h"

namespace wpiemu::core::runtime {

using namespace wpiemu::sdk;

// ---- directory ----------------------------------------------------------------------------------------------

class RobotSimulation::Directory final : public IMechanismDirectory {
public:
    Directory(const RobotConfig& config, const MechanismFactory& factory,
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
                break;  // the mechanism does not publish this link: use the template's rest pose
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

// ---- reference chassis ----------------------------------------------------------------------------------------

Result<ChassisInfo> buildReferenceChassis(IPhysicsWorld& world, const ChassisSpec& chassis,
                                          const DrivetrainSpec& drivetrain) {
    if (!(chassis.massKg > 0.f) || !(chassis.comHeightM > 0.f) || !(chassis.sizeM.x > 0.f) ||
        !(chassis.sizeM.y > 0.f) || !(chassis.sizeM.z > 0.f))
        return makeError(ErrorCode::InvalidArgument, "chassis needs positive mass, size and COM height");

    BodyDesc body;
    body.type = BodyType::Dynamic;
    body.allowSleep = false;
    body.pose = Pose3{Vec3{0.f, 0.f, chassis.comHeightM}, Quat{}};
    const BodyId id = world.createBody(body);
    if (!id.valid()) return makeError(ErrorCode::Internal, "physics world refused to create the chassis body");

    constexpr std::uint64_t kHullMask = layer::Field | layer::Fuel | layer::Robot | layer::Projectile | layer::Sensor;
    constexpr std::uint64_t kPadMask = layer::Field | layer::Fuel | layer::Robot | layer::Projectile;

    ShapeDesc hull;
    hull.geometry = BoxShape{chassis.sizeM * 0.5f};
    hull.local.position =
        Vec3{-chassis.comOffsetM.x, -chassis.comOffsetM.y, chassis.groundClearanceM + chassis.sizeM.z * 0.5f - chassis.comHeightM};
    hull.material = chassis.material;
    hull.category = layer::Robot;
    hull.mask = kHullMask;
    hull.contactEvents = true;
    if (!world.addShape(id, hull).valid()) {
        world.destroyBody(id);
        return makeError(ErrorCode::Internal, "physics world refused the chassis hull");
    }
    for (const PrimitiveSpec& p : chassis.primitives) {
        if (!p.collides) continue;
        ShapeDesc s;
        if (p.kind == PrimitiveKind::Box) s.geometry = BoxShape{p.sizeM * 0.5f};
        else s.geometry = CylinderShape{p.radiusM, p.heightM * 0.5f};
        s.local = p.local;
        s.material = chassis.material;
        s.category = layer::Robot;
        s.mask = kHullMask;
        (void)world.addShape(id, s);
    }
    for (const WheelSpec& w : drivetrain.wheels) {
        ShapeDesc pad;
        pad.geometry = SphereShape{w.radiusM};
        const float hubZ = w.positionM.z > 0.f ? w.positionM.z : w.radiusM;
        pad.local.position = Vec3{w.positionM.x, w.positionM.y, hubZ - chassis.comHeightM};
        pad.material = Material{0.f, 0.f, 0.f};  // zero friction: traction comes from the tire model (docs/reference/physics.md)
        pad.category = layer::Robot;
        pad.mask = kPadMask;
        (void)world.addShape(id, pad);
    }

    MassProperties mp;
    mp.massKg = chassis.massKg;
    mp.comLocal = Vec3{};
    const float m = chassis.massKg;
    const Vec3 s = chassis.sizeM;
    mp.inertiaDiagLocal = Vec3{m / 12.f * (s.y * s.y + s.z * s.z), m / 12.f * (s.x * s.x + s.z * s.z),
                               m / 12.f * (s.x * s.x + s.y * s.y)};
    if (chassis.inertiaDiagKgM2.x > 0.f && chassis.inertiaDiagKgM2.y > 0.f && chassis.inertiaDiagKgM2.z > 0.f)
        mp.inertiaDiagLocal = chassis.inertiaDiagKgM2;
    world.setMassProperties(id, mp);

    ChassisInfo info;
    info.body = id;
    info.baseMass = mp;
    info.spawnPose = body.pose;
    return info;
}

// ---- RobotSimulation ----------------------------------------------------------------------------------------

RobotSimulation::RobotSimulation(RobotSimulationParts& parts)
    : config_(std::move(parts.config)),
      world_(parts.world),
      clock_(parts.clock),
      rng_(parts.rng),
      factory_(parts.mechanisms),
      logger_(parts.logger != nullptr ? parts.logger : &nullLogger_),
      baselineCurrentA_(parts.baselineCurrentA),
      isProxy_(parts.isProxy),
      hub_(logger_),
      battery_(config_->battery) {
    hub_.setBatteryVoltage(battery_.voltageV());
    if (!isProxy_) {
        auto envDouble = [](const char* name) -> double {
            if (const auto v = readEnvironment(name); v && !v->empty()) {
                try {
                    const double d = std::stod(*v);
                    return std::isfinite(d) && d > 0.0 ? d : 0.0;
                } catch (...) {}
            }
            return 0.0;
        };
        imuAccelNoiseMps2_ = envDouble("WPIEMU_IMU_ACCEL_NOISE_MPS2");
        imuGyroNoiseRadPerSec_ = envDouble("WPIEMU_IMU_GYRO_NOISE_RADS");
        imuAccelLpfHz_ = envDouble("WPIEMU_IMU_ACCEL_LPF_HZ");
        const double biasSigma = envDouble("WPIEMU_IMU_ACCEL_BIAS_MPS2");
        if (biasSigma > 0.0 && rng_ != nullptr) {
            auto g = [&]() {
                const double u1 = 1.0 - rng_->nextDouble();
                const double u2 = rng_->nextDouble();
                return static_cast<float>(biasSigma * std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2));
            };
            imuAccelBiasMps2_ = {g(), g(), g()};
        }
    }
}

RobotSimulation::~RobotSimulation() {
    if (coupling_) coupling_->reset();
    sensors_.reset();
    vision_.reset();
    ctx_.reset();
    directory_.reset();
    mechanismInstances_.clear();
    drivetrain_.reset();
    tire_.reset();
    coupling_.reset();
    if (chassis_.body.valid() && world_ != nullptr) {
        world_->destroyBody(chassis_.body);
        chassis_.body = BodyId{};
    }
}

Result<std::unique_ptr<RobotSimulation>> RobotSimulation::build(RobotSimulationParts parts) {
    if (!parts.config) return makeError(ErrorCode::InvalidArgument, "RobotSimulation needs a robot config");
    if (parts.world == nullptr) return makeError(ErrorCode::InvalidArgument, "RobotSimulation needs a physics world");
    if (parts.clock == nullptr) return makeError(ErrorCode::InvalidArgument, "RobotSimulation needs a clock");
    if (parts.rng == nullptr) return makeError(ErrorCode::InvalidArgument, "RobotSimulation needs an RNG");
    if (parts.mechanisms == nullptr) return makeError(ErrorCode::InvalidArgument, "RobotSimulation needs a mechanism factory");

    std::unique_ptr<RobotSimulation> sim(new RobotSimulation(parts));
    if (Status s = sim->init(parts); !s) return s.error();
    return sim;
}

Status RobotSimulation::init(RobotSimulationParts& parts) {
    // 1. Chassis rigid body
    const ChassisBuilder builder = parts.chassisBuilder ? parts.chassisBuilder : ChassisBuilder(buildReferenceChassis);
    Result<ChassisInfo> chassis = builder(*world_, config_->chassis, config_->drivetrain.spec);
    if (!chassis) return makeError(chassis.error().code, "chassis: " + chassis.error().message);
    chassis_ = chassis.value();

    if (!isProxy_ && parts.coupling) {
        coupling_ = std::move(parts.coupling);
        coupling_->bind(*world_, chassis_.body, chassis_.baseMass);
    }

    ownsSingleRobotDir_ = (parts.robotDirectory == nullptr);
    sdk::IRobotDirectory* activeRobotDir = ownsSingleRobotDir_ ? &singleRobotDir_ : parts.robotDirectory;
    ctx_ = std::make_unique<SimContext>(SimContextServices{
        *world_, *clock_, hub_, *logger_, *config_, *rng_, ds_, chassis_.body, nullptr,
        coupling_ ? &coupling_->service() : nullptr, parts.sounds, activeRobotDir});
    if (parts.gameState != nullptr) ctx_->bindGameState(parts.gameState);

    // 2. Drivetrain (owned local robots only; remote proxies never run local 0 V braking tires)
    if (!isProxy_ && !config_->drivetrain.spec.wheels.empty()) {
        if (parts.drivetrains == nullptr || parts.tireModels == nullptr)
            return makeError(ErrorCode::InvalidArgument,
                             "the config has wheels: drivetrain and tire model registries are required");
        Result<std::unique_ptr<ITireModel>> tire = parts.tireModels->create(config_->drivetrain.spec.tireModel);
        if (!tire) return makeError(tire.error().code, "tire model: " + tire.error().message);
        tire_ = std::move(tire).value();
        const DrivetrainBuildArgs args{config_->drivetrain.spec, config_->chassis, *world_,
                                       chassis_.body,           *tire_,           config_->sim.terrainPatches};
        Result<std::unique_ptr<IDrivetrain>> dt = parts.drivetrains->create(config_->drivetrain.spec.kind, args);
        if (!dt) return makeError(dt.error().code, "drivetrain: " + dt.error().message);
        drivetrain_ = std::move(dt).value();
        wheelCommands_.assign(config_->drivetrain.spec.wheels.size(), WheelCommand{});
    } else if (isProxy_) {
        const std::size_t nw = config_->drivetrain.spec.wheels.size();
        replicatedWheelSteer_.assign(nw, 0.f);
        replicatedWheelSpin_.assign(nw, 0.f);
    }
    if (coupling_) coupling_->attachDrivetrain(drivetrain_.get());

    // 3. Slots and persisted mappings
    if (drivetrain_) hub_.declareSlots(slot_owner::kDrivetrain, drivetrain_->slotSpecs());
    hub_.declareSlots(slot_owner::kRobot, robotSlotSpecs());
    for (const SensorConfig& s : config_->sensors)
        if (!s.id.empty()) hub_.declareSlots(s.id, {sensorSlotSpec(s.kind)});
    for (MechanismConfig& m : config_->mechanisms)
        if (const MechanismTemplateInfo* info = factory_->templateInfo(m.type)) {
            applyDefaults(info->properties, m.properties);
            hub_.declareSlots(m.id, factory_->slotSpecsFor(m.type, m.properties));
        }
    if (!isProxy_) {
        if (Status s = hub_.loadMappings(config_->allMappings()); !s)
            logger_->warn("session", "some slot mappings could not be applied: " + s.error().message);
    }

    // 4. Mechanisms in config order (parents before children for a consistent link view)
    directory_ = std::make_unique<Directory>(*config_, *factory_, mechanismInstances_);
    ctx_->bindMechanisms(directory_.get());
    for (const MechanismConfig& m : config_->mechanisms) {
        Result<std::unique_ptr<IMechanism>> mech = factory_->create(m.type, MechanismBuildContext{m, *ctx_});
        if (!mech) {
            if (isProxy_) {
                logger_->warn("match_world", "skipping remote proxy mechanism '" + m.id + "': " + mech.error().message);
                continue;
            }
            return makeError(mech.error().code, "mechanism '" + m.id + "': " + mech.error().message);
        }
        mechanismInstances_.push_back(std::move(mech).value());
    }
    if (!isProxy_) {
        for (const MechanismConfig& m : config_->mechanisms)
            if (!directory_->linkPoseInChassis(m.id, kRootLink))
                warnings_.push_back({Severity::Warning, DeviceId{}, "attachment_unresolved",
                                     "mechanism '" + m.id +
                                         "' has a broken attachment chain; it is mounted on the chassis root"});
    }

    if (!isProxy_ && !config_->motionLinks.empty()) {
        Result<MotionLinkGraph> graph = MotionLinkGraph::build(*config_, drivetrain_.get(), mechanismInstances_);
        if (!graph) return graph.error();
        motionAxes_ = std::move(graph.value().axes);
        motionStarts_ = std::move(graph.value().starts);
        motionSources_ = std::move(graph.value().sources);
        motionRatios_ = std::move(graph.value().ratios);
        motionOrder_ = std::move(graph.value().order);
        motionMechanisms_ = std::move(graph.value().mechanismHasAxes);
        motionDrivetrain_ = graph.value().drivetrainHasAxes;
    }

    if (!isProxy_) {
        vision_ = std::make_unique<VisionSystem>(*config_, std::move(parts.aprilTagLayout));
        sensors_ = std::make_unique<SensorSystem>(*config_);
    }

    if (ownsSingleRobotDir_) syncSingleRobotDirectory();
    return okStatus();
}

void RobotSimulation::syncSingleRobotDirectory() {
    RobotView view;
    view.id = RobotId{1};
    view.displayName = config_->name;
    view.station = ds_.station;
    view.chassisBody = chassis_.body;
    view.config = config_.get();
    view.mechanisms = directory_.get();
    view.driverStation = &ds_;
    view.connected = true;
    view.isLocal = true;
    singleRobotDir_.set(std::move(view));
}

void RobotSimulation::setDriverStation(const proto::DsState& ds) {
    ds_ = ds;
    if (ownsSingleRobotDir_) syncSingleRobotDirectory();
}

void RobotSimulation::bindGameState(IGameState* gameState) {
    if (ctx_) ctx_->bindGameState(gameState);
}

IMechanismDirectory& RobotSimulation::mechanisms() { return *directory_; }
const IMechanismDirectory& RobotSimulation::mechanisms() const { return *directory_; }

Status RobotSimulation::bindSlot(const SlotAddress& slot, const DeviceKey& device) {
    if (MotionLinkGraph::isDrivenByMotionLink(motionAxes_, motionSources_, slot))
        return makeError(ErrorCode::InvalidArgument,
                         "This axis follows another axis. Remove its motion link before mapping a motor.");
    return hub_.bind(slot, device);
}

void RobotSimulation::stepDrivetrain(double dt, std::span<const WheelCommand> directWheelCommands,
                                     bool forceNeutralWheels, double& currentA) {
    currentA = 0.0;
    if (!drivetrain_) return;
    const auto& wheels = drivetrain_->spec().wheels;
    wheelCommands_.resize(wheels.size());
    if (!directWheelCommands.empty() && directWheelCommands.size() == wheels.size()) {
        std::copy(directWheelCommands.begin(), directWheelCommands.end(), wheelCommands_.begin());
    } else if (forceNeutralWheels) {
        std::fill(wheelCommands_.begin(), wheelCommands_.end(), WheelCommand{});
    } else {
        for (std::size_t i = 0; i < wheels.size(); ++i) wheelCommands_[i] = wheelCommandFromHub(hub_, wheels[i]);
    }
    if (!motionDrivetrain_) drivetrain_->step(wheelCommands_, static_cast<float>(dt));

    const auto states = drivetrain_->wheelStates();
    for (std::size_t i = 0; i < wheels.size() && i < states.size(); ++i) {
        const WheelSpec& w = wheels[i];
        const WheelState& st = states[i];
        currentA += std::abs(st.driveMotorCurrentA) + std::abs(st.steerMotorCurrentA);

        MotorFeedback drive;
        drive.shaftPositionRad = st.driveWheelAngleRad;
        drive.shaftVelocityRadPerS = st.driveWheelOmegaRadPerSec;
        if (isSteered(w) && w.couplingGearRatio != 0.f) {
            // Coaxial swerve bevel coupling: drive rotor sees couplingGearRatio rotations per azimuth rotation.
            const double driveGear = std::max(static_cast<double>(w.driveGearRatio), 1e-6);
            const double couplePerAzimuthRad = static_cast<double>(w.couplingGearRatio) / driveGear;
            drive.shaftPositionRad += st.steerAngleRad * couplePerAzimuthRad;
            drive.shaftVelocityRadPerS += st.steerOmegaRadPerSec * couplePerAzimuthRad;
        }
        for (int m = 0; m < std::clamp(w.driveMotorCount, 1, kMaxMotorsPerAxis); ++m)
            hub_.writeMotorFeedback({slot_owner::kDrivetrain, driveSlotName(w.name, m)}, drive);
        const SlotAddress steerSlot{slot_owner::kDrivetrain, steerSlotName(w.name)};
        if (hub_.isDeclared(steerSlot)) {  // only what the drivetrain declared: tank and mecanum have no steer slots
            MotorFeedback steer;
            steer.shaftPositionRad = st.steerAngleRad;
            steer.shaftVelocityRadPerS = st.steerOmegaRadPerSec;
            hub_.writeMotorFeedback(steerSlot, steer);
            hub_.writeEncoder({slot_owner::kDrivetrain, steerEncoderSlotName(w.name)},
                              {st.steerAngleRad, st.steerOmegaRadPerSec});
        }
    }
}

void RobotSimulation::beforePhysicsStep(double dt, std::span<const WheelCommand> directWheelCommands,
                                        bool forceNeutralWheels) {
    if (isProxy_) {
        lastMechanismCurrentA_ = 0.0;
        lastDrivetrainCurrentA_ = 0.0;
        return;
    }

    double mechanismCurrentA = 0.0;
    if (!motionOrder_.empty()) {
        if (motionDrivetrain_ && drivetrain_) drivetrain_->prepareMotionStep(static_cast<float>(dt));
        for (const auto i : motionOrder_) {
            std::optional<PlantState> motion;
            if (const auto source = motionSources_[i]) {
                motion = linkedMotion(motionAxes_[*source].state(), motionStarts_[*source], motionStarts_[i],
                                      motionRatios_[i]);
                if (!std::isfinite(motion->position) || !std::isfinite(motion->velocity)) {
                    logger_->error("motion_links",
                                   "Non-finite linked motion at " + motionAxes_[i].info.address.toString());
                    motion = PlantState{motionAxes_[i].state().position, 0.0};
                }
            }
            motionAxes_[i].advance(*ctx_, dt, motion);
        }
    }
    for (std::size_t i = 0; i < mechanismInstances_.size(); ++i) {
        const auto& m = mechanismInstances_[i];
        if (!motionMechanisms_.empty() && motionMechanisms_[i])
            m->finishMotionTick(*ctx_, dt);
        else
            m->tick(*ctx_, dt);
        mechanismCurrentA += std::max(0.0, m->batteryCurrentA());
    }
    double drivetrainCurrentA = 0.0;
    stepDrivetrain(dt, directWheelCommands, forceNeutralWheels, drivetrainCurrentA);
    lastDrivetrainCurrentA_ = drivetrainCurrentA;
    lastMechanismCurrentA_ = mechanismCurrentA;

    if (coupling_) coupling_->beforeStep(*world_, chassis_.body, chassis_.baseMass);
    if (dot(externalForceWorldN_, externalForceWorldN_) > 0.f)
        world_->applyForceToCenter(chassis_.body, externalForceWorldN_);
    if (dot(externalTorqueWorldNm_, externalTorqueWorldNm_) > 0.f)
        world_->applyTorque(chassis_.body, externalTorqueWorldNm_);
}

void RobotSimulation::afterPhysicsStep() {
    if (coupling_) coupling_->afterStep();
}

void RobotSimulation::writeImu(double dt) {
    const Pose3 pose = world_->pose(chassis_.body);
    const Quat q = pose.rotation;
    ImuFeedback imu;
    imu.yawRad = q.yaw();
    imu.pitchRad = std::asin(std::clamp(2.f * (q.w * q.y - q.z * q.x), -1.f, 1.f));
    imu.rollRad = std::atan2(2.f * (q.w * q.x + q.y * q.z), 1.f - 2.f * (q.x * q.x + q.y * q.y));
    const Quat toBody = q.conjugate();
    imu.angularVelocityRadPerSec = toBody.rotate(world_->angularVelocity(chassis_.body));
    const Vec3 v = world_->linearVelocity(chassis_.body);
    const Vec3 accelWorld = dt > 0.0 ? (v - lastVelocity_) / static_cast<float>(dt) : Vec3{};
    lastVelocity_ = v;
    Vec3 properAccel = toBody.rotate(accelWorld - config_->sim.physics.gravity);  // proper acceleration (+g at rest)
    if (imuAccelLpfHz_ > 0.0 && dt > 0.0) {
        const float alpha = static_cast<float>(std::clamp(1.0 - std::exp(-kTwoPi * imuAccelLpfHz_ * dt), 0.0, 1.0));
        if (!imuAccelFilterInit_) {
            imuFilteredAccelMps2_ = properAccel;
            imuAccelFilterInit_ = true;
        } else {
            imuFilteredAccelMps2_ = imuFilteredAccelMps2_ + (properAccel - imuFilteredAccelMps2_) * alpha;
        }
        properAccel = imuFilteredAccelMps2_;
    }
    auto gaussian = [&]() -> double {
        const double u1 = 1.0 - rng_->nextDouble();
        const double u2 = rng_->nextDouble();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
    };
    if (imuAccelNoiseMps2_ > 0.0) {
        properAccel.x += static_cast<float>(imuAccelNoiseMps2_ * gaussian());
        properAccel.y += static_cast<float>(imuAccelNoiseMps2_ * gaussian());
        properAccel.z += static_cast<float>(imuAccelNoiseMps2_ * gaussian());
    }
    properAccel = properAccel + imuAccelBiasMps2_;
    if (imuGyroNoiseRadPerSec_ > 0.0) {
        imu.angularVelocityRadPerSec.x += static_cast<float>(imuGyroNoiseRadPerSec_ * gaussian());
        imu.angularVelocityRadPerSec.y += static_cast<float>(imuGyroNoiseRadPerSec_ * gaussian());
        imu.angularVelocityRadPerSec.z += static_cast<float>(imuGyroNoiseRadPerSec_ * gaussian());
    }
    imu.accelerationMps2 = properAccel;
    hub_.writeImu({slot_owner::kRobot, slot_owner::kRobotImuSlot}, imu);
}

void RobotSimulation::updateBrownoutWarning() {
    const bool now = battery_.brownedOut();
    if (now != brownoutWarned_) {
        brownoutWarned_ = now;
        if (now) {
            warnings_.push_back({Severity::Error, DeviceId{}, "brownout",
                                 "battery sagged below the brownout voltage (" +
                                     std::to_string(battery_.config().brownoutVoltageV) + " V)"});
            logger_->warn("session", "brownout at t=" + std::to_string(clock_->simTimeSeconds()) + " s");
        } else {
            std::erase_if(warnings_, [](const HubWarning& w) { return w.code == "brownout"; });
        }
    }
    const bool tripped = battery_.breakerTripped();
    if (tripped != breakerWarned_) {
        breakerWarned_ = tripped;
        if (tripped) {
            warnings_.push_back({Severity::Error, DeviceId{}, "breaker_tripped",
                                 "main breaker tripped (" + std::to_string(battery_.config().mainBreakerRatingA) +
                                     " A rating)"});
            logger_->warn("session", "main breaker tripped at t=" + std::to_string(clock_->simTimeSeconds()) + " s");
        } else {
            std::erase_if(warnings_, [](const HubWarning& w) { return w.code == "breaker_tripped"; });
        }
    }
}

void RobotSimulation::samplePostPhysics(double dt, SimTimeUs simTimeUs, IGameState* gameState, RobotId robotId) {
    if (isProxy_) return;

    if (sensors_) {
        if (robotId.valid()) sensors_->stepForRobot(robotId, gameState, hub_);
        else sensors_->step(gameState, hub_);
    }

    writeImu(dt);
    const double totalCurrentA = baselineCurrentA_ + lastMechanismCurrentA_ + lastDrivetrainCurrentA_;
    hub_.setBatteryVoltage(battery_.update(totalCurrentA, dt));

    // Populate coherent PDH channel currents so PowerDistribution.getTotalCurrent() matches plant total draw.
    pdhChannelCurrents_.clear();
    if (!battery_.breakerTripped()) {
        if (drivetrain_) {
            for (const WheelState& st : drivetrain_->wheelStates()) {
                pdhChannelCurrents_.push_back(std::abs(st.driveMotorCurrentA));
                pdhChannelCurrents_.push_back(std::abs(st.steerMotorCurrentA));
            }
        }
        for (const auto& m : mechanismInstances_) {
            pdhChannelCurrents_.push_back(std::max(0.0, m->batteryCurrentA()));
        }
        pdhChannelCurrents_.push_back(std::max(0.0, baselineCurrentA_));
    }
    double pdhSumA = 0.0;
    for (double a : pdhChannelCurrents_) pdhSumA += a;
    lastPdhTotalCurrentA_ = pdhSumA;
    hub_.writePowerDistribution(battery_.voltageV(), pdhChannelCurrents_);
    updateBrownoutWarning();

    if (vision_) vision_->step(simTimeUs, world_->pose(chassis_.body), directory_.get(), *rng_);
}

void RobotSimulation::fillSensorFrame(proto::SensorFrame& out, std::uint64_t tick, SimTimeUs simTimeUs,
                                      SimTimeUs stepUs, bool fullFrame) {
    out.tick = tick;
    out.simTimeUs = simTimeUs;
    out.stepUs = static_cast<std::uint32_t>(stepUs);
    out.batteryCurrentA = battery_.currentA();
    hub_.buildSensorFrame(out, fullFrame);  // also sets batteryVoltageV
    if (vision_) out.vision = vision_->collectDue(simTimeUs);
}

void RobotSimulation::reset(const Pose3& spawnPose) {
    hub_.resetSignalHistory();
    world_->setPose(chassis_.body, spawnPose);
    world_->setLinearVelocity(chassis_.body, Vec3{});
    world_->setAngularVelocity(chassis_.body, Vec3{});
    world_->setMassProperties(chassis_.body, chassis_.baseMass);
    if (coupling_) coupling_->reset();
    if (drivetrain_) drivetrain_->reset();
    for (const auto& m : mechanismInstances_) m->reset();
    for (std::size_t i = 0; i < motionAxes_.size(); ++i) motionStarts_[i] = motionAxes_[i].state();
    battery_.reset();
    hub_.setBatteryVoltage(battery_.voltageV());
    lastVelocity_ = Vec3{};
    externalForceWorldN_ = Vec3{};
    externalTorqueWorldNm_ = Vec3{};
    imuFilteredAccelMps2_ = Vec3{};
    imuAccelFilterInit_ = false;
    lastDrivetrainCurrentA_ = 0.0;
    lastMechanismCurrentA_ = 0.0;
    lastPdhTotalCurrentA_ = 0.0;
    brownoutWarned_ = false;
    breakerWarned_ = false;
    std::erase_if(warnings_, [](const HubWarning& w) { return w.code == "brownout" || w.code == "breaker_tripped"; });
    std::fill(replicatedWheelSteer_.begin(), replicatedWheelSteer_.end(), 0.f);
    std::fill(replicatedWheelSpin_.begin(), replicatedWheelSpin_.end(), 0.f);
    writeImu(0.0);
    if (vision_) vision_->reset();
}

void RobotSimulation::applyReplicatedMechanismPositions(std::span<const float> positions) {
    const std::size_t n = std::min(mechanismInstances_.size(), positions.size());
    for (std::size_t i = 0; i < n; ++i)
        (void)mechanismInstances_[i]->applyReplicatedAxisState(static_cast<double>(positions[i]), 0.0, 0.0);
}

bool RobotSimulation::applyReplicatedMechanismAxis(std::string_view mechanismId, double position, double velocity,
                                                   double voltageV) {
    for (auto& m : mechanismInstances_) {
        if (m->id() == mechanismId) {
            return m->applyReplicatedAxisState(position, velocity, voltageV);
        }
    }
    return false;
}

void RobotSimulation::applyReplicatedWheelAngles(std::span<const float> steerRad, std::span<const float> spinRad) {
    replicatedWheelSteer_.assign(steerRad.begin(), steerRad.end());
    replicatedWheelSpin_.assign(spinRad.begin(), spinRad.end());
}

void RobotSimulation::resetVelocityAndDrivetrain() {
    lastVelocity_ = Vec3{};
    if (drivetrain_) drivetrain_->reset();
}

std::vector<MechanismState> RobotSimulation::mechanismStates() const {
    std::vector<MechanismState> out;
    out.reserve(mechanismInstances_.size());
    for (const auto& m : mechanismInstances_) out.push_back(m->state());
    return out;
}

std::vector<WheelSample> RobotSimulation::wheelSamples() const {
    std::vector<WheelSample> out;
    const auto& wheels = config_->drivetrain.spec.wheels;
    if (isProxy_ || !drivetrain_) {
        if (!isProxy_) return out;
        // Remote proxies never simulate local wheel contact; mark airborne = true so RobotRig
        // always renders wheels at their chassis-local hubs rotated by replicated steer/spin angles.
        out.reserve(wheels.size());
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            WheelSample w;
            w.name = wheels[i].name;
            w.airborne = true;
            w.steerAngleRad =
                i < replicatedWheelSteer_.size() ? static_cast<double>(replicatedWheelSteer_[i]) : 0.0;
            w.spinAngleRad = i < replicatedWheelSpin_.size() ? static_cast<double>(replicatedWheelSpin_[i]) : 0.0;
            out.push_back(std::move(w));
        }
        return out;
    }
    const auto states = drivetrain_->wheelStates();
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
        w.driveCoast = states[i].driveCoast;
        w.driveMotorCurrentA = states[i].driveMotorCurrentA;
        w.steerMotorCurrentA = states[i].steerMotorCurrentA;
        w.force = states[i].force;
        out.push_back(std::move(w));
    }
    return out;
}

std::optional<VisionSetup> RobotSimulation::visionSetup() const {
    if (!vision_) return std::nullopt;
    return vision_->setup();
}

void RobotSimulation::populateSnapshotFocus(SnapshotBuilder& builder, bool robotConnected,
                                            std::span<const HubWarning> extraWarnings) const {
    SimSnapshotData& d = builder.data();
    d.robotConnected = robotConnected;
    d.chassis.name = "chassis";
    d.chassis.pose = world_->pose(chassis_.body);
    d.chassis.linearVelocity = world_->linearVelocity(chassis_.body);
    d.chassis.angularVelocity = world_->angularVelocity(chassis_.body);
    d.wheels = wheelSamples();
    d.mechanisms = mechanismStates();
    const auto devices = hub_.discovered();
    d.devices.assign(devices.begin(), devices.end());
    const auto hubWarnings = hub_.warnings();
    d.warnings.assign(hubWarnings.begin(), hubWarnings.end());
    d.warnings.insert(d.warnings.end(), warnings_.begin(), warnings_.end());
    if (sensors_) {
        const auto sensorWarnings = sensors_->warnings();
        d.warnings.insert(d.warnings.end(), sensorWarnings.begin(), sensorWarnings.end());
    }
    d.warnings.insert(d.warnings.end(), extraWarnings.begin(), extraWarnings.end());
    d.batteryVoltageV = battery_.voltageV();
    d.batteryCurrentA = battery_.currentA();
    d.drivetrainCurrentA = lastDrivetrainCurrentA_;
    d.mechanismCurrentA = lastMechanismCurrentA_;
    d.pdhTotalCurrentA = lastPdhTotalCurrentA_;
    d.breakerHeat = battery_.breakerHeat();
    d.breakerTripped = battery_.breakerTripped();
    d.brownedOut = battery_.brownedOut();
    d.brownoutCount = battery_.brownoutCount();
    d.driverStation = ds_;
    if (vision_) vision_->publish(builder);
    if (sensors_) sensors_->publish(builder);
}

}  // namespace wpiemu::core::runtime
