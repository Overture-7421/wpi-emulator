#include "wpiemu/core/runtime/simulation_session.h"

#include <utility>

#include "wpiemu/core/config/config_validator.h"

namespace wpiemu::core::runtime {

using namespace wpiemu::sdk;

SimulationSession::SimulationSession(SessionParts& parts, SimTimeUs stepUs)
    : options_(parts.options),
      logger_(parts.logger != nullptr ? parts.logger : &nullLogger_),
      clock_(stepUs),
      rng_(parts.config.sim.seed),
      seed_(parts.config.sim.seed) {}

SimulationSession::~SimulationSession() {
    if (world_ && terrainBody_.valid()) world_->destroyBody(terrainBody_);
}

Result<std::unique_ptr<SimulationSession>> SessionBuilder::build(SessionParts parts) {
    if (!parts.world) return makeError(ErrorCode::InvalidArgument, "session needs a physics world");
    if (parts.mechanisms == nullptr) return makeError(ErrorCode::InvalidArgument, "session needs a mechanism factory");
    if (parts.config.sim.stepUs <= 0) return makeError(ErrorCode::InvalidArgument, "sim.stepUs must be positive");
    const SimTimeUs stepUs = parts.config.sim.stepUs;
    std::unique_ptr<SimulationSession> session(new SimulationSession(parts, stepUs));
    if (Status s = session->build(parts); !s) return s.error();
    return session;
}

Status SimulationSession::build(SessionParts& parts) {
    world_ = std::move(parts.world);

    // 1. field of the selected game plugin (static world content)
    if (parts.plugins != nullptr) {
        module_ = config::selectPlugin(parts.config, *parts.plugins);
        if (module_ == nullptr && !parts.config.gamePluginId.empty())
            logger_->warn("session", "game plugin '" + parts.config.gamePluginId + "' is not available: running core features only");
    }
    if (module_ != nullptr) {
        Result<std::unique_ptr<IField>> field = module_->createField(*world_);
        if (!field) return makeError(field.error().code, "plugin field: " + field.error().message);
        field_ = std::move(field).value();
    } else if (parts.fallbackField) {
        Result<std::unique_ptr<IField>> field = parts.fallbackField(*world_);
        if (!field) return makeError(field.error().code, "default field: " + field.error().message);
        field_ = std::move(field).value();
    }
    if (!parts.config.sim.terrainPatches.empty()) {
        Result<BodyId> tb = addTerrainPatchesToWorld(*world_, parts.config.sim.terrainPatches);
        if (!tb) return tb.error();
        terrainBody_ = tb.value();
    }

    // 2. single-robot simulation (chassis, drivetrain, slots, mechanisms, motion links, sensors, vision)
    RobotSimulationParts robotParts;
    robotParts.config = std::make_shared<RobotConfig>(std::move(parts.config));
    robotParts.world = world_.get();
    robotParts.clock = &clock_;
    robotParts.rng = &rng_;
    robotParts.mechanisms = parts.mechanisms;
    robotParts.drivetrains = parts.drivetrains;
    robotParts.tireModels = parts.tireModels;
    robotParts.logger = logger_;
    robotParts.sounds = parts.sounds;
    robotParts.chassisBuilder = std::move(parts.chassisBuilder);
    robotParts.coupling = std::move(parts.coupling);
    robotParts.aprilTagLayout = module_ != nullptr ? module_->aprilTagLayout() : AprilTagLayout{};
    robotParts.baselineCurrentA = options_.baselineCurrentA;
    robotParts.isProxy = false;

    auto builtRobot = RobotSimulation::build(std::move(robotParts));
    if (!builtRobot) return builtRobot.error();
    robot_ = std::move(builtRobot).value();

    // 3. game state
    if (module_ != nullptr) {
        Result<std::unique_ptr<IGameState>> state = module_->createGameState(robot_->context());
        if (!state) return makeError(state.error().code, "plugin game state: " + state.error().message);
        gameState_ = std::move(state).value();
        robot_->bindGameState(gameState_.get());
        gameState_->reset(robot_->context());
    }

    world_->setPose(robot_->chassisBody(), robot_->chassis().spawnPose);
    return okStatus();
}

void SimulationSession::reset() {
    Pose3 spawn = robot_->chassis().spawnPose;
    if (startOverride_)
        spawn = Pose3{{startOverride_->xM, startOverride_->yM, spawn.position.z}, Quat::fromYaw(startOverride_->headingRad)};
    clock_.reset();
    rng_.seed(seed_);
    robot_->reset(spawn);
    if (gameState_) gameState_->reset(robot_->context());
}

void SimulationSession::tick(proto::SensorFrame& out, bool fullFrame) {
    const double dt = clock_.fixedStepSeconds();

    robot_->beforePhysicsStep(dt);
    world_->step(static_cast<float>(dt));
    robot_->afterPhysicsStep();

    if (gameState_) gameState_->step(robot_->context(), dt);
    if (module_ != nullptr) module_->onTick(robot_->context(), dt);

    const std::uint64_t tickIndex = clock_.tickIndex();
    clock_.advance();
    robot_->samplePostPhysics(dt, clock_.simTimeUs(), gameState_.get());
    robot_->fillSensorFrame(out, tickIndex, clock_.simTimeUs(), clock_.fixedStepUs(), fullFrame);
}

std::shared_ptr<const ISimSnapshot> SimulationSession::buildSnapshot(bool paused, bool robotConnected,
                                                                     std::span<const HubWarning> extraWarnings) const {
    SnapshotBuilder builder;
    SimSnapshotData& d = builder.data();
    d.tick = clock_.tickIndex();
    d.simTimeUs = clock_.simTimeUs();
    d.paused = paused;
    d.physicsStats = world_->stats();
    robot_->populateSnapshotFocus(builder, robotConnected, extraWarnings);
    if (gameState_) gameState_->publish(builder);
    return builder.build();
}

}  // namespace wpiemu::core::runtime
