#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "wpiemu/core/runtime/device_hub.h"
#include "wpiemu/core/runtime/remote_robot.h"
#include "wpiemu/core/runtime/sim_clock.h"
#include "wpiemu/core/runtime/sensor_system.h"
#include "wpiemu/core/runtime/vision_system.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/logger.h"
#include "wpiemu/sdk/core/rng.h"
#include "wpiemu/sdk/core/sim_context.h"
#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/game/plugin_registry.h"
#include "wpiemu/sdk/mechanisms/mechanism.h"
#include "wpiemu/sdk/physics/drivetrain.h"
#include "wpiemu/sdk/physics/physics_world.h"
#include "wpiemu/sdk/physics/tire_model.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::core::runtime {

// ---- seams the composition root can replace -----------------------------------------------------------------

// The runtime-side half of IMechanismPhysicsCoupling (ARCHITECTURE 4.2): `service()` is what mechanisms see via
// SimContext::coupling(); the runtime calls beforeStep/afterStep around IPhysicsWorld::step. The physics
// module owns the real implementation; tests adapt sdk::testing::FakeMechanismPhysicsCoupling.
class ICouplingDriver {
    WPIEMU_INTERFACE(ICouplingDriver)
public:
    // Called once by the session right after the chassis body exists (before any mechanism is built).
    virtual void bind(sdk::IPhysicsWorld& world, sdk::BodyId chassis, const sdk::MassProperties& baseMass) = 0;
    // Called once after the drivetrain was created (null when the config has no wheels): lets an implementation keep it
    // informed about the composed chassis mass.
    virtual void attachDrivetrain(sdk::IDrivetrain* /*drivetrain*/) {}
    // What mechanisms see through SimContext::coupling(); valid from bind() on, for the lifetime of the driver.
    virtual sdk::IMechanismPhysicsCoupling& service() = 0;
    // Compose payloads into the chassis mass (base = chassis alone), apply submitted wrenches, (re)create constraints.
    virtual void beforeStep(sdk::IPhysicsWorld& world, sdk::BodyId chassis, const sdk::MassProperties& baseMass) = 0;
    // The step completed: constraint loads become readable, one-step wrenches are dropped.
    virtual void afterStep() = 0;
    // Session reset: drop every constraint and payload.
    virtual void reset() = 0;
};

struct ChassisInfo {
    sdk::BodyId body;
    sdk::MassProperties baseMass;   // chassis alone, before payload composition
    sdk::Pose3 spawnPose;           // where reset() puts the chassis
};
using ChassisBuilder = std::function<sdk::Result<ChassisInfo>(sdk::IPhysicsWorld&, const sdk::ChassisSpec&, const sdk::DrivetrainSpec&)>;
// Builds the static field of a session without a game plugin (for example sdk::createDefaultField). The session owns
// the result and destroys it before the world.
using FieldFactory = std::function<sdk::Result<std::unique_ptr<sdk::IField>>(sdk::IPhysicsWorld&)>;

// Reference builder used when none is injected (docs/reference/physics.md chassis model): one dynamic body whose origin is the COM, a
// hull box, collidable primitives, one frictionless pad sphere per wheel, explicit mass properties.
// WheelSpec::positionM.z is the hub height above the floor (<= 0 means one radius).
sdk::Result<ChassisInfo> buildReferenceChassis(sdk::IPhysicsWorld& world, const sdk::ChassisSpec& chassis, const sdk::DrivetrainSpec& drivetrain);

struct SessionOptions {
    double baselineCurrentA = 2.0;            // roboRIO + radio + PDH idle draw
};

// Everything the builder needs, already constructed by the composition root. Non-owning pointers must outlive
// the session; `world`, `coupling` are moved in.
struct SessionParts {
    sdk::RobotConfig config;                          // defaulted, validated
    std::unique_ptr<sdk::IPhysicsWorld> world;        // required
    const sdk::MechanismFactory* mechanisms = nullptr;      // required (plugin templates already registered)
    const sdk::DrivetrainRegistry* drivetrains = nullptr;   // required when the config has wheels
    const sdk::TireModelRegistry* tireModels = nullptr;     // required when the config has wheels
    const sdk::GamePluginRegistry* plugins = nullptr;       // null => core features only
    FieldFactory fallbackField;                       // used when no game plugin is selected; empty => no field
    sdk::ILogger* logger = nullptr;                   // null => NullLogger
    sdk::ISoundCueSink* sounds = nullptr;             // where the game's sound cue requests go (thread-safe); null => discarded
    ChassisBuilder chassisBuilder;                    // empty => buildReferenceChassis
    std::unique_ptr<ICouplingDriver> coupling;        // empty => mechanisms see the SDK null coupling
    RemoteChassisFactory remoteChassisFactory;        // empty => addRemoteRobot returns ErrorCode::Unsupported
    SessionOptions options;
};

class RemoteRobots;   // core/runtime internal (src/runtime/remote_robots.h)

// One simulation run: owns the world, chassis, drivetrain, mechanisms, device hub, game state, cameras and runs the
// per-tick pipeline of ARCHITECTURE section 4. Pure and synchronous: no threads, no I/O, no wall clock, so it is
// deterministic and unit-testable; SessionRunner adds lock-step I/O around it.
// Destruction order (reverse of construction): game state, mechanisms, remote robots, drivetrain, field, world.
// Threading: sim thread only, including every remote robot method: the match host adds and removes robots and submits
// inputs between ticks, never from another thread and never inside tick().
class SimulationSession {
public:
    ~SimulationSession();
    SimulationSession(const SimulationSession&) = delete;
    SimulationSession& operator=(const SimulationSession&) = delete;

    // One tick: mechanisms -> host drivetrain -> remote robots (inputs due, controllers, tire forces) -> physics (ONE
    // step for every robot) -> remote robots complete -> game -> egress (IMU, battery) -> SensorFrame.
    // The caller has already ingested the previous ActuatorFrame into hub() (ingress) and set the DS state.
    // Fills tick (0-based within the epoch), simTimeUs (after the step), stepUs, battery, samples; the runner stamps identity.
    void tick(sdk::proto::SensorFrame& out, bool fullFrame);
    // Back to t = 0: chassis pose/velocity, drivetrain, mechanisms, game state, clock, RNG, battery. Bindings and
    // discovered devices stay, but cached actuation/feedback is neutralized. Starts a new epoch of tick
    // numbering; the next sensor frame is full even if the caller requests a delta. Remote robots return to their
    // placement at rest with cleared controllers, input queues and counters; the roster stays.
    void reset();

    // The chassis pose reset() restores: this x, y and yaw on the built spawn height. nullopt = the configured pose.
    void setStartPlacement(const std::optional<sdk::RobotStartPose>& pose) { startOverride_ = pose; }
    void setDriverStation(const sdk::proto::DsState& ds) { ds_ = ds; }
    const sdk::proto::DsState& driverStation() const { return ds_; }
    // FMS game data the loaded game plugin currently wants the robot to see (nullopt: none). Overlaid on
    // DsState::gameSpecificMessage by SessionRunner.
    std::optional<std::string> gameSpecificMessage() const { return gameState_ ? gameState_->gameSpecificMessage() : std::nullopt; }

    DeviceHub& hub() { return hub_; }
    const DeviceHub& hub() const { return hub_; }
    const sdk::ISimClock& clock() const { return clock_; }
    const BatteryModel& battery() const { return battery_; }
    const sdk::RobotConfig& config() const { return config_; }
    sdk::Status bindSlot(const sdk::SlotAddress& slot, const sdk::DeviceKey& device);
    sdk::IPhysicsWorld& world() { return *world_; }
    sdk::BodyId chassisBody() const { return chassis_.body; }
    sdk::IDrivetrain* drivetrain() { return drivetrain_.get(); }
    sdk::IMechanismDirectory& mechanisms();
    sdk::IGameModule* gameModule() const { return module_; }
    // Simulated cameras (empty when the config declares none).
    VisionSystem& vision() { return *vision_; }
    const VisionSystem& vision() const { return *vision_; }
    // Warnings the session raises itself (brownout, unresolved attachments), next to hub().warnings().
    const std::vector<sdk::HubWarning>& sessionWarnings() const { return sessionWarnings_; }

    // ---- remote robots (practice matches) ----------------------------------------------------------------------
    // Adds an opponent or partner driven by wheel setpoints, between ticks. The spec is validated STRICTLY (sdk::
    // checkRemoteSpec; clamp first with sdk::clampRemoteSpec if the match host wants leniency) together with the roster
    // rules; nothing is added on failure. Errors: Unsupported (no RemoteChassisFactory or registries), InvalidArgument
    // (reserved or bad id, bad spec with its violation codes, unknown drivetrain kind or tire model, zone count),
    // AlreadyExists (id or station taken by another remote robot), OutOfRange (kMaxRemoteRobots reached).
    // The robot is placed on its station with remoteStartPoseClear, clear of the host's start and of the other remote
    // robots; the placement is fixed here and reset() restores it. Calls IGameState::onRobotAdded once it is listed in
    // robots(). The host robot's station comes from the Driver Station state and is not checked against the remote ones.
    sdk::Status addRemoteRobot(const RemoteRobotRequest& request);
    // Removes the robot and its body, then calls IGameState::onRobotRemoved. NotFound for an unknown id.
    sdk::Status removeRemoteRobot(sdk::match::ParticipantId id);
    // Queues one input of a remote robot for its target tick: each tick the newest sequence whose targetTick has come
    // becomes the robot's setpoints, so neither arrival order nor timing before the target tick changes the result.
    // Errors: NotFound (unknown id), InvalidArgument (wrong wheel count, sequence 0), OutOfRange (target tick more than
    // kMaxRemoteInputLeadUs ahead); all of them count in RemoteInputStats::rejected. No input for kInputTimeoutUs of
    // sim time brakes the robot and clears its zone flags; a disabled, e-stopped or browned-out host Driver Station
    // gives the robot 0 V and zone flags 0 but still consumes inputs (so acknowledgements keep advancing).
    sdk::Result<RemoteInputOutcome> submitRemoteInput(sdk::match::ParticipantId id, const sdk::match::MatchInput& input);
    // Remote participants in ascending id order.
    std::vector<sdk::match::ParticipantId> remoteRobotIds() const;
    std::optional<RemoteRobotInfo> remoteRobotInfo(sdk::match::ParticipantId id) const;
    // Host robot first (participant 0), then the remote robots; what the game plugin reads through SimContext::robots().
    const sdk::IRobotDirectory& robots() const;

    // Immutable view for the UI (what the runner hands to the snapshot sink).
    std::shared_ptr<const sdk::ISimSnapshot> buildSnapshot(bool paused, bool robotConnected,
                                                           std::span<const sdk::HubWarning> extraWarnings = {}) const;

private:
    friend class SessionBuilder;
    class Directory;
    SimulationSession(SessionParts& parts, sdk::SimTimeUs stepUs);

    sdk::Status build(SessionParts& parts);
    void stepDrivetrain(double dt, double& currentA);
    void writeImu(double dt);
    void updateBrownoutWarning();
    bool remoteRobotsEnabled() const;
    sdk::FieldFrame fieldFrame() const;

    sdk::RobotConfig config_;
    SessionOptions options_;
    sdk::NullLogger nullLogger_;
    sdk::ILogger* logger_;
    SimClock clock_;
    sdk::Rng rng_;
    DeviceHub hub_;
    BatteryModel battery_;
    sdk::proto::DsState ds_;
    std::vector<sdk::HubWarning> sessionWarnings_;

    // construction order == reverse destruction order
    std::unique_ptr<sdk::IPhysicsWorld> world_;
    std::unique_ptr<ICouplingDriver> coupling_;
    sdk::IGameModule* module_ = nullptr;
    std::unique_ptr<sdk::IField> field_;
    ChassisInfo chassis_;
    std::optional<sdk::RobotStartPose> startOverride_;
    std::unique_ptr<sdk::ITireModel> tire_;
    std::unique_ptr<sdk::IDrivetrain> drivetrain_;
    std::unique_ptr<RemoteRobots> remote_;           // the roster: remote robots and the directory; destroyed before the world
    std::vector<std::unique_ptr<sdk::IMechanism>> mechanismInstances_;
    std::unique_ptr<Directory> directory_;
    std::unique_ptr<sdk::SimContext> ctx_;
    std::unique_ptr<sdk::IGameState> gameState_;
    std::unique_ptr<VisionSystem> vision_;
    std::unique_ptr<SensorSystem> sensors_;

    std::vector<sdk::WheelCommand> wheelCommands_;
    sdk::Vec3 lastVelocity_;
    double lastDrivetrainCurrentA_ = 0.0;
    double lastMechanismCurrentA_ = 0.0;
    bool brownoutWarned_ = false;
    const sdk::MechanismFactory* factory_ = nullptr;
    std::vector<sdk::MotionAxisBinding> motionAxes_;
    std::vector<sdk::PlantState> motionStarts_;
    std::vector<std::optional<std::size_t>> motionSources_;
    std::vector<double> motionRatios_;
    std::vector<std::size_t> motionOrder_;
    std::vector<bool> motionMechanisms_;
    bool motionDrivetrain_ = false;
};

class SessionBuilder {
public:
    // Builds the world content (field, chassis, drivetrain, mechanisms, game state), binds the persisted slot
    // mappings and returns a session ready to tick. Errors: missing collaborators, unknown drivetrain/tire
    // model/mechanism type, plugin failures (all reported by value; nothing is left half built).
    static sdk::Result<std::unique_ptr<SimulationSession>> build(SessionParts parts);
};

}  // namespace wpiemu::core::runtime
