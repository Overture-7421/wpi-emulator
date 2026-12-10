#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "wpiemu/core/runtime/device_hub.h"
#include "wpiemu/core/runtime/sensor_system.h"
#include "wpiemu/core/runtime/sim_clock.h"
#include "wpiemu/core/runtime/vision_system.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/logger.h"
#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/core/rng.h"
#include "wpiemu/sdk/core/sim_context.h"
#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/game/robot_directory.h"
#include "wpiemu/sdk/mechanisms/mechanism.h"
#include "wpiemu/sdk/physics/drivetrain.h"
#include "wpiemu/sdk/physics/physics_world.h"
#include "wpiemu/sdk/physics/tire_model.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::core::runtime {

// The runtime-side half of IMechanismPhysicsCoupling (ARCHITECTURE 4.2): `service()` is what mechanisms see via
// SimContext::coupling(); the runtime calls beforeStep/afterStep around IPhysicsWorld::step. The physics
// module owns the real implementation; tests adapt sdk::testing::FakeMechanismPhysicsCoupling.
class ICouplingDriver {
    WPIEMU_INTERFACE(ICouplingDriver)
public:
    // Called once right after the chassis body exists (before any mechanism is built).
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

using ChassisBuilder =
    std::function<sdk::Result<ChassisInfo>(sdk::IPhysicsWorld&, const sdk::ChassisSpec&, const sdk::DrivetrainSpec&)>;

// Reference builder used when none is injected (docs/reference/physics.md chassis model): one dynamic body whose origin is the COM, a
// hull box, collidable primitives, one frictionless pad sphere per wheel, explicit mass properties.
// WheelSpec::positionM.z is the hub height above the floor (<= 0 means one radius).
sdk::Result<ChassisInfo> buildReferenceChassis(sdk::IPhysicsWorld& world, const sdk::ChassisSpec& chassis,
                                               const sdk::DrivetrainSpec& drivetrain);

struct RobotSimulationParts {
    std::shared_ptr<sdk::RobotConfig> config;           // required; mechanism property defaults are applied in-place
    sdk::IPhysicsWorld* world = nullptr;                // required; must outlive RobotSimulation
    const sdk::ISimClock* clock = nullptr;              // required; must outlive RobotSimulation
    sdk::Rng* rng = nullptr;                            // required; must outlive RobotSimulation
    const sdk::MechanismFactory* mechanisms = nullptr;  // required
    const sdk::DrivetrainRegistry* drivetrains = nullptr;
    const sdk::TireModelRegistry* tireModels = nullptr;
    sdk::ILogger* logger = nullptr;
    sdk::ISoundCueSink* sounds = nullptr;
    sdk::IRobotDirectory* robotDirectory = nullptr;     // non-null inside MatchWorld
    sdk::IGameState* gameState = nullptr;               // optional; may also be bound later via bindGameState()
    ChassisBuilder chassisBuilder;                      // empty => buildReferenceChassis
    std::unique_ptr<ICouplingDriver> coupling;          // ignored when isProxy == true
    sdk::AprilTagLayout aprilTagLayout;
    double baselineCurrentA = 2.0;
    bool isProxy = false;                               // true => remote robot proxy (no drivetrain/plant/sensor stepping)
};

// Deep single-robot simulation module shared by solo SimulationSession (1 instance) and multi-robot
// MatchWorld (1..6 instances). Owns one robot's chassis body, DeviceHub, BatteryModel, drivetrain,
// mechanisms, motion-link graph, coupling driver, sensors, IMU, and simulated vision cameras.
// Threading: sim thread only. Pure and synchronous (no threads, no I/O, no wall clock).
class RobotSimulation {
public:
    static sdk::Result<std::unique_ptr<RobotSimulation>> build(RobotSimulationParts parts);
    ~RobotSimulation();

    RobotSimulation(const RobotSimulation&) = delete;
    RobotSimulation& operator=(const RobotSimulation&) = delete;

    void bindGameState(sdk::IGameState* gameState);
    sdk::Status bindSlot(const sdk::SlotAddress& slot, const sdk::DeviceKey& device);

    // ---- two-phase tick around IPhysicsWorld::step() -------------------------------------
    // Advances motion links, mechanisms, drivetrain, and coupling before world->step(dt).
    // When `directWheelCommands` is non-empty (e.g. ManualBrain), those commands drive the wheels;
    // when `forceNeutralWheels` is true, zero commands are applied; otherwise commands come from hub().
    void beforePhysicsStep(double dt, std::span<const sdk::WheelCommand> directWheelCommands = {},
                           bool forceNeutralWheels = false);
    void afterPhysicsStep();
    // Samples game-fed sensors, IMU, battery, brownout warnings, and vision after world->step(dt)
    // and gameState->step(). Pass an invalid RobotId for solo sessions.
    void samplePostPhysics(double dt, sdk::SimTimeUs simTimeUs, sdk::IGameState* gameState,
                           sdk::RobotId robotId = {});

    void fillSensorFrame(sdk::proto::SensorFrame& out, std::uint64_t tick, sdk::SimTimeUs simTimeUs,
                         sdk::SimTimeUs stepUs, bool fullFrame);
    void reset(const sdk::Pose3& spawnPose);

    // ---- proxy / teleport helpers --------------------------------------------------------
    void applyReplicatedMechanismPositions(std::span<const float> positions);
    bool applyReplicatedMechanismAxis(std::string_view mechanismId, double position, double velocity, double voltageV);
    void applyReplicatedWheelAngles(std::span<const float> steerRad, std::span<const float> spinRad);
    void resetVelocityAndDrivetrain();

    // ---- observation & snapshot helpers --------------------------------------------------
    std::vector<sdk::MechanismState> mechanismStates() const;
    std::vector<sdk::WheelSample> wheelSamples() const;
    std::optional<sdk::VisionSetup> visionSetup() const;
    void populateSnapshotFocus(sdk::SnapshotBuilder& builder, bool robotConnected,
                               std::span<const sdk::HubWarning> extraWarnings = {}) const;

    DeviceHub& hub() { return hub_; }
    const DeviceHub& hub() const { return hub_; }
    const BatteryModel& battery() const { return battery_; }
    const sdk::RobotConfig& config() const { return *config_; }
    const std::shared_ptr<sdk::RobotConfig>& sharedConfig() const { return config_; }
    void setDriverStation(const sdk::proto::DsState& ds);
    void setExternalWrench(const sdk::Vec3& forceWorldN, const sdk::Vec3& torqueWorldNm) {
        externalForceWorldN_ = forceWorldN;
        externalTorqueWorldNm_ = torqueWorldNm;
    }
    sdk::proto::DsState& driverStation() { return ds_; }
    const sdk::proto::DsState& driverStation() const { return ds_; }
    const ChassisInfo& chassis() const { return chassis_; }
    sdk::BodyId chassisBody() const { return chassis_.body; }
    sdk::IDrivetrain* drivetrain() { return drivetrain_.get(); }
    const sdk::IDrivetrain* drivetrain() const { return drivetrain_.get(); }
    sdk::IMechanismDirectory& mechanisms();
    const sdk::IMechanismDirectory& mechanisms() const;
    VisionSystem* vision() { return vision_.get(); }
    const VisionSystem* vision() const { return vision_.get(); }
    sdk::SimContext& context() { return *ctx_; }
    const std::vector<sdk::HubWarning>& warnings() const { return warnings_; }
    bool isProxy() const { return isProxy_; }
    double lastDrivetrainCurrentA() const { return lastDrivetrainCurrentA_; }
    double lastMechanismCurrentA() const { return lastMechanismCurrentA_; }

private:
    class Directory;
    RobotSimulation(RobotSimulationParts& parts);
    sdk::Status init(RobotSimulationParts& parts);
    void stepDrivetrain(double dt, std::span<const sdk::WheelCommand> directWheelCommands, bool forceNeutralWheels,
                        double& currentA);
    void syncSingleRobotDirectory();
    void writeImu(double dt);
    void updateBrownoutWarning();

    std::shared_ptr<sdk::RobotConfig> config_;
    sdk::IPhysicsWorld* world_ = nullptr;
    const sdk::ISimClock* clock_ = nullptr;
    sdk::Rng* rng_ = nullptr;
    const sdk::MechanismFactory* factory_ = nullptr;
    sdk::NullLogger nullLogger_;
    sdk::ILogger* logger_ = nullptr;
    double baselineCurrentA_ = 2.0;
    bool isProxy_ = false;

    DeviceHub hub_;
    BatteryModel battery_;
    sdk::proto::DsState ds_;
    std::vector<sdk::HubWarning> warnings_;

    // construction order == reverse destruction order
    ChassisInfo chassis_;
    std::unique_ptr<ICouplingDriver> coupling_;
    std::unique_ptr<sdk::ITireModel> tire_;
    std::unique_ptr<sdk::IDrivetrain> drivetrain_;
    std::vector<std::unique_ptr<sdk::IMechanism>> mechanismInstances_;
    std::unique_ptr<Directory> directory_;
    sdk::SingleRobotDirectory singleRobotDir_;
    bool ownsSingleRobotDir_ = false;
    std::unique_ptr<sdk::SimContext> ctx_;
    std::unique_ptr<VisionSystem> vision_;
    std::unique_ptr<SensorSystem> sensors_;

    std::vector<sdk::WheelCommand> wheelCommands_;
    std::vector<float> replicatedWheelSteer_;
    std::vector<float> replicatedWheelSpin_;
    sdk::Vec3 lastVelocity_;
    sdk::Vec3 imuFilteredAccelMps2_{};
    sdk::Vec3 externalForceWorldN_{};
    sdk::Vec3 externalTorqueWorldNm_{};
    bool imuAccelFilterInit_ = false;
    sdk::Vec3 imuAccelBiasMps2_{};
    double imuAccelNoiseMps2_ = 0.0;
    double imuGyroNoiseRadPerSec_ = 0.0;
    double imuAccelLpfHz_ = 0.0;
    double lastDrivetrainCurrentA_ = 0.0;
    double lastMechanismCurrentA_ = 0.0;
    double lastPdhTotalCurrentA_ = 0.0;
    bool brownoutWarned_ = false;
    bool breakerWarned_ = false;
    std::vector<double> pdhChannelCurrents_;

    std::vector<sdk::MotionAxisBinding> motionAxes_;
    std::vector<sdk::PlantState> motionStarts_;
    std::vector<std::optional<std::size_t>> motionSources_;
    std::vector<double> motionRatios_;
    std::vector<std::size_t> motionOrder_;
    std::vector<bool> motionMechanisms_;
    bool motionDrivetrain_ = false;
};

}  // namespace wpiemu::core::runtime
