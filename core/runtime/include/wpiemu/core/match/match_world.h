#pragma once

// Shared multi-robot match world (core-match-world):
// Owns ONE IPhysicsWorld, ONE static field (game plugin or plain default field), ONE optional
// IGameState, and N RobotInstances (1..6, supporting uneven alliances 1v0 through 3v3).
//
// Used in both roles:
//  - Host (authoritative): ticks all robots (local IPC process, network actuator streams, manual brains)
//    and game state; exports authoritative snapshots and dynamic game-piece states.
//  - Client replica (predictive): runs the exact same physics world locally for smooth local-feeling
//    control, reconciling robot poses and game pieces against host snapshots.
//
// Threading: sim thread only. Pure and synchronous (no threads, no I/O, no wall clock).

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "wpiemu/core/match/actuator_source.h"
#include "wpiemu/core/match/match_controller.h"
#include "wpiemu/core/runtime/device_hub.h"
#include "wpiemu/core/runtime/sensor_system.h"
#include "wpiemu/core/runtime/sim_clock.h"
#include "wpiemu/core/runtime/simulation_session.h"
#include "wpiemu/core/runtime/vision_system.h"
#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/logger.h"
#include "wpiemu/sdk/core/rng.h"
#include "wpiemu/sdk/core/sim_context.h"
#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/game/plugin_registry.h"
#include "wpiemu/sdk/game/robot_directory.h"
#include "wpiemu/sdk/mechanisms/mechanism.h"
#include "wpiemu/sdk/physics/drivetrain.h"
#include "wpiemu/sdk/physics/physics_world.h"
#include "wpiemu/sdk/physics/tire_model.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::core::match {

inline constexpr std::size_t kMaxRobotsPerMatch = 6;

struct MatchWorldParts {
    std::unique_ptr<sdk::IPhysicsWorld> world;              // required
    const sdk::MechanismFactory* mechanisms = nullptr;      // required
    const sdk::DrivetrainRegistry* drivetrains = nullptr;   // required when any robot has wheels
    const sdk::TireModelRegistry* tireModels = nullptr;     // required when any robot has wheels
    const sdk::GamePluginRegistry* plugins = nullptr;       // null => plain field only
    std::string gamePluginId;                               // empty => fallbackField (plain default field)
    runtime::FieldFactory fallbackField;                    // used when no plugin is selected
    sdk::ILogger* logger = nullptr;                         // null => NullLogger
    sdk::ISoundCueSink* sounds = nullptr;                   // null => discarded
    runtime::ChassisBuilder chassisBuilder;                 // empty => buildReferenceChassis
    std::function<std::unique_ptr<runtime::ICouplingDriver>()> couplingFactory;
    sdk::SimTimeUs stepUs = sdk::kDefaultStepUs;
    std::uint64_t seed = 1;
    double baselineCurrentA = 2.0;
    bool replicaMode = false;
};

struct RobotSpawnSpec {
    sdk::RobotId id;                                              // invalid => auto-assigned
    std::string displayName;
    sdk::proto::AllianceStation station = sdk::proto::AllianceStation::Red1;
    sdk::RobotConfig config;
    std::optional<sdk::RobotStartPose> startPose;                 // nullopt => station default inside field
    bool isLocal = false;
    bool connected = true;
    std::unique_ptr<IActuatorSource> actuatorSource;              // null => DeviceHub driven directly
};

struct ReconcileParams {
    float positionDeadbandM = 0.015f;
    float positionBlendAlpha = 0.35f;
    float positionSnapThresholdM = 0.45f;
    float velocityBlendAlpha = 0.18f;
    float yawDeadbandRad = 0.017f;      // ~1 deg
    float yawSnapThresholdRad = 0.436f; // ~25 deg
};

struct ReconcileResult {
    float positionErrorM = 0.f;
    float yawErrorRad = 0.f;
    bool snapped = false;
    bool blended = false;
};

// Default non-overlapping starting pose for Red1..Red3 / Blue1..Blue3 in NWU field coordinates.
sdk::RobotStartPose defaultStationStartPose(sdk::proto::AllianceStation station,
                                            const sdk::FieldFrame& fieldFrame);

class MatchWorld final : public sdk::IRobotDirectory {
public:
    static sdk::Result<std::unique_ptr<MatchWorld>> build(MatchWorldParts parts);
    ~MatchWorld() override;

    MatchWorld(const MatchWorld&) = delete;
    MatchWorld& operator=(const MatchWorld&) = delete;

    // ---- robot lifecycle -----------------------------------------------------------------
    sdk::Result<sdk::RobotId> addRobot(RobotSpawnSpec spec);
    bool removeRobot(sdk::RobotId id);
    bool setRobotConnected(sdk::RobotId id, bool connected);
    bool setRobotStation(sdk::RobotId id, sdk::proto::AllianceStation station);
    bool setRobotStartPose(sdk::RobotId id, const std::optional<sdk::RobotStartPose>& pose);
    sdk::RobotStartPose startPoseOf(sdk::RobotId id) const;
    sdk::Status validateStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose,
                                  const sdk::ChassisSpec& chassis, sdk::RobotId ignoreRobot = {}) const;
    std::vector<sdk::StartPosition> legalStartPresets(const sdk::ChassisSpec& chassis) const;
    sdk::RobotStartPose defaultStartPoseFor(sdk::proto::AllianceStation station,
                                            const sdk::ChassisSpec& chassis,
                                            sdk::RobotId ignoreRobot = {}) const;
    bool setRobotDriverStation(sdk::RobotId id, const sdk::proto::DsState& ds);
    bool setRobotActuatorSource(sdk::RobotId id, std::unique_ptr<IActuatorSource> source);

    // ---- per-robot access (returns nullptr if id not found) ------------------------------
    runtime::DeviceHub* hubOf(sdk::RobotId id);
    const runtime::DeviceHub* hubOf(sdk::RobotId id) const;
    sdk::BodyId bodyOf(sdk::RobotId id) const;
    sdk::Pose3 poseOf(sdk::RobotId id) const;
    sdk::Vec3 linearVelocityOf(sdk::RobotId id) const;
    sdk::Vec3 angularVelocityOf(sdk::RobotId id) const;
    const sdk::proto::DsState* driverStationOf(sdk::RobotId id) const;
    const sdk::RobotConfig* configOf(sdk::RobotId id) const;
    std::vector<sdk::MechanismState> mechanismsOf(sdk::RobotId id) const;
    std::vector<sdk::WheelSample> wheelsOf(sdk::RobotId id) const;
    std::optional<sdk::VisionSetup> visionSetupOf(sdk::RobotId id) const;
    bool batteryBrownedOut(sdk::RobotId id) const;

    // ---- simulation stepping -------------------------------------------------------------
    // Advances all robots, the shared physics world, game state, sensors, IMU, battery, vision, and clock.
    void tick();
    // Builds the SensorFrame for a specific robot (for local IPC lock-step on host or emulator client).
    bool buildSensorFrameFor(sdk::RobotId id, sdk::proto::SensorFrame& out, bool fullFrame);
    // Resets all robots to their station start poses, resets game state, clock, and RNG.
    void reset();

    // ---- replication & client-side reconciliation ----------------------------------------
    void exportEntities(std::vector<sdk::ReplicatedEntity>& out) const;
    void reconcileEntities(std::span<const sdk::ReplicatedEntity> authoritative, bool completeSet,
                           float blendAlpha = 0.35f, float snapThresholdM = 0.40f);
    void despawnEntities(std::span<const std::uint32_t> ids);
    void reconcileRobotHeldPieces(sdk::RobotId id, std::uint16_t authoritativeCount);
    void applyReplicatedMechanismPositions(sdk::RobotId id, std::span<const float> positions);
    void setRobotPoseAndVelocity(sdk::RobotId id, const sdk::Pose3& pose, const sdk::Vec3& linearVel,
                                 const sdk::Vec3& angularVel);
    // Drives a robot's dynamic Box3D body toward a target pose/velocity using FRC traction-limited forces
    // and torques (never infinite-mass velocity overwrites or close-range teleports), preserving inelastic
    // bumper-to-bumper robot collisions.
    void driveRobotTowardTarget(sdk::RobotId id, const sdk::Pose3& targetPose, const sdk::Vec3& targetLinearVel,
                                const sdk::Vec3& targetAngularVel, bool allowFarSnap = false);
    ReconcileResult reconcileRobot(sdk::RobotId id, const sdk::Pose3& targetPose,
                                   const sdk::Vec3& targetLinearVel, const sdk::Vec3& targetAngularVel,
                                   const ReconcileParams& params = {});

    // ---- snapshots & introspection -------------------------------------------------------
    std::shared_ptr<const sdk::ISimSnapshot> buildSnapshot(
        bool paused, const sdk::MatchSnapshotInfo& matchInfo = {},
        sdk::RobotId focusRobot = sdk::RobotId{}) const;

    std::optional<std::string> gameSpecificMessage() const {
        return gameState_ ? gameState_->gameSpecificMessage() : std::nullopt;
    }

    // ---- sdk::IRobotDirectory ------------------------------------------------------------
    std::span<const sdk::RobotView> robots() const override { return views_; }

    const sdk::ISimClock& clock() const { return clock_; }
    sdk::IPhysicsWorld& world() { return *world_; }
    const sdk::IPhysicsWorld& world() const { return *world_; }
    sdk::IGameModule* gameModule() const { return module_; }
    sdk::IGameState* gameState() { return gameState_.get(); }
    const sdk::IGameState* gameState() const { return gameState_.get(); }
    sdk::FieldFrame fieldFrame() const { return fieldFrame_; }

private:
    class MechanismDirectory;
    struct RobotSlot;

    MatchWorld(MatchWorldParts& parts);
    sdk::Status init(MatchWorldParts& parts);
    void rebuildViews();
    RobotSlot* findSlot(sdk::RobotId id);
    const RobotSlot* findSlot(sdk::RobotId id) const;
    void stepRobotPrePhysics(RobotSlot& r, double dt);
    void stepRobotPostPhysics(RobotSlot& r, double dt);
    sdk::Pose3 spawnPoseFor(const RobotSlot& r) const;

    sdk::NullLogger nullLogger_;
    sdk::ILogger* logger_ = nullptr;
    sdk::ISoundCueSink* sounds_ = nullptr;
    const sdk::MechanismFactory* mechanismFactory_ = nullptr;
    const sdk::DrivetrainRegistry* drivetrains_ = nullptr;
    const sdk::TireModelRegistry* tireModels_ = nullptr;
    runtime::ChassisBuilder chassisBuilder_;
    std::function<std::unique_ptr<runtime::ICouplingDriver>()> couplingFactory_;
    double baselineCurrentA_ = 2.0;

    runtime::SimClock clock_;
    sdk::Rng rng_;
    std::uint64_t seed_ = 1;
    std::uint32_t nextRobotId_ = 1;

    // Construction order == reverse destruction order (game state & robots destroyed before field & world).
    std::unique_ptr<sdk::IPhysicsWorld> world_;
    sdk::IGameModule* module_ = nullptr;
    sdk::FieldFrame fieldFrame_;
    std::unique_ptr<sdk::IField> field_;

    // World-level context for IGameState (primary robot's config/DS fallback + full IRobotDirectory).
    sdk::RobotConfig fallbackConfig_;
    runtime::DeviceHub fallbackHub_;
    sdk::proto::DsState worldDs_;
    std::unique_ptr<sdk::SimContext> worldCtx_;

    std::vector<std::unique_ptr<RobotSlot>> slots_;
    std::vector<sdk::RobotView> views_;
    std::unique_ptr<sdk::IGameState> gameState_;
};

}  // namespace wpiemu::core::match
