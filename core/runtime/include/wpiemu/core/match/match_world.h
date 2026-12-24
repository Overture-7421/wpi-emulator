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
    sdk::SimTimeUs stepUs = sdk::kDefaultStepUs;
    sdk::SimTimeUs proxyHoldTimeoutUs = 300'000;            // remote owner state hold timeout before damping
    std::uint64_t seed = 1;
    double baselineCurrentA = 2.0;
    bool replicaMode = false;
};

struct ReplicatedMechanismAxis {
    std::string id;
    double position = 0.0;
    double velocity = 0.0;
    double voltageV = 0.0;
};

struct RemoteOwnerStateFrame {
    std::uint32_t sequence = 0;
    std::uint32_t poseEpoch = 1;
    sdk::SimTimeUs clientNetTimeUs = 0;
    sdk::Pose3 pose;
    sdk::Vec3 linearVelocity;
    sdk::Vec3 angularVelocity;
    std::vector<float> wheelSteerRad;
    std::vector<float> wheelSpinRad;
    std::vector<ReplicatedMechanismAxis> mechanismStates;
};

struct RobotSpawnSpec {
    sdk::RobotId id;                                              // invalid => auto-assigned
    std::string displayName;
    sdk::proto::AllianceStation station = sdk::proto::AllianceStation::Red1;
    sdk::RobotConfig config;
    std::optional<sdk::RobotStartPose> startPose;                 // nullopt => station default inside field
    bool isLocal = false;
    bool isProxy = false;                                         // true => remote robot proxy (no local drivetrain braking)
    bool connected = true;
    std::unique_ptr<IActuatorSource> actuatorSource;              // null => DeviceHub driven directly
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
    // Sets the current monotonic room network clock (for fair timestamped action arbitration).
    void setCurrentNetTimeUs(sdk::SimTimeUs netTimeUs) { currentNetTimeUs_ = netTimeUs; }
    sdk::SimTimeUs currentNetTimeUs() const { return currentNetTimeUs_; }
    // Advances all robots, the shared physics world, game state, sensors, IMU, battery, vision, and clock.
    void tick();
    // Builds the SensorFrame for a specific robot (for local IPC lock-step on host or emulator client).
    bool buildSensorFrameFor(sdk::RobotId id, sdk::proto::SensorFrame& out, bool fullFrame);
    // Resets all robots to their station start poses, resets game state, clock, and RNG.
    void reset();

    // ---- replication & proxy control -----------------------------------------------------
    // Thread-safe remote proxy state ingestion (host mode): rejects stale pose epochs & out-of-order sequences.
    bool pushRemoteOwnerState(sdk::RobotId id, RemoteOwnerStateFrame frame, sdk::SimTimeUs receiveNetTimeUs);
    std::uint32_t lastRemoteOwnerSequence(sdk::RobotId id) const;
    // Monotonic pose epoch owned by MatchWorld: advancing it invalidates in-flight pre-teleport/pre-reset owner frames.
    std::uint32_t poseEpoch() const { return poseEpoch_; }
    std::uint32_t advancePoseEpoch();
    void setPoseEpoch(std::uint32_t epoch);

    std::vector<sdk::ReplicatedEntityGroupDesc> replicatedEntityGroups() const;
    void exportEntities(std::vector<sdk::ReplicatedEntity>& out) const;
    void applyEntities(std::span<const sdk::ReplicatedEntity> entities, bool replaceAll);
    void despawnEntities(std::span<const std::uint32_t> ids);
    void setRobotHeldPieceCount(sdk::RobotId id, std::uint16_t authoritativeCount);
    void applyReplicatedMechanismPositions(sdk::RobotId id, std::span<const float> positions);
    void applyReplicatedWheelAngles(sdk::RobotId id, std::span<const float> steerRad,
                                    std::span<const float> spinRad);
    // Discrete authoritative teleport (lobby placement, match reset, or safety recovery): zeroes velocity.
    void teleportRobot(sdk::RobotId id, const sdk::Pose3& pose);
    // Drives a drivetrain-free proxy robot's dynamic Box3D body toward a target pose/velocity using
    // FRC traction-limited horizontal forces, upright roll/pitch stabilization, and bumper contact projection.
    void driveProxyTowardTarget(sdk::RobotId id, const sdk::Pose3& targetPose, const sdk::Vec3& targetLinearVel,
                                const sdk::Vec3& targetAngularVel, bool allowFarSnap = false);
    // Returns and clears any robot ids that triggered the out-of-bounds / NaN safety recovery guard.
    std::vector<sdk::RobotId> takeSafetyRecoveredRobots();
    // Validates whether `pose` is finite and within the legal field perimeter envelope.
    bool isPoseWithinFieldBounds(const sdk::Pose3& pose) const;
    // Clamps an incoming owner pose/velocity against plausible FRC speed & field bounds.
    void clampOwnerKinematics(sdk::Pose3& pose, sdk::Vec3& linearVel, sdk::Vec3& angularVel) const;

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
    struct RobotSlot;

    MatchWorld(MatchWorldParts& parts);
    sdk::Status init(MatchWorldParts& parts);
    void rebuildViews();
    void syncViewsKinematics();
    void enforceBodySafety();
    RobotSlot* findSlot(sdk::RobotId id);
    const RobotSlot* findSlot(sdk::RobotId id) const;
    void stepRobotPrePhysics(RobotSlot& r, double dt);
    sdk::Pose3 spawnPoseFor(const RobotSlot& r) const;

    sdk::NullLogger nullLogger_;
    sdk::ILogger* logger_ = nullptr;
    sdk::ISoundCueSink* sounds_ = nullptr;
    const sdk::MechanismFactory* mechanismFactory_ = nullptr;
    const sdk::DrivetrainRegistry* drivetrains_ = nullptr;
    const sdk::TireModelRegistry* tireModels_ = nullptr;
    double baselineCurrentA_ = 2.0;
    sdk::SimTimeUs proxyHoldTimeoutUs_ = 300'000;
    bool replicaMode_ = false;
    std::uint32_t poseEpoch_ = 1;

    runtime::SimClock clock_;
    sdk::SimTimeUs currentNetTimeUs_ = 0;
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
    std::vector<sdk::RobotId> safetyRecovered_;
    std::unique_ptr<sdk::IGameState> gameState_;
};

}  // namespace wpiemu::core::match
