#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "wpiemu/core/runtime/device_hub.h"
#include "wpiemu/core/runtime/robot_simulation.h"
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

// Builds the static field of a session without a game plugin (for example sdk::createDefaultField). The session owns
// the result and destroys it before the world.
using FieldFactory = std::function<sdk::Result<std::unique_ptr<sdk::IField>>(sdk::IPhysicsWorld&)>;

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
    SessionOptions options;
};

// One simulation run: owns the world, chassis, drivetrain, mechanisms, device hub, game state, cameras and runs the
// per-tick pipeline of ARCHITECTURE section 4. Pure and synchronous: no threads, no I/O, no wall clock, so it is
// deterministic and unit-testable; SessionRunner adds lock-step I/O around it.
// Destruction order (reverse of construction): game state, mechanisms, drivetrain, field, world.
// Threading: sim thread only.
class SimulationSession {
public:
    ~SimulationSession();
    SimulationSession(const SimulationSession&) = delete;
    SimulationSession& operator=(const SimulationSession&) = delete;

    // One tick: mechanisms -> drivetrain -> physics -> game -> egress (IMU, battery) -> SensorFrame.
    // The caller has already ingested the previous ActuatorFrame into hub() (ingress) and set the DS state.
    // Fills tick (0-based within the epoch), simTimeUs (after the step), stepUs, battery, samples; the runner stamps identity.
    void tick(sdk::proto::SensorFrame& out, bool fullFrame);
    // Back to t = 0: chassis pose/velocity, drivetrain, mechanisms, game state, clock, RNG, battery. Bindings and
    // discovered devices stay, but cached actuation/feedback is neutralized. Starts a new epoch of tick
    // numbering; the next sensor frame is full even if the caller requests a delta.
    void reset();

    // The chassis pose reset() restores: this x, y and yaw on the built spawn height. nullopt = the configured start pose.
    void setStartPlacement(const std::optional<sdk::RobotStartPose>& pose) { startOverride_ = pose; }
    void setExternalWrench(const sdk::Vec3& forceWorldN, const sdk::Vec3& torqueWorldNm) {
        robot_->setExternalWrench(forceWorldN, torqueWorldNm);
    }
    void setDriverStation(const sdk::proto::DsState& ds) { robot_->setDriverStation(ds); }
    const sdk::proto::DsState& driverStation() const { return robot_->driverStation(); }
    // FMS game data the loaded game plugin currently wants the robot to see (nullopt: none). Overlaid on
    // DsState::gameSpecificMessage by SessionRunner.
    std::optional<std::string> gameSpecificMessage() const { return gameState_ ? gameState_->gameSpecificMessage() : std::nullopt; }

    DeviceHub& hub() { return robot_->hub(); }
    const DeviceHub& hub() const { return robot_->hub(); }
    const sdk::ISimClock& clock() const { return clock_; }
    const BatteryModel& battery() const { return robot_->battery(); }
    const sdk::RobotConfig& config() const { return robot_->config(); }
    sdk::Status bindSlot(const sdk::SlotAddress& slot, const sdk::DeviceKey& device) { return robot_->bindSlot(slot, device); }
    sdk::IPhysicsWorld& world() { return *world_; }
    sdk::BodyId chassisBody() const { return robot_->chassisBody(); }
    sdk::IDrivetrain* drivetrain() { return robot_->drivetrain(); }
    sdk::IMechanismDirectory& mechanisms() { return robot_->mechanisms(); }
    sdk::IGameModule* gameModule() const { return module_; }
    // Simulated cameras (empty when the config declares none).
    VisionSystem& vision() { return *robot_->vision(); }
    const VisionSystem& vision() const { return *robot_->vision(); }
    // Warnings the session raises itself (brownout, unresolved attachments), next to hub().warnings().
    const std::vector<sdk::HubWarning>& sessionWarnings() const { return robot_->warnings(); }

    // Immutable view for the UI (what the runner hands to the snapshot sink).
    std::shared_ptr<const sdk::ISimSnapshot> buildSnapshot(bool paused, bool robotConnected,
                                                           std::span<const sdk::HubWarning> extraWarnings = {}) const;

private:
    friend class SessionBuilder;
    SimulationSession(SessionParts& parts, sdk::SimTimeUs stepUs);

    sdk::Status build(SessionParts& parts);

    SessionOptions options_;
    sdk::NullLogger nullLogger_;
    sdk::ILogger* logger_;
    SimClock clock_;
    sdk::Rng rng_;
    std::uint64_t seed_ = 1;

    // construction order == reverse destruction order (gameState_ -> robot_ -> field_ -> world_)
    std::unique_ptr<sdk::IPhysicsWorld> world_;
    sdk::IGameModule* module_ = nullptr;
    std::unique_ptr<sdk::IField> field_;
    sdk::BodyId terrainBody_;
    std::optional<sdk::RobotStartPose> startOverride_;
    std::unique_ptr<RobotSimulation> robot_;
    std::unique_ptr<sdk::IGameState> gameState_;
};

class SessionBuilder {
public:
    // Builds the world content (field, chassis, drivetrain, mechanisms, game state), binds the persisted slot
    // mappings and returns a session ready to tick. Errors: missing collaborators, unknown drivetrain/tire
    // model/mechanism type, plugin failures (all reported by value; nothing is left half built).
    static sdk::Result<std::unique_ptr<SimulationSession>> build(SessionParts parts);
};

}  // namespace wpiemu::core::runtime
