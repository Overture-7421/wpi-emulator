#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/interface.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/game/robot_directory.h"

namespace wpiemu::sdk {

class SimContext;
class SnapshotBuilder;

// Generic dynamic game-piece sample exchanged between host and clients without exposing
// plugin-specific types to core or net.
struct ReplicatedEntity {
    std::uint32_t id = 0;        // stable entity id while alive
    std::uint8_t group = 0;      // plugin-defined group index (e.g. 0 = primary game piece)
    Vec3 position;               // world frame, metres
    Vec3 velocity;               // world frame, m/s
    bool sleeping = false;
    Quat orientation;            // world frame, unit quaternion (identity for unoriented groups)
};

// Visual & ballistic metadata for one replicated game-piece group so clients and spectators
// render any season's game pieces generically without hardcoding plugin-specific shapes/colors.
struct ReplicatedEntityGroupDesc {
    std::uint8_t group = 0;
    std::string name;               // e.g. "fuel", "coral", "note"
    std::string shape = "sphere";   // "sphere" | "box"
    float radiusM = 0.075f;
    Vec3 halfExtentsM{0.1f, 0.1f, 0.1f};
    std::string color = "#ffd000";
    float floorMinZM = 0.075f;      // resting center height above carpet for ballistic clamping
    bool oriented = false;          // true => replicate & render per-instance 3D orientations
};

// Game entities and rules (fuel, hubs, scoring, active/inactive state...) for the loaded game
// plugin. Created by IGameModule::createGameState AFTER the field exists, owned by the sim
// runtime, destroyed before the physics world.
//
// Threading: sim thread only. The UI sees results through publish() -> ISimSnapshot.
// Mechanisms provided by the same plugin may reach their game state with a plugin-private
// downcast of SimContext::gameState() (the plugin owns both sides of that contract).
class IGameState {
    WPIEMU_INTERFACE(IGameState)
public:
    virtual std::string_view pluginId() const = 0;
    // Restore the initial layout (match start). Called on Reset and before the first tick.
    virtual void reset(SimContext& ctx) = 0;
    // Called once per sim tick AFTER IPhysicsWorld::step (sensor/contact events are fresh).
    virtual void step(SimContext& ctx, double dtSeconds) = 0;
    // Contribute entities (EntityGroupSample) and HUD values (setHud) to the snapshot.
    virtual void publish(SnapshotBuilder& out) const = 0;
    // FMS "game data" the real field sends to the robot (DriverStation.getGameSpecificMessage()), if the game has
    // produced one yet; nullopt = nothing to send. The runtime forwards it in DsState::gameSpecificMessage and
    // re-reads it after every tick and Reset. Additive: defaults to "none".
    virtual std::optional<std::string> gameSpecificMessage() const { return std::nullopt; }
    // Live value of a game value declared by IGameModule::contributeGameValues(); nullopt = not published.
    // Read by core's sensors every tick after step().
    virtual std::optional<double> gameValue(std::string_view /*id*/) const { return std::nullopt; }
    // Multi-robot seam: per-robot game value lookup (defaults to the single-robot value).
    virtual std::optional<double> gameValueForRobot(RobotId /*robot*/, std::string_view id) const { return gameValue(id); }
    // Multi-robot lifecycle hooks called when robots join or leave the shared world.
    virtual void onRobotAdded(SimContext& /*ctx*/, const RobotView& /*robot*/) {}
    virtual void onRobotRemoved(SimContext& /*ctx*/, RobotId /*robot*/) {}
    // Replication seam (host -> clients): describe each dynamic game-piece group generically.
    virtual std::vector<ReplicatedEntityGroupDesc> replicatedEntityGroups() const { return {}; }
    // Replication seam (host -> clients): export all live dynamic game pieces.
    virtual void exportEntities(std::vector<ReplicatedEntity>& /*out*/) const {}
    // Replication seam (client): when true, this game state runs inside a client's local world
    // rather than the authoritative host. Visual zone activations still evaluate locally,
    // while game-piece physics, spawning/despawning, and scoring remain strictly host-authoritative.
    virtual void setReplicaMode(bool /*replica*/) {}
    // Places or updates authoritative game pieces directly (used by tests and authoritative overrides).
    // When `replaceAll` is true, entities absent from `entities` are despawned.
    virtual void applyEntities(SimContext& /*ctx*/, std::span<const ReplicatedEntity> /*entities*/,
                               bool /*replaceAll*/) {}
    // Explicitly removes entities by id.
    virtual void despawnEntities(SimContext& /*ctx*/, std::span<const std::uint32_t> /*ids*/) {}
    // Authoritative alliance scores (red, blue) for match replication without naming any season key.
    virtual std::pair<int, int> allianceScores() const { return {0, 0}; }
    // Count of game pieces currently held by `robot` (for match replication without naming any season key).
    virtual std::uint16_t robotHeldPieceCount(RobotId /*robot*/) const { return 0; }
    // Updates a robot's local held-piece count on a client from host-authoritative state.
    virtual void setRobotHeldPieceCount(RobotId /*robot*/, std::uint16_t /*authoritativeCount*/) {}
    // True for HUD keys that belong to the focused/local robot (e.g. its own game-piece storage or
    // shot counter) and must NOT be broadcast from the host robot to overwrite other players' HUDs.
    virtual bool isRobotLocalHudKey(std::string_view /*key*/) const { return false; }
};

}  // namespace wpiemu::sdk
