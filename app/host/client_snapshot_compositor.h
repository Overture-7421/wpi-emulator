#pragma once

// Pure in-process client snapshot compositing for networked 3v3 matches:
//  - Playing clients: combines the local replica snapshot with cubic-Hermite interpolated remote
//    robots (smoothstep contact blend over [0.85 m, 1.35 m]), interpolated game-piece entity groups,
//    and host-authoritative field-wide HUD entries (preserving robot-local HUD keys).
//  - Spectators: projects sampled core snapshots, interpolated entity groups, and host HUD directly
//    with zero local physics.

#include <map>
#include <memory>
#include <span>
#include <string>

#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/net/match_messages.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::app::host {

inline constexpr float kContactBlendInnerM = 0.85f;
inline constexpr float kContactBlendOuterM = 1.35f;

struct ClientSnapshotComposeInput {
    bool connected = false;
    sdk::MatchSnapshotInfo matchInfo;
    sdk::RobotId assignedRobotId;
    const sdk::ISimSnapshot* replicaSnapshot = nullptr;  // non-null => playing client; null => spectator
    sdk::Pose3 ownReplicaPose;
    const sdk::IGameState* replicaGameState = nullptr;   // optional: filters robot-local HUD keys
    const sdk::net::WorldCoreSnapshotMsg* sampledCore = nullptr;
    std::span<const sdk::ReplicatedEntity> sampledEntities;
    std::span<const sdk::ReplicatedEntityGroupDesc> entityGroups;
    std::span<const sdk::net::HudEntryWire> hostHud;
    const std::map<sdk::RobotId, std::shared_ptr<const sdk::RobotConfig>>* knownSpecs = nullptr;
    const std::map<sdk::RobotId, std::string>* knownNames = nullptr;
};

// Composes the immutable UI snapshot for one client render frame.
// Returns nullptr in spectator mode when no sampledCore is available.
std::shared_ptr<const sdk::ISimSnapshot> composeClientSnapshot(const ClientSnapshotComposeInput& input);

}  // namespace wpiemu::app::host
