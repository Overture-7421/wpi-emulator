#pragma once

// Game-agnostic full-world state replication v2 (state-replication):
//  - SnapshotBroadcaster (host): emits reliable EntityLifecycleMsg deltas for all spawns/despawns/resets
//    PLUS MTU-safe 50 Hz WorldEntityChunkMsg motion updates with a GUARANTEED sleeping-sweep reservation
//    so resting pieces never starve under heavy activity.
//  - SnapshotInterpolator (clients & spectators): cubic Hermite interpolation of remote robots and
//    ballistic/Hermite interpolation of dynamic game pieces across monotonic `hostNetTimeUs`, driven
//    generically by game-provided ReplicatedEntityGroupDesc metadata.

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <span>
#include <vector>

#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::net {

struct SnapshotBroadcasterOptions {
    std::size_t maxChunksPerTick = 3;         // up to 3 * 60 = 180 moving/swept pieces per 50 Hz tick
    std::size_t reservedSleepSweep = 20;      // guaranteed idle-sweep slots per tick (never starved by moving pieces)
    float dirtyMoveThresholdM = 0.01f;        // > 1 cm since last broadcast = high priority
};

struct EntityBroadcastBatch {
    std::optional<sdk::net::EntityLifecycleMsg> lifecycle;
    std::vector<sdk::net::WorldEntityChunkMsg> chunks;
};

// Host-side broadcaster: tracks authoritative live game pieces, emits reliable lifecycle deltas
// (spawns/despawns) and MTU-bounded unreliable motion chunks.
class SnapshotBroadcaster {
public:
    using Options = SnapshotBroadcasterOptions;

    SnapshotBroadcaster();
    explicit SnapshotBroadcaster(Options options);

    // Configures per-group orientation flags (from IGameState::replicatedEntityGroups()).
    void setEntityGroupDescs(std::span<const sdk::ReplicatedEntityGroupDesc> groups);

    // Diffs `liveEntities` against previously tracked state and produces:
    //  - optional reliable EntityLifecycleMsg if any entities spawned or despawned,
    //  - 0..maxChunksPerTick unreliable WorldEntityChunkMsg motion updates (with guaranteed sweep slots).
    EntityBroadcastBatch buildEntityUpdates(
        std::uint32_t snapshotSeq, sdk::SimTimeUs hostNetTimeUs,
        std::span<const sdk::ReplicatedEntity> liveEntities);

    // Builds a full reliable reset snapshot of all currently live entities (for newly joined peers
    // and match resets). Updates internal tracking when `syncTracking` is true.
    sdk::net::EntityLifecycleMsg buildFullLifecycle(
        sdk::SimTimeUs hostNetTimeUs, std::span<const sdk::ReplicatedEntity> liveEntities,
        bool syncTracking = false);

    void reset();

private:
    struct Tracked {
        std::uint8_t group = 0;
        sdk::Vec3 lastSentPos;
        sdk::Quat lastSentRot;
        bool lastSleeping = false;
        std::uint32_t lastSentSeq = 0;
    };

    bool isOriented(std::uint8_t group) const;

    Options options_;
    std::map<std::uint8_t, bool> groupOriented_;
    std::map<std::uint32_t, Tracked> tracked_;
    std::size_t sweepCursor_ = 0;
};

// Client & spectator-side smooth interpolation buffer for robots (cubic Hermite + slerp) and
// dynamic game pieces (Hermite on floor + parabolic gravity arc when airborne).
class SnapshotInterpolator {
public:
    explicit SnapshotInterpolator(sdk::SimTimeUs interpolationDelayUs = 45'000);

    void setInterpolationDelayUs(sdk::SimTimeUs delayUs) { delayUs_ = delayUs; }
    sdk::SimTimeUs interpolationDelayUs() const { return delayUs_; }

    // Configures per-group resting floor heights (from JoinAcceptMsg::entityGroups).
    void setEntityGroupDescs(std::span<const sdk::ReplicatedEntityGroupDesc> groups);

    void pushCoreSnapshot(const sdk::net::WorldCoreSnapshotMsg& snap);
    void applyLifecycle(const sdk::net::EntityLifecycleMsg& msg);
    void pushEntityChunk(const sdk::net::WorldEntityChunkMsg& chunk);

    bool hasSnapshot() const { return !coreHistory_.empty(); }
    const sdk::net::WorldCoreSnapshotMsg* latestCore() const {
        return coreHistory_.empty() ? nullptr : &coreHistory_.back();
    }
    std::size_t entityCount() const { return entities_.size(); }

    // Samples smoothly interpolated (cubic Hermite + slerp) robot poses & match info at `renderHostNetTimeUs`.
    bool sampleCore(sdk::SimTimeUs renderHostNetTimeUs, sdk::net::WorldCoreSnapshotMsg& out) const;

    // Samples smoothly interpolated (Hermite / parabolic ballistic) positions & velocities of all live game pieces.
    void sampleEntities(sdk::SimTimeUs renderHostNetTimeUs, std::vector<sdk::ReplicatedEntity>& out) const;

    // Returns the latest authoritative entities received from the host.
    void latestEntities(std::vector<sdk::ReplicatedEntity>& out) const;

    void reset();
    void clearEntities();

private:
    struct EntityTrack {
        std::uint32_t id = 0;
        std::uint8_t group = 0;
        bool sleeping = false;
        bool hasOrientation = false;
        sdk::SimTimeUs prevTimeUs = 0;
        sdk::Vec3 prevPos;
        sdk::Vec3 prevVel;
        sdk::Quat prevRot;
        sdk::SimTimeUs currTimeUs = 0;
        sdk::Vec3 currPos;
        sdk::Vec3 currVel;
        sdk::Quat currRot;
        bool hasPrev = false;
    };

    float floorMinZFor(std::uint8_t group) const;

    sdk::SimTimeUs delayUs_;
    sdk::SimTimeUs lastLifecycleResetNetTimeUs_ = 0;
    std::deque<sdk::net::WorldCoreSnapshotMsg> coreHistory_;
    std::map<std::uint32_t, EntityTrack> entities_;
    std::map<std::uint8_t, float> groupFloorMinZ_;
};

}  // namespace wpiemu::net
