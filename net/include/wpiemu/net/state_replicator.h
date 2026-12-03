#pragma once

// Full-world state replication (state-replication):
//  - SnapshotBroadcaster (host): packages robots + dynamic game pieces into 1 MTU-safe WorldCoreSnapshotMsg
//    plus priority/round-robin WorldEntityChunkMsg datagrams (moving pieces first + sleeping sweep + despawns).
//  - SnapshotInterpolator (clients & spectators): jitter-buffered smooth interpolation of remote robots and
//    game pieces across snapshots, plus authoritative entity table tracking for replica reconciliation.

#include <cstdint>
#include <deque>
#include <map>
#include <span>
#include <vector>

#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::net {

struct SnapshotBroadcasterOptions {
    std::size_t maxChunksPerTick = 3;        // up to 3 * 52 = 156 pieces per 50 Hz tick (full field in <= 60 ms, <= 200 pkt/s)
    std::size_t sleepSweepPerTick = 20;      // sleeping pieces refreshed per 50 Hz tick (full 408-piece sweep ~0.4 s)
    float dirtyMoveThresholdM = 0.01f;       // > 1 cm since last broadcast = high priority
};

// Host-side broadcaster: produces broadcast-friendly MTU-safe entity chunks from full world state.
class SnapshotBroadcaster {
public:
    using Options = SnapshotBroadcasterOptions;

    SnapshotBroadcaster();
    explicit SnapshotBroadcaster(Options options);

    // Given the full live list of dynamic game pieces at `hostSimTimeUs`, emits 0..maxChunksPerTick
    // MTU-bounded WorldEntityChunkMsg messages (moving pieces first, plus sleeping sweep & despawns).
    std::vector<sdk::net::WorldEntityChunkMsg> buildEntityChunks(
        std::uint32_t snapshotSeq, sdk::SimTimeUs hostSimTimeUs,
        std::span<const sdk::ReplicatedEntity> liveEntities);

    void reset();

private:
    struct Tracked {
        sdk::Vec3 lastSentPos;
        bool lastSleeping = false;
        std::uint32_t lastSentSeq = 0;
    };

    Options options_;
    std::map<std::uint32_t, Tracked> tracked_;
    std::map<std::uint32_t, int> recentDespawns_;  // id -> remaining redundant broadcast ticks
    std::size_t sweepCursor_ = 0;
};

// Client/spectator-side interpolation buffer & entity mirror.
class SnapshotInterpolator {
public:
    explicit SnapshotInterpolator(sdk::SimTimeUs interpolationDelayUs = 40'000);

    void setInterpolationDelayUs(sdk::SimTimeUs delayUs) { delayUs_ = delayUs; }
    sdk::SimTimeUs interpolationDelayUs() const { return delayUs_; }

    void pushCoreSnapshot(const sdk::net::WorldCoreSnapshotMsg& snap);
    void pushEntityChunk(const sdk::net::WorldEntityChunkMsg& chunk);

    bool hasSnapshot() const { return !coreHistory_.empty(); }
    const sdk::net::WorldCoreSnapshotMsg* latestCore() const {
        return coreHistory_.empty() ? nullptr : &coreHistory_.back();
    }

    // Samples smoothly interpolated robot poses & match info at `renderHostTimeUs` (typically
    // estimatedHostSimTimeUs - interpolationDelayUs).
    bool sampleCore(sdk::SimTimeUs renderHostTimeUs, sdk::net::WorldCoreSnapshotMsg& out) const;

    // Samples smoothly interpolated positions & velocities of all known live game pieces.
    void sampleEntities(sdk::SimTimeUs renderHostTimeUs, std::vector<sdk::ReplicatedEntity>& out) const;

    // Returns the latest authoritative entities received from the host (for physics replica reconciliation).
    void latestEntities(std::vector<sdk::ReplicatedEntity>& out) const;

    // Removes and returns entity ids not reported by the host within `staleThresholdUs` (recovers from
    // dropped despawn packets or brief blackouts so clients never accumulate phantom game pieces).
    std::vector<std::uint32_t> pruneStaleEntities(sdk::SimTimeUs staleThresholdUs = 2'500'000);

    void reset();

private:
    struct EntityTrack {
        std::uint32_t id = 0;
        std::uint8_t group = 0;
        bool sleeping = false;
        sdk::SimTimeUs prevTimeUs = 0;
        sdk::Vec3 prevPos;
        sdk::Vec3 prevVel;
        sdk::SimTimeUs currTimeUs = 0;
        sdk::Vec3 currPos;
        sdk::Vec3 currVel;
        bool hasPrev = false;
    };

    sdk::SimTimeUs delayUs_;
    sdk::SimTimeUs latestEntityHostTimeUs_ = 0;
    std::deque<sdk::net::WorldCoreSnapshotMsg> coreHistory_;
    std::map<std::uint32_t, EntityTrack> entities_;
};

}  // namespace wpiemu::net
