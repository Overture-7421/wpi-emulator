#include "wpiemu/net/state_replicator.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace wpiemu::net {
namespace {

using namespace wpiemu::sdk;
using namespace wpiemu::sdk::net;

Quat slerpQuat(const Quat& a, const Quat& b, float t) {
    float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    Quat target = b;
    if (dot < 0.f) {
        dot = -dot;
        target = {-b.x, -b.y, -b.z, -b.w};
    }
    Quat out{a.x + (target.x - a.x) * t, a.y + (target.y - a.y) * t,
             a.z + (target.z - a.z) * t, a.w + (target.w - a.w) * t};
    const float len = std::sqrt(out.x * out.x + out.y * out.y + out.z * out.z + out.w * out.w);
    if (len > 1e-6f) {
        out.x /= len;
        out.y /= len;
        out.z /= len;
        out.w /= len;
    } else {
        out = Quat{};
    }
    return out;
}

}  // namespace

// ---- SnapshotBroadcaster --------------------------------------------------------------------

SnapshotBroadcaster::SnapshotBroadcaster() : options_{} {}

SnapshotBroadcaster::SnapshotBroadcaster(Options options) : options_(options) {}

void SnapshotBroadcaster::reset() {
    tracked_.clear();
    recentDespawns_.clear();
    sweepCursor_ = 0;
}

std::vector<WorldEntityChunkMsg> SnapshotBroadcaster::buildEntityChunks(
    std::uint32_t snapshotSeq, SimTimeUs hostSimTimeUs, std::span<const ReplicatedEntity> liveEntities) {
    // 1. Identify newly despawned ids and keep them in a 6-tick redundant ring so unreliable UDP loss
    //    cannot leave phantom pieces on clients; cancel any pending despawn if an id is re-spawned.
    std::unordered_set<std::uint32_t> liveSet;
    liveSet.reserve(liveEntities.size());
    for (const ReplicatedEntity& e : liveEntities) {
        liveSet.insert(e.id);
        recentDespawns_.erase(e.id);
    }

    for (auto it = tracked_.begin(); it != tracked_.end();) {
        if (liveSet.find(it->first) == liveSet.end()) {
            recentDespawns_[it->first] = 6;  // re-send across 6 consecutive 50 Hz ticks (~120 ms)
            it = tracked_.erase(it);
        } else {
            ++it;
        }
    }

    std::vector<std::uint32_t> despawned;
    despawned.reserve(recentDespawns_.size());
    for (auto it = recentDespawns_.begin(); it != recentDespawns_.end();) {
        despawned.push_back(it->first);
        if (--(it->second) <= 0) it = recentDespawns_.erase(it);
        else ++it;
    }

    // 2. Partition live entities into prioritized dirty candidates vs idle sweep candidates.
    // Never update `tracked_` until after budget truncation so dropped entities stay dirty on the next tick.
    const float threshSq = options_.dirtyMoveThresholdM * options_.dirtyMoveThresholdM;
    struct DirtyCandidate {
        const ReplicatedEntity* entity = nullptr;
        int tier = 0;       // 2 = never sent, 1 = sleep transition, 0 = moving/displaced
        float score = 0.f;  // fairness score: staleness * (0.05 + displacementSq + 0.02 * speedSq)
    };
    std::vector<DirtyCandidate> dirtyList;
    std::vector<const ReplicatedEntity*> idle;
    dirtyList.reserve(liveEntities.size());
    idle.reserve(liveEntities.size());

    for (const ReplicatedEntity& e : liveEntities) {
        const auto it = tracked_.find(e.id);
        if (it == tracked_.end()) {
            dirtyList.push_back({&e, 2, 1e6f});
            continue;
        }
        const Vec3 d = e.position - it->second.lastSentPos;
        const float dispSq = dot(d, d);
        const bool sleepChanged = (e.sleeping != it->second.lastSleeping);
        if (dispSq > threshSq || !e.sleeping || sleepChanged) {
            const std::uint32_t age = (snapshotSeq >= it->second.lastSentSeq)
                                          ? std::max<std::uint32_t>(1u, snapshotSeq - it->second.lastSentSeq)
                                          : 1u;
            const float speedSq = dot(e.velocity, e.velocity);
            const float score = static_cast<float>(age) * (0.05f + dispSq + 0.02f * speedSq);
            dirtyList.push_back({&e, sleepChanged ? 1 : 0, score});
        } else {
            idle.push_back(&e);
        }
    }

    const std::size_t budget = options_.maxChunksPerTick * kMaxEntitiesPerChunk;
    if (dirtyList.size() > budget) {
        std::partial_sort(dirtyList.begin(), dirtyList.begin() + static_cast<std::ptrdiff_t>(budget), dirtyList.end(),
                          [](const DirtyCandidate& a, const DirtyCandidate& b) {
                              if (a.tier != b.tier) return a.tier > b.tier;
                              if (a.score != b.score) return a.score > b.score;
                              return a.entity->id < b.entity->id;
                          });
        dirtyList.resize(budget);
    }

    std::vector<EntityStateWire> selected;
    selected.reserve(budget);
    for (const DirtyCandidate& c : dirtyList) {
        const ReplicatedEntity& e = *c.entity;
        selected.push_back({e.id, e.group, e.sleeping, e.position, e.velocity});
        tracked_[e.id] = {e.position, e.sleeping, snapshotSeq};
    }

    // 3. Round-robin sweep of sleeping/idle entities so late joiners & packet loss converge smoothly
    const std::size_t sweepCount = std::min({options_.sleepSweepPerTick, idle.size(),
                                             selected.size() < budget ? (budget - selected.size()) : std::size_t{0}});
    for (std::size_t k = 0; k < sweepCount; ++k) {
        const ReplicatedEntity* e = idle[(sweepCursor_ + k) % idle.size()];
        selected.push_back({e->id, e->group, e->sleeping, e->position, e->velocity});
        tracked_[e->id] = {e->position, e->sleeping, snapshotSeq};
    }
    if (!idle.empty()) sweepCursor_ = (sweepCursor_ + sweepCount) % idle.size();

    // 4. Slice into MTU-safe chunks (<= kMaxEntitiesPerChunk each)
    std::vector<WorldEntityChunkMsg> chunks;
    if (selected.empty() && despawned.empty()) return chunks;

    const std::size_t entityChunks =
        selected.empty() ? 0 : ((selected.size() + kMaxEntitiesPerChunk - 1) / kMaxEntitiesPerChunk);
    const std::size_t despawnChunks =
        despawned.empty() ? 0 : ((despawned.size() + kMaxDespawnsPerChunk - 1) / kMaxDespawnsPerChunk);
    const std::size_t totalChunks = std::max<std::size_t>(1, std::max(entityChunks, despawnChunks));

    chunks.reserve(totalChunks);
    for (std::size_t ci = 0; ci < totalChunks; ++ci) {
        WorldEntityChunkMsg chunk;
        chunk.snapshotSeq = snapshotSeq;
        chunk.hostSimTimeUs = hostSimTimeUs;
        chunk.chunkIndex = static_cast<std::uint8_t>(ci);
        chunk.totalChunks = static_cast<std::uint8_t>(totalChunks);
        chunk.completeSweep = (totalChunks == 1 && selected.size() == liveEntities.size());

        const std::size_t eBegin = ci * kMaxEntitiesPerChunk;
        if (eBegin < selected.size()) {
            const std::size_t eEnd = std::min(selected.size(), eBegin + kMaxEntitiesPerChunk);
            chunk.entities.assign(selected.begin() + static_cast<std::ptrdiff_t>(eBegin),
                                  selected.begin() + static_cast<std::ptrdiff_t>(eEnd));
        }
        const std::size_t dBegin = ci * kMaxDespawnsPerChunk;
        if (dBegin < despawned.size()) {
            const std::size_t dEnd = std::min(despawned.size(), dBegin + kMaxDespawnsPerChunk);
            chunk.despawnedIds.assign(despawned.begin() + static_cast<std::ptrdiff_t>(dBegin),
                                      despawned.begin() + static_cast<std::ptrdiff_t>(dEnd));
        }
        chunks.push_back(std::move(chunk));
    }
    return chunks;
}

// ---- SnapshotInterpolator -------------------------------------------------------------------

SnapshotInterpolator::SnapshotInterpolator(SimTimeUs interpolationDelayUs)
    : delayUs_(interpolationDelayUs) {}

void SnapshotInterpolator::reset() {
    coreHistory_.clear();
    entities_.clear();
    latestEntityHostTimeUs_ = 0;
}

void SnapshotInterpolator::pushCoreSnapshot(const WorldCoreSnapshotMsg& snap) {
    if (!coreHistory_.empty() &&
        static_cast<std::int32_t>(snap.snapshotSeq - coreHistory_.back().snapshotSeq) <= 0) {
        return;
    }
    coreHistory_.push_back(snap);
    while (coreHistory_.size() > 32) coreHistory_.pop_front();
}

void SnapshotInterpolator::pushEntityChunk(const WorldEntityChunkMsg& chunk) {
    // If host sim time jumped backwards significantly (e.g. host reset match), drop old entity tracks.
    if (latestEntityHostTimeUs_ > 0 && chunk.hostSimTimeUs + 500'000 < latestEntityHostTimeUs_) {
        entities_.clear();
        latestEntityHostTimeUs_ = chunk.hostSimTimeUs;
    } else if (chunk.hostSimTimeUs > latestEntityHostTimeUs_) {
        latestEntityHostTimeUs_ = chunk.hostSimTimeUs;
    }

    for (std::uint32_t id : chunk.despawnedIds) entities_.erase(id);

    if (chunk.completeSweep) {
        std::unordered_set<std::uint32_t> keep;
        keep.reserve(chunk.entities.size());
        for (const EntityStateWire& e : chunk.entities) keep.insert(e.id);
        for (auto it = entities_.begin(); it != entities_.end();) {
            if (keep.find(it->first) == keep.end()) it = entities_.erase(it);
            else ++it;
        }
    }

    for (const EntityStateWire& e : chunk.entities) {
        auto& tr = entities_[e.id];
        if (tr.id == 0) {
            tr.id = e.id;
            tr.group = e.group;
            tr.sleeping = e.sleeping;
            tr.currTimeUs = chunk.hostSimTimeUs;
            tr.currPos = e.position;
            tr.currVel = e.velocity;
            tr.hasPrev = false;
        } else if (chunk.hostSimTimeUs >= tr.currTimeUs) {
            tr.prevTimeUs = tr.currTimeUs;
            tr.prevPos = tr.currPos;
            tr.prevVel = tr.currVel;
            tr.hasPrev = true;
            tr.currTimeUs = chunk.hostSimTimeUs;
            tr.currPos = e.position;
            tr.currVel = e.velocity;
            tr.sleeping = e.sleeping;
        }
    }
}

bool SnapshotInterpolator::sampleCore(SimTimeUs renderHostTimeUs, WorldCoreSnapshotMsg& out) const {
    if (coreHistory_.empty()) return false;
    if (coreHistory_.size() == 1 || renderHostTimeUs <= coreHistory_.front().hostSimTimeUs) {
        out = coreHistory_.front();
        return true;
    }
    if (renderHostTimeUs >= coreHistory_.back().hostSimTimeUs) {
        // Clamp mild extrapolation to 120 ms so packets lost briefly don't freeze visuals or fly off-field
        out = coreHistory_.back();
        const float dtS = static_cast<float>(
            std::clamp<SimTimeUs>(renderHostTimeUs - out.hostSimTimeUs, 0, 120'000)) * 1e-6f;
        for (RobotStateWire& r : out.robots) {
            r.pose.position = r.pose.position + r.linearVelocity * dtS;
            const float dyaw = r.angularVelocity.z * dtS;
            if (std::abs(dyaw) > 1e-5f) r.pose.rotation = Quat::fromYaw(dyaw) * r.pose.rotation;
        }
        return true;
    }

    // Find bracketing pair [a, b]
    std::size_t bIdx = 1;
    while (bIdx < coreHistory_.size() && coreHistory_[bIdx].hostSimTimeUs < renderHostTimeUs) ++bIdx;
    const WorldCoreSnapshotMsg& a = coreHistory_[bIdx - 1];
    const WorldCoreSnapshotMsg& b = coreHistory_[bIdx];
    const SimTimeUs span = std::max<SimTimeUs>(1, b.hostSimTimeUs - a.hostSimTimeUs);
    const float t = std::clamp(static_cast<float>(renderHostTimeUs - a.hostSimTimeUs) / static_cast<float>(span), 0.f, 1.f);

    out = b;
    for (RobotStateWire& rb : out.robots) {
        for (const RobotStateWire& ra : a.robots) {
            if (ra.robotId != rb.robotId) continue;
            rb.pose.position = ra.pose.position + (rb.pose.position - ra.pose.position) * t;
            rb.pose.rotation = slerpQuat(ra.pose.rotation, rb.pose.rotation, t);
            rb.linearVelocity = ra.linearVelocity + (rb.linearVelocity - ra.linearVelocity) * t;
            rb.angularVelocity = ra.angularVelocity + (rb.angularVelocity - ra.angularVelocity) * t;
            const std::size_t nw = std::min(ra.wheelSteerRad.size(), rb.wheelSteerRad.size());
            for (std::size_t i = 0; i < nw; ++i)
                rb.wheelSteerRad[i] = ra.wheelSteerRad[i] + (rb.wheelSteerRad[i] - ra.wheelSteerRad[i]) * t;
            const std::size_t nm = std::min(ra.mechanismPositions.size(), rb.mechanismPositions.size());
            for (std::size_t i = 0; i < nm; ++i)
                rb.mechanismPositions[i] =
                    ra.mechanismPositions[i] + (rb.mechanismPositions[i] - ra.mechanismPositions[i]) * t;
            break;
        }
    }
    return true;
}

void SnapshotInterpolator::sampleEntities(SimTimeUs renderHostTimeUs, std::vector<ReplicatedEntity>& out) const {
    out.clear();
    out.reserve(entities_.size());
    for (const auto& [id, tr] : entities_) {
        ReplicatedEntity e;
        e.id = tr.id;
        e.group = tr.group;
        e.sleeping = tr.sleeping;
        if (tr.hasPrev && renderHostTimeUs >= tr.prevTimeUs && renderHostTimeUs <= tr.currTimeUs &&
            tr.currTimeUs > tr.prevTimeUs && (tr.currTimeUs - tr.prevTimeUs) <= 250'000) {
            const float t = static_cast<float>(renderHostTimeUs - tr.prevTimeUs) /
                            static_cast<float>(tr.currTimeUs - tr.prevTimeUs);
            e.position = tr.prevPos + (tr.currPos - tr.prevPos) * t;
            e.velocity = tr.prevVel + (tr.currVel - tr.prevVel) * t;
        } else if (!tr.sleeping && renderHostTimeUs > tr.currTimeUs) {
            const float dtS =
                static_cast<float>(std::clamp<SimTimeUs>(renderHostTimeUs - tr.currTimeUs, 0, 100'000)) * 1e-6f;
            e.position = tr.currPos + tr.currVel * dtS;
            e.velocity = tr.currVel;
        } else {
            e.position = tr.currPos;
            e.velocity = tr.currVel;
        }
        out.push_back(e);
    }
}

void SnapshotInterpolator::latestEntities(std::vector<ReplicatedEntity>& out) const {
    out.clear();
    out.reserve(entities_.size());
    for (const auto& [id, tr] : entities_) {
        out.push_back({tr.id, tr.group, tr.currPos, tr.currVel, tr.sleeping});
    }
}

std::vector<std::uint32_t> SnapshotInterpolator::pruneStaleEntities(SimTimeUs staleThresholdUs) {
    std::vector<std::uint32_t> removed;
    if (latestEntityHostTimeUs_ <= staleThresholdUs) return removed;
    const SimTimeUs cutoff = latestEntityHostTimeUs_ - staleThresholdUs;
    for (auto it = entities_.begin(); it != entities_.end();) {
        if (it->second.currTimeUs < cutoff) {
            removed.push_back(it->first);
            it = entities_.erase(it);
        } else {
            ++it;
        }
    }
    return removed;
}

}  // namespace wpiemu::net
