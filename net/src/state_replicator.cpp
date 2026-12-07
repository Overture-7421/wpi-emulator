#include "wpiemu/net/state_replicator.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "wpiemu/sdk/core/units.h"

namespace wpiemu::net {
namespace {

using namespace wpiemu::sdk;
using namespace wpiemu::sdk::net;

constexpr float kGravityMps2 = 9.81f;

Quat slerpQuat(const Quat& a, const Quat& b, float t) {
    float dotVal = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    Quat target = b;
    if (dotVal < 0.f) {
        dotVal = -dotVal;
        target = {-b.x, -b.y, -b.z, -b.w};
    }
    if (dotVal > 0.9995f) {
        Quat out{a.x + (target.x - a.x) * t, a.y + (target.y - a.y) * t,
                 a.z + (target.z - a.z) * t, a.w + (target.w - a.w) * t};
        return out.normalized();
    }
    const float theta0 = std::acos(std::clamp(dotVal, -1.f, 1.f));
    const float sinTheta0 = std::sin(theta0);
    const float theta = theta0 * t;
    const float s0 = std::sin(theta0 - theta) / sinTheta0;
    const float s1 = std::sin(theta) / sinTheta0;
    return Quat{a.x * s0 + target.x * s1, a.y * s0 + target.y * s1,
                a.z * s0 + target.z * s1, a.w * s0 + target.w * s1}
        .normalized();
}

// Cubic Hermite spline evaluation over [p0, v0] -> [p1, v1] spanning dtS seconds.
Vec3 hermitePos(const Vec3& p0, const Vec3& v0, const Vec3& p1, const Vec3& v1, float dtS, float t) {
    const float t2 = t * t;
    const float t3 = t2 * t;
    const float h00 = 2.f * t3 - 3.f * t2 + 1.f;
    const float h10 = t3 - 2.f * t2 + t;
    const float h01 = -2.f * t3 + 3.f * t2;
    const float h11 = t3 - t2;
    return p0 * h00 + v0 * (h10 * dtS) + p1 * h01 + v1 * (h11 * dtS);
}

// Shortest-arc angle interpolation for wrapped angles (e.g. swerve steer / wheel spin).
float lerpAngleRad(float a, float b, float t) {
    const float diff = static_cast<float>(wrapAngleRad(static_cast<double>(b - a)));
    return a + diff * t;
}

}  // namespace

// ---- SnapshotBroadcaster --------------------------------------------------------------------

SnapshotBroadcaster::SnapshotBroadcaster() : options_{} {}

SnapshotBroadcaster::SnapshotBroadcaster(Options options) : options_(options) {}

void SnapshotBroadcaster::setEntityGroupDescs(std::span<const ReplicatedEntityGroupDesc> groups) {
    groupOriented_.clear();
    for (const ReplicatedEntityGroupDesc& g : groups) {
        groupOriented_[g.group] = g.oriented;
    }
}

bool SnapshotBroadcaster::isOriented(std::uint8_t group) const {
    const auto it = groupOriented_.find(group);
    return it != groupOriented_.end() && it->second;
}

void SnapshotBroadcaster::reset() {
    tracked_.clear();
    sweepCursor_ = 0;
}

EntityLifecycleMsg SnapshotBroadcaster::buildFullLifecycle(SimTimeUs hostNetTimeUs,
                                                           std::span<const ReplicatedEntity> liveEntities,
                                                           bool syncTracking) {
    EntityLifecycleMsg msg;
    msg.hostNetTimeUs = hostNetTimeUs;
    msg.resetAll = true;
    msg.spawns.reserve(std::min(liveEntities.size(), kMaxLifecycleEntries));
    if (syncTracking) {
        tracked_.clear();
        sweepCursor_ = 0;
    }
    for (const ReplicatedEntity& e : liveEntities) {
        if (msg.spawns.size() >= kMaxLifecycleEntries) break;
        const bool oriented = isOriented(e.group);
        msg.spawns.push_back({e.id, e.group, e.position, e.velocity, oriented, oriented ? e.orientation : Quat{}});
        if (syncTracking) tracked_[e.id] = {e.group, e.position, e.orientation, e.sleeping, 0};
    }
    return msg;
}

EntityBroadcastBatch SnapshotBroadcaster::buildEntityUpdates(
    std::uint32_t snapshotSeq, SimTimeUs hostNetTimeUs, std::span<const ReplicatedEntity> liveEntities) {
    EntityBroadcastBatch batch;

    // 1. Exact reliable lifecycle diff: detect newly spawned and despawned entity ids.
    std::unordered_set<std::uint32_t> liveSet;
    liveSet.reserve(liveEntities.size());

    EntityLifecycleMsg lifecycle;
    lifecycle.hostNetTimeUs = hostNetTimeUs;
    lifecycle.resetAll = false;

    for (const ReplicatedEntity& e : liveEntities) {
        liveSet.insert(e.id);
        if (tracked_.find(e.id) == tracked_.end()) {
            const bool oriented = isOriented(e.group);
            if (lifecycle.spawns.size() < kMaxLifecycleEntries) {
                lifecycle.spawns.push_back(
                    {e.id, e.group, e.position, e.velocity, oriented, oriented ? e.orientation : Quat{}});
            }
            tracked_[e.id] = {e.group, e.position, e.orientation, e.sleeping, snapshotSeq};
        }
    }

    for (auto it = tracked_.begin(); it != tracked_.end();) {
        if (liveSet.find(it->first) == liveSet.end()) {
            if (lifecycle.despawnedIds.size() < kMaxLifecycleEntries) {
                lifecycle.despawnedIds.push_back(it->first);
            }
            it = tracked_.erase(it);
        } else {
            ++it;
        }
    }

    if (!lifecycle.spawns.empty() || !lifecycle.despawnedIds.empty()) {
        batch.lifecycle = std::move(lifecycle);
    }

    // 2. Partition live entities into moving/dirty candidates vs idle sweep candidates.
    const float threshSq = options_.dirtyMoveThresholdM * options_.dirtyMoveThresholdM;
    struct DirtyCandidate {
        const ReplicatedEntity* entity = nullptr;
        int tier = 0;       // 1 = sleep transition, 0 = moving/displaced
        float score = 0.f;  // fairness: staleness * (0.05 + dispSq + 0.02 * speedSq)
    };
    std::vector<DirtyCandidate> dirtyList;
    std::vector<const ReplicatedEntity*> idle;
    dirtyList.reserve(liveEntities.size());
    idle.reserve(liveEntities.size());

    for (const ReplicatedEntity& e : liveEntities) {
        const auto it = tracked_.find(e.id);
        if (it == tracked_.end()) continue;
        const Vec3 d = e.position - it->second.lastSentPos;
        const float dispSq = dot(d, d);
        const bool sleepChanged = (e.sleeping != it->second.lastSleeping);
        bool rotChanged = false;
        if (isOriented(e.group)) {
            const Quat& a = e.orientation;
            const Quat& b = it->second.lastSentRot;
            const float qdot = std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
            rotChanged = (1.f - qdot) > 1e-4f;
        }
        if (dispSq > threshSq || rotChanged || !e.sleeping || sleepChanged) {
            const std::uint32_t age = (snapshotSeq >= it->second.lastSentSeq)
                                          ? std::max<std::uint32_t>(1u, snapshotSeq - it->second.lastSentSeq)
                                          : 1u;
            const float speedSq = dot(e.velocity, e.velocity);
            const float score =
                static_cast<float>(age) * (0.05f + dispSq + (rotChanged ? 0.02f : 0.f) + 0.02f * speedSq);
            dirtyList.push_back({&e, sleepChanged ? 1 : 0, score});
        } else {
            idle.push_back(&e);
        }
    }

    // 3. Always reserve guaranteed slots for idle sleeping sweep so resting pieces NEVER starve!
    const std::size_t totalBudget = options_.maxChunksPerTick * kMaxEntitiesPerChunk;
    const std::size_t guaranteedSweep = std::min({options_.reservedSleepSweep, idle.size(), totalBudget});
    const std::size_t dirtyBudget = totalBudget - guaranteedSweep;

    if (dirtyList.size() > dirtyBudget) {
        std::partial_sort(dirtyList.begin(), dirtyList.begin() + static_cast<std::ptrdiff_t>(dirtyBudget),
                          dirtyList.end(), [](const DirtyCandidate& a, const DirtyCandidate& b) {
                              if (a.tier != b.tier) return a.tier > b.tier;
                              if (a.score != b.score) return a.score > b.score;
                              return a.entity->id < b.entity->id;
                          });
        dirtyList.resize(dirtyBudget);
    }

    std::vector<EntityStateWire> selected;
    selected.reserve(totalBudget);
    for (const DirtyCandidate& c : dirtyList) {
        const ReplicatedEntity& e = *c.entity;
        const bool oriented = isOriented(e.group);
        selected.push_back({e.id, e.group, e.sleeping, e.position, e.velocity, oriented,
                            oriented ? e.orientation : Quat{}});
        tracked_[e.id] = {e.group, e.position, e.orientation, e.sleeping, snapshotSeq};
    }

    const std::size_t sweepCount =
        std::min({idle.size(), std::max(guaranteedSweep, options_.reservedSleepSweep), totalBudget - selected.size()});
    for (std::size_t k = 0; k < sweepCount; ++k) {
        const ReplicatedEntity* e = idle[(sweepCursor_ + k) % idle.size()];
        const bool oriented = isOriented(e->group);
        selected.push_back({e->id, e->group, e->sleeping, e->position, e->velocity, oriented,
                            oriented ? e->orientation : Quat{}});
        tracked_[e->id] = {e->group, e->position, e->orientation, e->sleeping, snapshotSeq};
    }
    if (!idle.empty()) sweepCursor_ = (sweepCursor_ + sweepCount) % idle.size();

    if (selected.empty()) return batch;

    // 4. Slice into MTU-safe chunks (<= kMaxEntitiesPerChunk and <= kMaxChunkPayloadBytes each).
    constexpr std::size_t kChunkHeaderBytes = 16;
    constexpr std::size_t kEntityBaseBytes = 16;
    constexpr std::size_t kEntityQuatBytes = 6;
    constexpr std::size_t kMaxChunkPayloadBytes = 992;

    std::size_t idx = 0;
    while (idx < selected.size() && batch.chunks.size() < options_.maxChunksPerTick) {
        WorldEntityChunkMsg chunk;
        chunk.snapshotSeq = snapshotSeq;
        chunk.hostNetTimeUs = hostNetTimeUs;
        std::size_t bytes = kChunkHeaderBytes;
        while (idx < selected.size() && chunk.entities.size() < kMaxEntitiesPerChunk) {
            const std::size_t entryBytes = kEntityBaseBytes + (selected[idx].hasOrientation ? kEntityQuatBytes : 0);
            if (!chunk.entities.empty() && bytes + entryBytes > kMaxChunkPayloadBytes) break;
            chunk.entities.push_back(selected[idx]);
            bytes += entryBytes;
            ++idx;
        }
        batch.chunks.push_back(std::move(chunk));
    }
    const auto totalChunks = static_cast<std::uint8_t>(batch.chunks.size());
    for (std::size_t ci = 0; ci < batch.chunks.size(); ++ci) {
        batch.chunks[ci].chunkIndex = static_cast<std::uint8_t>(ci);
        batch.chunks[ci].totalChunks = totalChunks;
    }
    return batch;
}

// ---- SnapshotInterpolator -------------------------------------------------------------------

SnapshotInterpolator::SnapshotInterpolator(SimTimeUs interpolationDelayUs)
    : delayUs_(interpolationDelayUs) {}

void SnapshotInterpolator::setEntityGroupDescs(std::span<const ReplicatedEntityGroupDesc> groups) {
    groupFloorMinZ_.clear();
    for (const ReplicatedEntityGroupDesc& g : groups) {
        groupFloorMinZ_[g.group] = std::max(0.01f, g.floorMinZM);
    }
}

float SnapshotInterpolator::floorMinZFor(std::uint8_t group) const {
    const auto it = groupFloorMinZ_.find(group);
    return it != groupFloorMinZ_.end() ? it->second : 0.075f;
}

void SnapshotInterpolator::reset() {
    coreHistory_.clear();
    entities_.clear();
    lastLifecycleResetNetTimeUs_ = 0;
}

void SnapshotInterpolator::clearEntities() { entities_.clear(); }

void SnapshotInterpolator::pushCoreSnapshot(const WorldCoreSnapshotMsg& snap) {
    if (!coreHistory_.empty() &&
        static_cast<std::int32_t>(snap.snapshotSeq - coreHistory_.back().snapshotSeq) <= 0) {
        return;
    }
    coreHistory_.push_back(snap);
    while (coreHistory_.size() > 32) coreHistory_.pop_front();
}

void SnapshotInterpolator::applyLifecycle(const EntityLifecycleMsg& msg) {
    if (msg.resetAll) {
        entities_.clear();
        lastLifecycleResetNetTimeUs_ = msg.hostNetTimeUs;
    }
    for (std::uint32_t id : msg.despawnedIds) entities_.erase(id);
    for (const EntitySpawnWire& sp : msg.spawns) {
        auto& tr = entities_[sp.id];
        tr.id = sp.id;
        tr.group = sp.group;
        tr.sleeping = dot(sp.velocity, sp.velocity) < 1e-4f;
        tr.hasOrientation = sp.hasOrientation;
        tr.currTimeUs = msg.hostNetTimeUs;
        tr.currPos = sp.position;
        tr.currVel = sp.velocity;
        tr.currRot = sp.hasOrientation ? sp.orientation : Quat{};
        tr.prevRot = tr.currRot;
        tr.hasPrev = false;
    }
}

void SnapshotInterpolator::pushEntityChunk(const WorldEntityChunkMsg& chunk) {
    // Reject stale pre-reset chunks; existence (spawn/despawn/reset) is owned strictly by reliable
    // EntityLifecycleMsg so out-of-order unreliable chunks can never resurrect despawned entities!
    if (chunk.hostNetTimeUs < lastLifecycleResetNetTimeUs_) return;
    for (const EntityStateWire& e : chunk.entities) {
        auto it = entities_.find(e.id);
        if (it == entities_.end()) continue;
        EntityTrack& tr = it->second;
        if (chunk.hostNetTimeUs >= tr.currTimeUs) {
            tr.prevTimeUs = tr.currTimeUs;
            tr.prevPos = tr.currPos;
            tr.prevVel = tr.currVel;
            tr.prevRot = tr.currRot;
            tr.hasPrev = (chunk.hostNetTimeUs > tr.currTimeUs);
            tr.currTimeUs = chunk.hostNetTimeUs;
            tr.currPos = e.position;
            tr.currVel = e.velocity;
            tr.hasOrientation = e.hasOrientation;
            tr.currRot = e.hasOrientation ? e.orientation : Quat{};
            tr.sleeping = e.sleeping;
        }
    }
}

bool SnapshotInterpolator::sampleCore(SimTimeUs renderHostNetTimeUs, WorldCoreSnapshotMsg& out) const {
    if (coreHistory_.empty()) return false;
    if (coreHistory_.size() == 1 || renderHostNetTimeUs <= coreHistory_.front().hostNetTimeUs) {
        out = coreHistory_.front();
        return true;
    }
    if (renderHostNetTimeUs >= coreHistory_.back().hostNetTimeUs) {
        // Gentle velocity-damped extrapolation capped at 80 ms if packets briefly stall.
        out = coreHistory_.back();
        const float dtS = static_cast<float>(
                              std::clamp<SimTimeUs>(renderHostNetTimeUs - out.hostNetTimeUs, 0, 80'000)) *
                          1e-6f;
        for (RobotStateWire& r : out.robots) {
            r.pose.position = r.pose.position + r.linearVelocity * dtS;
            const float dyaw = r.angularVelocity.z * dtS;
            if (std::abs(dyaw) > 1e-5f) r.pose.rotation = (Quat::fromYaw(dyaw) * r.pose.rotation).normalized();
        }
        return true;
    }

    // Find bracketing snapshots [a, b] around renderHostNetTimeUs.
    std::size_t bIdx = 1;
    while (bIdx < coreHistory_.size() && coreHistory_[bIdx].hostNetTimeUs < renderHostNetTimeUs) ++bIdx;
    const WorldCoreSnapshotMsg& a = coreHistory_[bIdx - 1];
    const WorldCoreSnapshotMsg& b = coreHistory_[bIdx];
    const SimTimeUs spanUs = std::max<SimTimeUs>(1, b.hostNetTimeUs - a.hostNetTimeUs);
    const float dtS = static_cast<float>(spanUs) * 1e-6f;
    const float t =
        std::clamp(static_cast<float>(renderHostNetTimeUs - a.hostNetTimeUs) / static_cast<float>(spanUs), 0.f, 1.f);
    // Avoid Hermite overshoot across a discrete teleport / reset boundary.
    const bool allowHermite = (a.poseEpoch == b.poseEpoch) && (spanUs <= 200'000);

    out = b;
    for (RobotStateWire& rb : out.robots) {
        for (const RobotStateWire& ra : a.robots) {
            if (ra.robotId != rb.robotId) continue;
            const float jumpDist = length(rb.pose.position - ra.pose.position);
            if (!allowHermite || jumpDist > 1.5f) {
                // Hard teleport (e.g. lobby placement or match reset): snap cleanly on boundary.
                if (t < 0.5f) rb = ra;
                break;
            }
            rb.pose.position = hermitePos(ra.pose.position, ra.linearVelocity, rb.pose.position, rb.linearVelocity,
                                          dtS, t);
            rb.pose.rotation = slerpQuat(ra.pose.rotation, rb.pose.rotation, t);
            rb.linearVelocity = ra.linearVelocity + (rb.linearVelocity - ra.linearVelocity) * t;
            rb.angularVelocity = ra.angularVelocity + (rb.angularVelocity - ra.angularVelocity) * t;
            const std::size_t nw = std::min(ra.wheelSteerRad.size(), rb.wheelSteerRad.size());
            for (std::size_t i = 0; i < nw; ++i) {
                rb.wheelSteerRad[i] = lerpAngleRad(ra.wheelSteerRad[i], rb.wheelSteerRad[i], t);
                if (i < ra.wheelSpinRad.size() && i < rb.wheelSpinRad.size()) {
                    rb.wheelSpinRad[i] = lerpAngleRad(ra.wheelSpinRad[i], rb.wheelSpinRad[i], t);
                }
            }
            const std::size_t nm = std::min(ra.mechanismPositions.size(), rb.mechanismPositions.size());
            for (std::size_t i = 0; i < nm; ++i) {
                rb.mechanismPositions[i] =
                    ra.mechanismPositions[i] + (rb.mechanismPositions[i] - ra.mechanismPositions[i]) * t;
            }
            break;
        }
    }
    return true;
}

void SnapshotInterpolator::sampleEntities(SimTimeUs renderHostNetTimeUs, std::vector<ReplicatedEntity>& out) const {
    out.clear();
    out.reserve(entities_.size());
    for (const auto& [id, tr] : entities_) {
        ReplicatedEntity e;
        e.id = tr.id;
        e.group = tr.group;
        e.sleeping = tr.sleeping;
        const float floorZ = floorMinZFor(tr.group);

        if (tr.hasPrev && renderHostNetTimeUs >= tr.prevTimeUs && renderHostNetTimeUs <= tr.currTimeUs &&
            tr.currTimeUs > tr.prevTimeUs && (tr.currTimeUs - tr.prevTimeUs) <= 250'000) {
            const float spanS = static_cast<float>(tr.currTimeUs - tr.prevTimeUs) * 1e-6f;
            const float t = static_cast<float>(renderHostNetTimeUs - tr.prevTimeUs) /
                            static_cast<float>(tr.currTimeUs - tr.prevTimeUs);
            // Hermite interpolation naturally reproduces parabolic gravity arcs (since quadratic
            // position + linear velocity is exact in a cubic Hermite spline!) and smooth floor curves.
            e.position = hermitePos(tr.prevPos, tr.prevVel, tr.currPos, tr.currVel, spanS, t);
            e.velocity = tr.prevVel + (tr.currVel - tr.prevVel) * t;
            e.orientation = tr.hasOrientation ? slerpQuat(tr.prevRot, tr.currRot, t) : Quat{};
            if (e.position.z < floorZ) e.position.z = floorZ;
        } else if (!tr.sleeping && renderHostNetTimeUs > tr.currTimeUs) {
            const float dtS =
                static_cast<float>(std::clamp<SimTimeUs>(renderHostNetTimeUs - tr.currTimeUs, 0, 80'000)) * 1e-6f;
            e.position = tr.currPos + tr.currVel * dtS;
            e.velocity = tr.currVel;
            e.orientation = tr.hasOrientation ? tr.currRot : Quat{};
            if (tr.currPos.z > floorZ + 0.03f || std::abs(tr.currVel.z) > 0.25f) {
                e.position.z -= 0.5f * kGravityMps2 * dtS * dtS;
                e.velocity.z -= kGravityMps2 * dtS;
            }
            if (e.position.z < floorZ) {
                e.position.z = floorZ;
                if (e.velocity.z < 0.f) e.velocity.z = 0.f;
            }
        } else {
            e.position = tr.currPos;
            e.velocity = tr.currVel;
            e.orientation = tr.hasOrientation ? tr.currRot : Quat{};
        }
        out.push_back(e);
    }
}

void SnapshotInterpolator::latestEntities(std::vector<ReplicatedEntity>& out) const {
    out.clear();
    out.reserve(entities_.size());
    for (const auto& [id, tr] : entities_) {
        out.push_back({tr.id, tr.group, tr.currPos, tr.currVel, tr.sleeping,
                       tr.hasOrientation ? tr.currRot : Quat{}});
    }
}

}  // namespace wpiemu::net
