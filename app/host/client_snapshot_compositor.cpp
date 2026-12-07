#include "host/client_snapshot_compositor.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>

namespace wpiemu::app::host {
namespace {

using sdk::EntityGroupSample;
using sdk::HudValue;
using sdk::Pose3;
using sdk::Quat;
using sdk::ReplicatedEntity;
using sdk::ReplicatedEntityGroupDesc;
using sdk::RobotId;
using sdk::RobotSnapshot;
using sdk::SimSnapshotData;
using sdk::SnapshotBuilder;
using namespace wpiemu::sdk::net;

float smoothstep(float edge0, float edge1, float x) {
    const float t = std::clamp((x - edge0) / std::max(1e-4f, edge1 - edge0), 0.f, 1.f);
    return t * t * (3.f - 2.f * t);
}

Quat nlerpQuat(const Quat& a, const Quat& b, float t) {
    Quat target = b;
    if (a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0.f) {
        target = {-b.x, -b.y, -b.z, -b.w};
    }
    return Quat{a.x + (target.x - a.x) * t, a.y + (target.y - a.y) * t,
                a.z + (target.z - a.z) * t, a.w + (target.w - a.w) * t}
        .normalized();
}

void appendEntityGroups(std::span<const ReplicatedEntityGroupDesc> descs, std::span<const ReplicatedEntity> ents,
                        SimSnapshotData& out) {
    if (ents.empty()) return;

    std::map<std::uint8_t, std::size_t> groupToIndex;
    std::map<std::uint8_t, bool> groupOriented;
    for (const ReplicatedEntityGroupDesc& desc : descs) {
        EntityGroupSample s;
        s.group = desc.name.empty() ? ("group_" + std::to_string(desc.group)) : desc.name;
        s.shape = desc.shape.empty() ? "sphere" : desc.shape;
        s.radiusM = desc.radiusM;
        s.halfExtentsM = desc.halfExtentsM;
        s.color = desc.color.empty() ? "#ffd000" : desc.color;
        groupToIndex[desc.group] = out.entityGroups.size();
        groupOriented[desc.group] = desc.oriented;
        out.entityGroups.push_back(std::move(s));
    }
    for (const ReplicatedEntity& e : ents) {
        auto it = groupToIndex.find(e.group);
        if (it == groupToIndex.end()) {
            EntityGroupSample s;
            s.group = "entity_" + std::to_string(e.group);
            s.shape = "sphere";
            s.radiusM = 0.075f;
            s.color = "#ffd000";
            groupToIndex[e.group] = out.entityGroups.size();
            groupOriented[e.group] = false;
            out.entityGroups.push_back(std::move(s));
            it = groupToIndex.find(e.group);
        }
        EntityGroupSample& g = out.entityGroups[it->second];
        g.positions.push_back(e.position);
        g.entityIds.push_back(e.id);
        if (groupOriented[e.group]) g.orientations.push_back(e.orientation);
    }
}

void applyHostHud(std::span<const HudEntryWire> hostHud, const sdk::IGameState* gameState, SnapshotBuilder& b) {
    for (const HudEntryWire& he : hostHud) {
        if (gameState != nullptr && gameState->isRobotLocalHudKey(he.key)) continue;
        switch (he.kind) {
            case HudWireKind::Number: b.setHud(he.key, he.numberValue); break;
            case HudWireKind::Bool: b.setHud(he.key, he.boolValue); break;
            case HudWireKind::String: b.setHud(he.key, he.stringValue); break;
        }
    }
}

}  // namespace

std::shared_ptr<const sdk::ISimSnapshot> composeClientSnapshot(const ClientSnapshotComposeInput& input) {
    if (input.replicaSnapshot != nullptr) {
        const sdk::ISimSnapshot* base = input.replicaSnapshot;
        SnapshotBuilder b;
        SimSnapshotData& d = b.data();
        d.tick = base->tick();
        d.simTimeUs = base->simTimeUs();
        d.paused = false;
        d.robotConnected = input.connected;
        d.chassis = base->chassis();
        d.wheels.assign(base->wheels().begin(), base->wheels().end());
        d.mechanisms.assign(base->mechanisms().begin(), base->mechanisms().end());
        d.zones.assign(base->zones().begin(), base->zones().end());
        d.cameras.assign(base->cameras().begin(), base->cameras().end());
        d.sensors.assign(base->sensors().begin(), base->sensors().end());
        d.devices.assign(base->devices().begin(), base->devices().end());
        d.warnings.assign(base->warnings().begin(), base->warnings().end());
        d.batteryVoltageV = base->batteryVoltageV();
        d.batteryCurrentA = base->batteryCurrentA();
        d.drivetrainCurrentA = base->drivetrainCurrentA();
        d.mechanismCurrentA = base->mechanismCurrentA();
        d.brownedOut = base->brownedOut();
        d.brownoutCount = base->brownoutCount();
        d.driverStation = base->driverStation();
        d.physicsStats = base->physicsStats();
        d.robots.assign(base->robots().begin(), base->robots().end());

        appendEntityGroups(input.entityGroups, input.sampledEntities, d);

        // Smoothly interpolate OTHER (remote) robots from the jitter-buffered cubic Hermite sample,
        // continuously blending toward the contact-resolved Box3D proxy during bumper-to-bumper contact.
        if (input.sampledCore != nullptr) {
            for (RobotSnapshot& rs : d.robots) {
                if (rs.id == input.assignedRobotId) continue;
                for (const RobotStateWire& rw : input.sampledCore->robots) {
                    if (rw.robotId != rs.id) continue;
                    const float distToOwn = std::hypot(rs.chassis.pose.position.x - input.ownReplicaPose.position.x,
                                                       rs.chassis.pose.position.y - input.ownReplicaPose.position.y);
                    const float alpha = smoothstep(kContactBlendInnerM, kContactBlendOuterM, distToOwn);
                    if (alpha >= 0.999f) {
                        rs.chassis.pose = rw.pose;
                        rs.chassis.linearVelocity = rw.linearVelocity;
                        rs.chassis.angularVelocity = rw.angularVelocity;
                    } else if (alpha > 0.001f) {
                        rs.chassis.pose.position =
                            rs.chassis.pose.position + (rw.pose.position - rs.chassis.pose.position) * alpha;
                        rs.chassis.pose.rotation = nlerpQuat(rs.chassis.pose.rotation, rw.pose.rotation, alpha);
                        rs.chassis.linearVelocity =
                            rs.chassis.linearVelocity + (rw.linearVelocity - rs.chassis.linearVelocity) * alpha;
                        rs.chassis.angularVelocity =
                            rs.chassis.angularVelocity + (rw.angularVelocity - rs.chassis.angularVelocity) * alpha;
                    }
                    const std::size_t nw = std::min(rs.wheels.size(), rw.wheelSteerRad.size());
                    for (std::size_t i = 0; i < nw; ++i) {
                        rs.wheels[i].airborne = true;
                        rs.wheels[i].steerAngleRad = rw.wheelSteerRad[i];
                        if (i < rw.wheelSpinRad.size()) rs.wheels[i].spinAngleRad = rw.wheelSpinRad[i];
                    }
                    break;
                }
            }
        }

        d.matchInfo = input.matchInfo;
        for (const HudValue& hv : base->hud()) b.setHud(hv.key, hv.value);
        applyHostHud(input.hostHud, input.replicaGameState, b);
        return b.build();
    }

    if (input.sampledCore == nullptr) return nullptr;

    SnapshotBuilder b;
    SimSnapshotData& d = b.data();
    d.tick = input.sampledCore->snapshotSeq;
    d.simTimeUs = input.sampledCore->matchSimTimeUs;
    d.robotConnected = input.connected;
    d.matchInfo = input.matchInfo;

    for (const RobotStateWire& rw : input.sampledCore->robots) {
        RobotSnapshot rs;
        rs.id = rw.robotId;
        if (input.knownNames != nullptr) {
            if (const auto nit = input.knownNames->find(rw.robotId); nit != input.knownNames->end()) {
                rs.displayName = nit->second;
            }
        }
        if (rs.displayName.empty()) rs.displayName = "Robot " + std::to_string(rw.robotId.value);
        rs.station = rw.station;
        rs.isLocal = false;
        rs.connected = rw.connected;
        rs.enabled = rw.enabled;
        rs.chassis.name = rs.displayName;
        rs.chassis.pose = rw.pose;
        rs.chassis.linearVelocity = rw.linearVelocity;
        rs.chassis.angularVelocity = rw.angularVelocity;
        if (input.knownSpecs != nullptr) {
            if (const auto sit = input.knownSpecs->find(rw.robotId); sit != input.knownSpecs->end() && sit->second) {
                rs.config = sit->second;
                const auto& wheelSpecs = sit->second->drivetrain.spec.wheels;
                const std::size_t nw = std::min(wheelSpecs.size(), rw.wheelSteerRad.size());
                rs.wheels.reserve(nw);
                for (std::size_t i = 0; i < nw; ++i) {
                    sdk::WheelSample ws;
                    ws.name = wheelSpecs[i].name;
                    ws.airborne = true;
                    ws.steerAngleRad = rw.wheelSteerRad[i];
                    if (i < rw.wheelSpinRad.size()) ws.spinAngleRad = rw.wheelSpinRad[i];
                    rs.wheels.push_back(std::move(ws));
                }
            }
        }
        b.addRobot(std::move(rs));
    }

    appendEntityGroups(input.entityGroups, input.sampledEntities, d);
    applyHostHud(input.hostHud, nullptr, b);
    return b.build();
}

}  // namespace wpiemu::app::host
