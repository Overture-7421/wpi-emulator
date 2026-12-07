#include "wpiemu/net/match_codec.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace wpiemu::net {
namespace {

using namespace wpiemu::sdk;
using namespace wpiemu::sdk::net;

// Quantization scales for compact MTU-safe snapshots:
// Position offset by (-8.5, -4.5, 0) m -> int16 at 0.5 mm covers [-7.88, +24.88] m x [-11.88, +20.88] m x [-16.38, +16.38] m.
constexpr float kPosOriginX = 8.5f;
constexpr float kPosOriginY = 4.5f;
constexpr float kPosScale = 2000.0f;    // 0.5 mm resolution
constexpr float kVelScale = 1000.0f;    // 1 mm/s resolution (+-32.767 m/s)
constexpr float kAngVelScale = 1000.0f; // 0.001 rad/s (+-32.767 rad/s)
constexpr float kAngleScale = 1000.0f;  // 0.001 rad (+-32.767 rad)

std::int16_t quantize16(float value, float scale) {
    if (!std::isfinite(value)) return 0;
    const double scaled = std::round(static_cast<double>(value) * static_cast<double>(scale));
    return static_cast<std::int16_t>(std::clamp(scaled, -32767.0, 32767.0));
}

float dequantize16(std::int16_t q, float scale) {
    return static_cast<float>(q) / scale;
}

class Writer {
public:
    explicit Writer(std::vector<std::byte>& buf) : buf_(buf) {}

    bool ok() const { return !failed_; }
    const std::string& error() const { return err_; }
    void fail(std::string reason) {
        if (!failed_) {
            failed_ = true;
            err_ = std::move(reason);
        }
    }

    void u8(std::uint8_t v) { buf_.push_back(static_cast<std::byte>(v)); }
    void flag(bool v) { u8(v ? 1u : 0u); }

    void u16(std::uint16_t v) {
        u8(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
        u8(static_cast<std::uint8_t>(v & 0xFFu));
    }
    void i16(std::int16_t v) { u16(static_cast<std::uint16_t>(v)); }

    void u32(std::uint32_t v) {
        u8(static_cast<std::uint8_t>((v >> 24) & 0xFFu));
        u8(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
        u8(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
        u8(static_cast<std::uint8_t>(v & 0xFFu));
    }
    void i32(std::int32_t v) { u32(static_cast<std::uint32_t>(v)); }

    void u64(std::uint64_t v) {
        u32(static_cast<std::uint32_t>(v >> 32));
        u32(static_cast<std::uint32_t>(v & 0xFFFFFFFFu));
    }
    void i64(std::int64_t v) { u64(static_cast<std::uint64_t>(v)); }

    void f32(float v) {
        if (!std::isfinite(v)) v = 0.f;
        std::uint32_t bits = 0;
        std::memcpy(&bits, &v, sizeof(bits));
        u32(bits);
    }
    void f64(double v) {
        if (!std::isfinite(v)) v = 0.0;
        std::uint64_t bits = 0;
        std::memcpy(&bits, &v, sizeof(bits));
        u64(bits);
    }

    void bytes(std::span<const std::uint8_t> b) {
        const std::size_t off = buf_.size();
        buf_.resize(off + b.size());
        if (!b.empty()) std::memcpy(buf_.data() + off, b.data(), b.size());
    }

    void str(std::string_view s, std::size_t maxLen, const char* what) {
        if (s.size() > maxLen) {
            fail(std::string(what) + " exceeds wire size cap");
            return;
        }
        u32(static_cast<std::uint32_t>(s.size()));
        const std::size_t off = buf_.size();
        buf_.resize(off + s.size());
        if (!s.empty()) std::memcpy(buf_.data() + off, s.data(), s.size());
    }

    void quantPos(const Vec3& p) {
        i16(quantize16(p.x - kPosOriginX, kPosScale));
        i16(quantize16(p.y - kPosOriginY, kPosScale));
        i16(quantize16(p.z, kPosScale));
    }

    void quantVel(const Vec3& v) {
        i16(quantize16(v.x, kVelScale));
        i16(quantize16(v.y, kVelScale));
        i16(quantize16(v.z, kVelScale));
    }

    void quantQuat(Quat q) {
        // Normalize & force w >= 0 so 3 signed 16-bit components (x,y,z) reconstruct w = sqrt(1 - x^2 - y^2 - z^2).
        const float len = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (len > 1e-6f && std::isfinite(len)) {
            q.x /= len;
            q.y /= len;
            q.z /= len;
            q.w /= len;
        } else {
            q = Quat{};
        }
        if (q.w < 0.f) {
            q.x = -q.x;
            q.y = -q.y;
            q.z = -q.z;
            q.w = -q.w;
        }
        i16(quantize16(q.x, 32767.f));
        i16(quantize16(q.y, 32767.f));
        i16(quantize16(q.z, 32767.f));
    }

private:
    std::vector<std::byte>& buf_;
    bool failed_ = false;
    std::string err_;
};

class Reader {
public:
    explicit Reader(std::span<const std::byte> data) : data_(data) {}

    bool ok() const { return !failed_; }
    const std::string& error() const { return err_; }
    std::size_t remaining() const { return failed_ ? 0 : (data_.size() - pos_); }
    void fail(std::string reason) {
        if (!failed_) {
            failed_ = true;
            err_ = std::move(reason);
        }
    }

    std::uint8_t u8() {
        if (remaining() < 1) {
            fail("unexpected end of frame");
            return 0;
        }
        return std::to_integer<std::uint8_t>(data_[pos_++]);
    }
    bool flag() {
        const std::uint8_t v = u8();
        if (v > 1) fail("invalid boolean byte");
        return v != 0;
    }

    std::uint16_t u16() {
        if (remaining() < 2) {
            fail("unexpected end of frame");
            return 0;
        }
        const std::uint16_t hi = std::to_integer<std::uint8_t>(data_[pos_++]);
        const std::uint16_t lo = std::to_integer<std::uint8_t>(data_[pos_++]);
        return static_cast<std::uint16_t>((hi << 8) | lo);
    }
    std::int16_t i16() { return static_cast<std::int16_t>(u16()); }

    std::uint32_t u32() {
        if (remaining() < 4) {
            fail("unexpected end of frame");
            return 0;
        }
        std::uint32_t v = 0;
        for (int i = 0; i < 4; ++i) v = (v << 8) | std::to_integer<std::uint8_t>(data_[pos_++]);
        return v;
    }
    std::int32_t i32() { return static_cast<std::int32_t>(u32()); }

    std::uint64_t u64() {
        const std::uint64_t hi = u32();
        const std::uint64_t lo = u32();
        return (hi << 32) | lo;
    }
    std::int64_t i64() { return static_cast<std::int64_t>(u64()); }

    float f32() {
        const std::uint32_t bits = u32();
        float v = 0.f;
        std::memcpy(&v, &bits, sizeof(v));
        if (!std::isfinite(v)) {
            fail("non-finite float32 in frame");
            return 0.f;
        }
        return v;
    }
    double f64() {
        const std::uint64_t bits = u64();
        double v = 0.0;
        std::memcpy(&v, &bits, sizeof(v));
        if (!std::isfinite(v)) {
            fail("non-finite float64 in frame");
            return 0.0;
        }
        return v;
    }

    void bytes(std::span<std::uint8_t> out) {
        if (remaining() < out.size()) {
            fail("unexpected end of frame");
            return;
        }
        if (!out.empty()) std::memcpy(out.data(), data_.data() + pos_, out.size());
        pos_ += out.size();
    }

    std::string str(std::size_t maxLen, const char* what) {
        const std::uint32_t len = u32();
        if (!ok()) return {};
        if (len > maxLen || len > remaining()) {
            fail(std::string(what) + " length invalid or truncated");
            return {};
        }
        std::string s(len, '\0');
        if (len > 0) std::memcpy(s.data(), data_.data() + pos_, len);
        pos_ += len;
        return s;
    }

    template <class Enum>
    Enum boundedEnum(std::uint8_t maxVal, const char* what) {
        const std::uint8_t v = u8();
        if (v > maxVal) {
            fail(std::string(what) + " enum out of range");
            return static_cast<Enum>(0);
        }
        return static_cast<Enum>(v);
    }

    Vec3 quantPos() {
        const float x = dequantize16(i16(), kPosScale) + kPosOriginX;
        const float y = dequantize16(i16(), kPosScale) + kPosOriginY;
        const float z = dequantize16(i16(), kPosScale);
        return {x, y, z};
    }

    Vec3 quantVel() {
        return {dequantize16(i16(), kVelScale), dequantize16(i16(), kVelScale), dequantize16(i16(), kVelScale)};
    }

    Quat quantQuat() {
        const float x = dequantize16(i16(), 32767.f);
        const float y = dequantize16(i16(), 32767.f);
        const float z = dequantize16(i16(), 32767.f);
        const float w2 = std::max(0.f, 1.f - (x * x + y * y + z * z));
        return Quat{x, y, z, std::sqrt(w2)}.normalized();
    }

private:
    std::span<const std::byte> data_;
    std::size_t pos_ = 0;
    bool failed_ = false;
    std::string err_;
};

void writeTimeline(Writer& w, const MatchTimelineWire& t) {
    w.f32(t.countdownS);
    w.f32(t.autoS);
    w.f32(t.gapS);
    w.f32(t.teleopS);
}

MatchTimelineWire readTimeline(Reader& r) {
    MatchTimelineWire t;
    t.countdownS = r.f32();
    t.autoS = r.f32();
    t.gapS = r.f32();
    t.teleopS = r.f32();
    return t;
}

void writeEntityGroupDesc(Writer& w, const ReplicatedEntityGroupDesc& g) {
    w.u8(g.group);
    w.str(g.name, 48, "group.name");
    w.str(g.shape, 16, "group.shape");
    w.f32(g.radiusM);
    w.f32(g.halfExtentsM.x);
    w.f32(g.halfExtentsM.y);
    w.f32(g.halfExtentsM.z);
    w.str(g.color, 24, "group.color");
    w.f32(g.floorMinZM);
    w.flag(g.oriented);
}

ReplicatedEntityGroupDesc readEntityGroupDesc(Reader& r) {
    ReplicatedEntityGroupDesc g;
    g.group = r.u8();
    g.name = r.str(48, "group.name");
    g.shape = r.str(16, "group.shape");
    g.radiusM = r.f32();
    g.halfExtentsM.x = r.f32();
    g.halfExtentsM.y = r.f32();
    g.halfExtentsM.z = r.f32();
    g.color = r.str(24, "group.color");
    g.floorMinZM = r.f32();
    g.oriented = r.flag();
    return g;
}

}  // namespace

Status encodeMatchMessage(const MatchMessage& msg, std::vector<std::byte>& out) {
    const std::size_t start = out.size();
    Writer w(out);

    std::visit(
        [&](const auto& m) {
            using T = std::decay_t<decltype(m)>;
            if constexpr (std::is_same_v<T, JoinRequestMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::JoinRequest));
                w.u16(m.protocolVersion);
                w.str(m.appVersion, kMaxAppVersionBytes, "appVersion");
                w.str(m.displayName, kMaxDisplayNameBytes, "displayName");
                w.u8(static_cast<std::uint8_t>(m.role));
                w.u8(static_cast<std::uint8_t>(m.preferredAlliance));
                w.flag(m.hasRejoinToken);
                if (m.hasRejoinToken) w.bytes(m.rejoinToken);
                w.flag(m.hasStartPose);
                if (m.hasStartPose) {
                    w.f32(m.startPose.xM);
                    w.f32(m.startPose.yM);
                    w.f32(m.startPose.headingRad);
                }
                w.str(m.robotConfigJson, kMaxRobotSpecJsonBytes, "robotConfigJson");
            } else if constexpr (std::is_same_v<T, JoinAcceptMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::JoinAccept));
                w.u16(m.assignedPeerId);
                w.u32(m.assignedRobotId.value);
                w.u8(static_cast<std::uint8_t>(m.assignedStation));
                w.u8(static_cast<std::uint8_t>(m.role));
                w.bytes(m.rejoinToken);
                w.str(m.gamePluginId, kMaxGameIdBytes, "gamePluginId");
                writeTimeline(w, m.timeline);
                w.bytes(m.broadcastKey);
                w.bytes(m.hostSignPublicKey);
                w.i64(m.hostNetTimeUs);
                w.u32(m.poseEpoch);
                if (m.entityGroups.size() > kMaxEntityGroups) {
                    w.fail("entity groups exceed cap");
                    return;
                }
                w.u8(static_cast<std::uint8_t>(m.entityGroups.size()));
                for (const ReplicatedEntityGroupDesc& g : m.entityGroups) writeEntityGroupDesc(w, g);
            } else if constexpr (std::is_same_v<T, JoinRejectMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::JoinReject));
                w.u8(static_cast<std::uint8_t>(m.reason));
                w.str(m.detail, kMaxDetailBytes, "detail");
            } else if constexpr (std::is_same_v<T, RosterUpdateMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::RosterUpdate));
                w.u16(m.hostPeerId);
                w.flag(m.spectatorsEnabled);
                w.u8(static_cast<std::uint8_t>(m.matchPhase));
                if (m.entries.size() > kMaxPeersPerRoom) {
                    w.fail("roster exceeds max peers");
                    return;
                }
                w.u8(static_cast<std::uint8_t>(m.entries.size()));
                for (const RosterEntryWire& e : m.entries) {
                    w.u16(e.peerId);
                    w.u32(e.robotId.value);
                    w.str(e.displayName, kMaxDisplayNameBytes, "entry.displayName");
                    w.u8(static_cast<std::uint8_t>(e.role));
                    w.u8(static_cast<std::uint8_t>(e.station));
                    w.flag(e.ready);
                    w.flag(e.connected);
                }
            } else if constexpr (std::is_same_v<T, RobotSpecSyncMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::RobotSpecSync));
                w.u32(m.robotId.value);
                w.u8(static_cast<std::uint8_t>(m.station));
                w.str(m.displayName, kMaxDisplayNameBytes, "displayName");
                w.str(m.robotConfigJson, kMaxRobotSpecJsonBytes, "robotConfigJson");
                w.flag(m.hasStartPose);
                if (m.hasStartPose) {
                    w.f32(m.startPose.xM);
                    w.f32(m.startPose.yM);
                    w.f32(m.startPose.headingRad);
                }
            } else if constexpr (std::is_same_v<T, RobotRemovedMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::RobotRemoved));
                w.u32(m.robotId.value);
            } else if constexpr (std::is_same_v<T, ClientLobbySetupMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::ClientLobbySetup));
                w.flag(m.changeAlliance);
                w.u8(static_cast<std::uint8_t>(m.preferredAlliance));
                w.flag(m.hasStartPose);
                if (m.hasStartPose) {
                    w.f32(m.startPose.xM);
                    w.f32(m.startPose.yM);
                    w.f32(m.startPose.headingRad);
                }
            } else if constexpr (std::is_same_v<T, LobbySetupResultMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::LobbySetupResult));
                w.flag(m.accepted);
                w.u8(static_cast<std::uint8_t>(m.assignedStation));
                w.f32(m.effectiveStartPose.xM);
                w.f32(m.effectiveStartPose.yM);
                w.f32(m.effectiveStartPose.headingRad);
                w.str(m.detail, kMaxDetailBytes, "detail");
            } else if constexpr (std::is_same_v<T, ReadyStateMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::ReadyState));
                w.flag(m.ready);
            } else if constexpr (std::is_same_v<T, HostAdminMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::HostAdmin));
                w.u8(static_cast<std::uint8_t>(m.action));
                w.u16(m.targetPeerId);
                w.u8(static_cast<std::uint8_t>(m.station));
                w.flag(m.flag);
            } else if constexpr (std::is_same_v<T, MatchControlMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::MatchControl));
                w.u8(static_cast<std::uint8_t>(m.matchPhase));
                w.i64(m.hostNetTimeUs);
                w.i64(m.matchSimTimeUs);
                w.i64(m.scheduledTransitionNetTimeUs);
                w.u8(static_cast<std::uint8_t>(m.scheduledNextPhase));
                w.u32(m.poseEpoch);
                w.flag(m.resetWorld);
                writeTimeline(w, m.timeline);
                w.str(m.gameSpecificMessage, 64, "gameSpecificMessage");
                w.i32(m.redScore);
                w.i32(m.blueScore);
            } else if constexpr (std::is_same_v<T, RobotTeleportMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::RobotTeleport));
                w.u32(m.robotId.value);
                w.u32(m.poseEpoch);
                w.f32(m.pose.position.x);
                w.f32(m.pose.position.y);
                w.f32(m.pose.position.z);
                w.f32(m.pose.rotation.x);
                w.f32(m.pose.rotation.y);
                w.f32(m.pose.rotation.z);
                w.f32(m.pose.rotation.w);
            } else if constexpr (std::is_same_v<T, SoundCueEventMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::SoundCueEvent));
                w.str(m.cueId, 64, "cueId");
                w.i64(m.hostNetTimeUs);
            } else if constexpr (std::is_same_v<T, EntityLifecycleMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::EntityLifecycle));
                w.i64(m.hostNetTimeUs);
                w.flag(m.resetAll);
                if (m.spawns.size() > kMaxLifecycleEntries || m.despawnedIds.size() > kMaxLifecycleEntries) {
                    w.fail("entity lifecycle exceeds cap");
                    return;
                }
                w.u16(static_cast<std::uint16_t>(m.spawns.size()));
                for (const EntitySpawnWire& sp : m.spawns) {
                    w.u16(static_cast<std::uint16_t>(sp.id));
                    w.u8(sp.group);
                    w.flag(sp.hasOrientation);
                    w.quantPos(sp.position);
                    w.quantVel(sp.velocity);
                    if (sp.hasOrientation) w.quantQuat(sp.orientation);
                }
                w.u16(static_cast<std::uint16_t>(m.despawnedIds.size()));
                for (std::uint32_t id : m.despawnedIds) w.u16(static_cast<std::uint16_t>(id));
            } else if constexpr (std::is_same_v<T, ClockPingMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::ClockPing));
                w.u32(m.seq);
                w.i64(m.clientWallUs);
            } else if constexpr (std::is_same_v<T, ClockPongMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::ClockPong));
                w.u32(m.seq);
                w.i64(m.clientWallUs);
                w.i64(m.hostWallUs);
                w.i64(m.hostNetTimeUs);
            } else if constexpr (std::is_same_v<T, OwnerRobotStateMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::OwnerRobotState));
                w.u32(m.sequence);
                w.u32(m.poseEpoch);
                w.i64(m.clientNetTimeUs);
                w.quantPos(m.pose.position);
                w.quantQuat(m.pose.rotation);
                w.quantVel(m.linearVelocity);
                w.i16(quantize16(m.angularVelocity.x, kAngVelScale));
                w.i16(quantize16(m.angularVelocity.y, kAngVelScale));
                w.i16(quantize16(m.angularVelocity.z, kAngVelScale));
                const auto nw = static_cast<std::uint8_t>(
                    std::min({m.wheelSteerRad.size(), m.wheelSpinRad.size(), kMaxWheelsPerRobot}));
                w.u8(nw);
                for (std::size_t i = 0; i < nw; ++i) {
                    w.i16(quantize16(m.wheelSteerRad[i], kAngleScale));
                    w.i16(quantize16(std::fmod(m.wheelSpinRad[i], 2.f * kPiF), kAngleScale));
                }
                const auto nm = static_cast<std::uint8_t>(std::min(m.mechanisms.size(), kMaxMechanismsPerRobot));
                w.u8(nm);
                for (std::size_t i = 0; i < nm; ++i) {
                    w.str(m.mechanisms[i].mechanismId, 48, "mech.id");
                    w.f32(m.mechanisms[i].position);
                    w.f32(m.mechanisms[i].velocity);
                    w.f32(m.mechanisms[i].voltageV);
                }
            } else if constexpr (std::is_same_v<T, WorldCoreSnapshotMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::WorldCoreSnapshot));
                w.u32(m.snapshotSeq);
                w.i64(m.hostNetTimeUs);
                w.i64(m.matchSimTimeUs);
                w.u8(static_cast<std::uint8_t>(m.matchPhase));
                w.u32(m.phaseRemainingMs);
                w.u32(m.poseEpoch);
                w.i32(m.redScore);
                w.i32(m.blueScore);
                w.str(m.gameSpecificMessage, 32, "gameSpecificMessage");
                if (m.robots.size() > kMaxPlayersPerMatch) {
                    w.fail("snapshot exceeds max robots");
                    return;
                }
                w.u8(static_cast<std::uint8_t>(m.robots.size()));
                for (const RobotStateWire& rb : m.robots) {
                    w.u32(rb.robotId.value);
                    w.u8(static_cast<std::uint8_t>(rb.station));
                    const std::uint8_t flags = (rb.connected ? 1u : 0u) | (rb.enabled ? 2u : 0u);
                    w.u8(flags);
                    w.quantPos(rb.pose.position);
                    w.quantQuat(rb.pose.rotation);
                    w.quantVel(rb.linearVelocity);
                    w.i16(quantize16(rb.angularVelocity.x, kAngVelScale));
                    w.i16(quantize16(rb.angularVelocity.y, kAngVelScale));
                    w.i16(quantize16(rb.angularVelocity.z, kAngVelScale));
                    w.u16(rb.heldGamePieces);
                    const auto nw = static_cast<std::uint8_t>(
                        std::min({rb.wheelSteerRad.size(), rb.wheelSpinRad.size(), kMaxWheelsPerRobot}));
                    w.u8(nw);
                    for (std::size_t i = 0; i < nw; ++i) {
                        w.i16(quantize16(rb.wheelSteerRad[i], kAngleScale));
                        w.i16(quantize16(std::fmod(rb.wheelSpinRad[i], 2.f * kPiF), kAngleScale));
                    }
                    const auto nm = static_cast<std::uint8_t>(std::min(rb.mechanismPositions.size(), kMaxMechanismsPerRobot));
                    w.u8(nm);
                    for (std::size_t i = 0; i < nm; ++i) w.i16(quantize16(rb.mechanismPositions[i], kAngleScale));
                }
            } else if constexpr (std::is_same_v<T, WorldHudUpdateMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::WorldHudUpdate));
                w.i64(m.hostNetTimeUs);
                w.u16(m.liveEntityCount);
                if (m.entries.size() > kMaxHudEntries) {
                    w.fail("hud update exceeds max hud entries");
                    return;
                }
                w.u8(static_cast<std::uint8_t>(m.entries.size()));
                for (const HudEntryWire& h : m.entries) {
                    w.str(h.key, 64, "hud.key");
                    w.u8(static_cast<std::uint8_t>(h.kind));
                    switch (h.kind) {
                        case HudWireKind::Number: w.f64(h.numberValue); break;
                        case HudWireKind::Bool: w.flag(h.boolValue); break;
                        case HudWireKind::String: w.str(h.stringValue, 64, "hud.str"); break;
                    }
                }
            } else if constexpr (std::is_same_v<T, WorldEntityChunkMsg>) {
                w.u8(static_cast<std::uint8_t>(MatchMessageType::WorldEntityChunk));
                w.u32(m.snapshotSeq);
                w.i64(m.hostNetTimeUs);
                w.u8(m.chunkIndex);
                w.u8(m.totalChunks);
                if (m.entities.size() > kMaxEntitiesPerChunk) {
                    w.fail("entity chunk exceeds wire cap");
                    return;
                }
                w.u8(static_cast<std::uint8_t>(m.entities.size()));
                for (const EntityStateWire& e : m.entities) {
                    w.u16(static_cast<std::uint16_t>(e.id));
                    w.u8(e.group);
                    const std::uint8_t flags = (e.sleeping ? 1u : 0u) | (e.hasOrientation ? 2u : 0u);
                    w.u8(flags);
                    w.quantPos(e.position);
                    w.quantVel(e.velocity);
                    if (e.hasOrientation) w.quantQuat(e.orientation);
                }
            }
        },
        msg);

    if (!w.ok()) {
        out.resize(start);
        return makeError(ErrorCode::InvalidArgument, w.error());
    }
    return okStatus();
}

Result<MatchMessage> decodeMatchMessage(std::span<const std::byte> bytes) {
    if (bytes.empty()) return makeError(ErrorCode::ProtocolError, "empty match message");
    Reader r(bytes);
    const std::uint8_t typeVal = r.u8();
    if (typeVal < 1 || typeVal > 20) return makeError(ErrorCode::ProtocolError, "unknown match message type");
    const auto type = static_cast<MatchMessageType>(typeVal);

    MatchMessage result;
    switch (type) {
        case MatchMessageType::JoinRequest: {
            JoinRequestMsg m;
            m.protocolVersion = r.u16();
            m.appVersion = r.str(kMaxAppVersionBytes, "appVersion");
            m.displayName = r.str(kMaxDisplayNameBytes, "displayName");
            m.role = r.boundedEnum<ClientRole>(2, "role");
            m.preferredAlliance = r.boundedEnum<Alliance>(1, "preferredAlliance");
            m.hasRejoinToken = r.flag();
            if (m.hasRejoinToken) r.bytes(m.rejoinToken);
            m.hasStartPose = r.flag();
            if (m.hasStartPose) {
                m.startPose.xM = r.f32();
                m.startPose.yM = r.f32();
                m.startPose.headingRad = r.f32();
            }
            m.robotConfigJson = r.str(kMaxRobotSpecJsonBytes, "robotConfigJson");
            result = std::move(m);
            break;
        }
        case MatchMessageType::JoinAccept: {
            JoinAcceptMsg m;
            m.assignedPeerId = r.u16();
            m.assignedRobotId = RobotId{r.u32()};
            m.assignedStation = r.boundedEnum<proto::AllianceStation>(5, "assignedStation");
            m.role = r.boundedEnum<ClientRole>(2, "role");
            r.bytes(m.rejoinToken);
            m.gamePluginId = r.str(kMaxGameIdBytes, "gamePluginId");
            m.timeline = readTimeline(r);
            r.bytes(m.broadcastKey);
            r.bytes(m.hostSignPublicKey);
            m.hostNetTimeUs = r.i64();
            m.poseEpoch = r.u32();
            const std::uint8_t ng = r.u8();
            if (ng > kMaxEntityGroups) r.fail("entity groups out of range");
            m.entityGroups.reserve(std::min<std::size_t>(ng, kMaxEntityGroups));
            for (std::uint8_t i = 0; i < ng && r.ok(); ++i) m.entityGroups.push_back(readEntityGroupDesc(r));
            result = std::move(m);
            break;
        }
        case MatchMessageType::JoinReject: {
            JoinRejectMsg m;
            m.reason = r.boundedEnum<JoinRejectReason>(7, "reason");
            m.detail = r.str(kMaxDetailBytes, "detail");
            result = std::move(m);
            break;
        }
        case MatchMessageType::RosterUpdate: {
            RosterUpdateMsg m;
            m.hostPeerId = r.u16();
            m.spectatorsEnabled = r.flag();
            m.matchPhase = r.boundedEnum<MatchPhase>(kMaxMatchPhaseValue, "matchPhase");
            const std::uint8_t n = r.u8();
            if (n > kMaxPeersPerRoom) r.fail("roster exceeds max peers");
            m.entries.reserve(std::min<std::size_t>(n, kMaxPeersPerRoom));
            for (std::uint8_t i = 0; i < n && r.ok(); ++i) {
                RosterEntryWire e;
                e.peerId = r.u16();
                e.robotId = RobotId{r.u32()};
                e.displayName = r.str(kMaxDisplayNameBytes, "entry.displayName");
                e.role = r.boundedEnum<ClientRole>(2, "entry.role");
                e.station = r.boundedEnum<proto::AllianceStation>(5, "entry.station");
                e.ready = r.flag();
                e.connected = r.flag();
                m.entries.push_back(std::move(e));
            }
            result = std::move(m);
            break;
        }
        case MatchMessageType::RobotSpecSync: {
            RobotSpecSyncMsg m;
            m.robotId = RobotId{r.u32()};
            m.station = r.boundedEnum<proto::AllianceStation>(5, "station");
            m.displayName = r.str(kMaxDisplayNameBytes, "displayName");
            m.robotConfigJson = r.str(kMaxRobotSpecJsonBytes, "robotConfigJson");
            m.hasStartPose = r.flag();
            if (m.hasStartPose) {
                m.startPose.xM = r.f32();
                m.startPose.yM = r.f32();
                m.startPose.headingRad = r.f32();
            }
            result = std::move(m);
            break;
        }
        case MatchMessageType::RobotRemoved: {
            RobotRemovedMsg m;
            m.robotId = RobotId{r.u32()};
            result = m;
            break;
        }
        case MatchMessageType::ClientLobbySetup: {
            ClientLobbySetupMsg m;
            m.changeAlliance = r.flag();
            m.preferredAlliance = r.boundedEnum<Alliance>(1, "preferredAlliance");
            m.hasStartPose = r.flag();
            if (m.hasStartPose) {
                m.startPose.xM = r.f32();
                m.startPose.yM = r.f32();
                m.startPose.headingRad = r.f32();
            }
            result = std::move(m);
            break;
        }
        case MatchMessageType::LobbySetupResult: {
            LobbySetupResultMsg m;
            m.accepted = r.flag();
            m.assignedStation = r.boundedEnum<proto::AllianceStation>(5, "assignedStation");
            m.effectiveStartPose.xM = r.f32();
            m.effectiveStartPose.yM = r.f32();
            m.effectiveStartPose.headingRad = r.f32();
            m.detail = r.str(kMaxDetailBytes, "detail");
            result = std::move(m);
            break;
        }
        case MatchMessageType::ReadyState: {
            ReadyStateMsg m;
            m.ready = r.flag();
            result = m;
            break;
        }
        case MatchMessageType::HostAdmin: {
            HostAdminMsg m;
            m.action = r.boundedEnum<HostAdminAction>(5, "action");
            m.targetPeerId = r.u16();
            m.station = r.boundedEnum<proto::AllianceStation>(5, "station");
            m.flag = r.flag();
            result = m;
            break;
        }
        case MatchMessageType::MatchControl: {
            MatchControlMsg m;
            m.matchPhase = r.boundedEnum<MatchPhase>(kMaxMatchPhaseValue, "matchPhase");
            m.hostNetTimeUs = r.i64();
            m.matchSimTimeUs = r.i64();
            m.scheduledTransitionNetTimeUs = r.i64();
            m.scheduledNextPhase = r.boundedEnum<MatchPhase>(kMaxMatchPhaseValue, "scheduledNextPhase");
            m.poseEpoch = r.u32();
            m.resetWorld = r.flag();
            m.timeline = readTimeline(r);
            m.gameSpecificMessage = r.str(64, "gameSpecificMessage");
            m.redScore = r.i32();
            m.blueScore = r.i32();
            result = std::move(m);
            break;
        }
        case MatchMessageType::RobotTeleport: {
            RobotTeleportMsg m;
            m.robotId = RobotId{r.u32()};
            m.poseEpoch = r.u32();
            m.pose.position.x = r.f32();
            m.pose.position.y = r.f32();
            m.pose.position.z = r.f32();
            m.pose.rotation.x = r.f32();
            m.pose.rotation.y = r.f32();
            m.pose.rotation.z = r.f32();
            m.pose.rotation.w = r.f32();
            m.pose.rotation = m.pose.rotation.normalized();
            result = m;
            break;
        }
        case MatchMessageType::SoundCueEvent: {
            SoundCueEventMsg m;
            m.cueId = r.str(64, "cueId");
            m.hostNetTimeUs = r.i64();
            result = std::move(m);
            break;
        }
        case MatchMessageType::EntityLifecycle: {
            EntityLifecycleMsg m;
            m.hostNetTimeUs = r.i64();
            m.resetAll = r.flag();
            const std::uint16_t ns = r.u16();
            if (ns > kMaxLifecycleEntries) r.fail("lifecycle spawn count out of range");
            m.spawns.reserve(std::min<std::size_t>(ns, kMaxLifecycleEntries));
            for (std::uint16_t i = 0; i < ns && r.ok(); ++i) {
                EntitySpawnWire sp;
                sp.id = r.u16();
                sp.group = r.u8();
                sp.hasOrientation = r.flag();
                sp.position = r.quantPos();
                sp.velocity = r.quantVel();
                if (sp.hasOrientation) sp.orientation = r.quantQuat();
                m.spawns.push_back(sp);
            }
            const std::uint16_t nd = r.u16();
            if (nd > kMaxLifecycleEntries) r.fail("lifecycle despawn count out of range");
            m.despawnedIds.reserve(std::min<std::size_t>(nd, kMaxLifecycleEntries));
            for (std::uint16_t i = 0; i < nd && r.ok(); ++i) m.despawnedIds.push_back(r.u16());
            result = std::move(m);
            break;
        }
        case MatchMessageType::ClockPing: {
            ClockPingMsg m;
            m.seq = r.u32();
            m.clientWallUs = r.i64();
            result = m;
            break;
        }
        case MatchMessageType::ClockPong: {
            ClockPongMsg m;
            m.seq = r.u32();
            m.clientWallUs = r.i64();
            m.hostWallUs = r.i64();
            m.hostNetTimeUs = r.i64();
            result = m;
            break;
        }
        case MatchMessageType::OwnerRobotState: {
            OwnerRobotStateMsg m;
            m.sequence = r.u32();
            m.poseEpoch = r.u32();
            m.clientNetTimeUs = r.i64();
            m.pose.position = r.quantPos();
            m.pose.rotation = r.quantQuat();
            m.linearVelocity = r.quantVel();
            m.angularVelocity = {dequantize16(r.i16(), kAngVelScale), dequantize16(r.i16(), kAngVelScale),
                                 dequantize16(r.i16(), kAngVelScale)};
            const std::uint8_t nw = r.u8();
            if (nw > kMaxWheelsPerRobot) {
                r.fail("owner wheel count out of range");
            } else {
                m.wheelSteerRad.resize(nw);
                m.wheelSpinRad.resize(nw);
                for (std::uint8_t w = 0; w < nw && r.ok(); ++w) {
                    m.wheelSteerRad[w] = dequantize16(r.i16(), kAngleScale);
                    m.wheelSpinRad[w] = dequantize16(r.i16(), kAngleScale);
                }
            }
            const std::uint8_t nm = r.u8();
            if (nm > kMaxMechanismsPerRobot) {
                r.fail("owner mechanism count out of range");
            } else {
                m.mechanisms.reserve(nm);
                for (std::uint8_t k = 0; k < nm && r.ok(); ++k) {
                    MechanismAxisStateWire ms;
                    ms.mechanismId = r.str(48, "mech.id");
                    ms.position = r.f32();
                    ms.velocity = r.f32();
                    ms.voltageV = r.f32();
                    m.mechanisms.push_back(std::move(ms));
                }
            }
            result = std::move(m);
            break;
        }
        case MatchMessageType::WorldCoreSnapshot: {
            WorldCoreSnapshotMsg m;
            m.snapshotSeq = r.u32();
            m.hostNetTimeUs = r.i64();
            m.matchSimTimeUs = r.i64();
            m.matchPhase = r.boundedEnum<MatchPhase>(kMaxMatchPhaseValue, "matchPhase");
            m.phaseRemainingMs = r.u32();
            m.poseEpoch = r.u32();
            m.redScore = r.i32();
            m.blueScore = r.i32();
            m.gameSpecificMessage = r.str(32, "gameSpecificMessage");
            const std::uint8_t nr = r.u8();
            if (nr > kMaxPlayersPerMatch) r.fail("snapshot robot count out of range");
            m.robots.reserve(std::min<std::size_t>(nr, kMaxPlayersPerMatch));
            for (std::uint8_t i = 0; i < nr && r.ok(); ++i) {
                RobotStateWire rb;
                rb.robotId = RobotId{r.u32()};
                rb.station = r.boundedEnum<proto::AllianceStation>(5, "robot.station");
                const std::uint8_t flags = r.u8();
                rb.connected = (flags & 1u) != 0;
                rb.enabled = (flags & 2u) != 0;
                rb.pose.position = r.quantPos();
                rb.pose.rotation = r.quantQuat();
                rb.linearVelocity = r.quantVel();
                rb.angularVelocity = {dequantize16(r.i16(), kAngVelScale), dequantize16(r.i16(), kAngVelScale),
                                      dequantize16(r.i16(), kAngVelScale)};
                rb.heldGamePieces = r.u16();
                const std::uint8_t nw = r.u8();
                if (nw > kMaxWheelsPerRobot) {
                    r.fail("wheel count out of range");
                    break;
                }
                rb.wheelSteerRad.resize(nw);
                rb.wheelSpinRad.resize(nw);
                for (std::uint8_t w = 0; w < nw; ++w) {
                    rb.wheelSteerRad[w] = dequantize16(r.i16(), kAngleScale);
                    rb.wheelSpinRad[w] = dequantize16(r.i16(), kAngleScale);
                }
                const std::uint8_t nm = r.u8();
                if (nm > kMaxMechanismsPerRobot) {
                    r.fail("mechanism count out of range");
                    break;
                }
                rb.mechanismPositions.resize(nm);
                for (std::uint8_t k = 0; k < nm; ++k) rb.mechanismPositions[k] = dequantize16(r.i16(), kAngleScale);
                m.robots.push_back(std::move(rb));
            }
            result = std::move(m);
            break;
        }
        case MatchMessageType::WorldHudUpdate: {
            WorldHudUpdateMsg m;
            m.hostNetTimeUs = r.i64();
            m.liveEntityCount = r.u16();
            const std::uint8_t nh = r.u8();
            if (nh > kMaxHudEntries) r.fail("hud count out of range");
            m.entries.reserve(std::min<std::size_t>(nh, kMaxHudEntries));
            for (std::uint8_t i = 0; i < nh && r.ok(); ++i) {
                HudEntryWire h;
                h.key = r.str(64, "hud.key");
                h.kind = r.boundedEnum<HudWireKind>(2, "hud.kind");
                if (!r.ok()) break;
                switch (h.kind) {
                    case HudWireKind::Number: h.numberValue = r.f64(); break;
                    case HudWireKind::Bool: h.boolValue = r.flag(); break;
                    case HudWireKind::String: h.stringValue = r.str(64, "hud.str"); break;
                }
                m.entries.push_back(std::move(h));
            }
            result = std::move(m);
            break;
        }
        case MatchMessageType::WorldEntityChunk: {
            WorldEntityChunkMsg m;
            m.snapshotSeq = r.u32();
            m.hostNetTimeUs = r.i64();
            m.chunkIndex = r.u8();
            m.totalChunks = r.u8();
            const std::uint8_t ne = r.u8();
            if (ne > kMaxEntitiesPerChunk) r.fail("entity count out of range");
            m.entities.reserve(std::min<std::size_t>(ne, kMaxEntitiesPerChunk));
            for (std::uint8_t i = 0; i < ne && r.ok(); ++i) {
                EntityStateWire e;
                e.id = r.u16();
                e.group = r.u8();
                const std::uint8_t flags = r.u8();
                e.sleeping = (flags & 1u) != 0;
                e.hasOrientation = (flags & 2u) != 0;
                e.position = r.quantPos();
                e.velocity = r.quantVel();
                if (e.hasOrientation) e.orientation = r.quantQuat();
                m.entities.push_back(e);
            }
            result = std::move(m);
            break;
        }
    }

    if (!r.ok()) return makeError(ErrorCode::ProtocolError, r.error());
    if (r.remaining() != 0) return makeError(ErrorCode::ProtocolError, "trailing bytes in match message");
    return result;
}

}  // namespace wpiemu::net
