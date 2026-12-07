#pragma once

// Header-only SDK data contracts for the multiplayer match wire protocol v2 (standard library + SDK only).
// Codecs, transports, and cryptography live in the Qt-free `net` module.
// Completely game-agnostic: dynamic game-piece groups and HUD keys come from IGameState descriptors.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "wpiemu/sdk/config/start_position.h"
#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/game/alliance.h"
#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/game/match_phase.h"
#include "wpiemu/sdk/ipc/driver_station.h"

namespace wpiemu::sdk::net {

inline constexpr std::uint16_t kMatchProtocolVersion = 2;
inline constexpr std::size_t kMaxPlayersPerMatch = 6;
inline constexpr std::size_t kMaxSpectatorsPerRoom = 6;
inline constexpr std::size_t kMaxPeersPerRoom = kMaxPlayersPerMatch + kMaxSpectatorsPerRoom;
inline constexpr std::size_t kMaxDisplayNameBytes = 48;
inline constexpr std::size_t kMaxAppVersionBytes = 48;
inline constexpr std::size_t kMaxDetailBytes = 160;
inline constexpr std::size_t kMaxGameIdBytes = 48;
inline constexpr std::size_t kMaxRobotSpecJsonBytes = 56320;
inline constexpr std::size_t kMaxWheelsPerRobot = 8;
inline constexpr std::size_t kMaxMechanismsPerRobot = 12;
inline constexpr std::size_t kMaxEntitiesPerChunk = 60;
inline constexpr std::size_t kMaxLifecycleEntries = 1024;
inline constexpr std::size_t kMaxEntityGroups = 8;
inline constexpr std::size_t kMaxHudEntries = 24;

using PeerId = std::uint16_t;
inline constexpr PeerId kInvalidPeerId = 0;
inline constexpr PeerId kHostPeerId = 1;
inline constexpr PeerId kBroadcastPeerId = 0xFFFF;

enum class ClientRole : std::uint8_t {
    EmulatorPlayer = 0,
    SimplifiedPlayer = 1,
    Spectator = 2,
};

enum class JoinRejectReason : std::uint8_t {
    VersionMismatch = 0,
    RoomFull = 1,
    SpectatorsDisabled = 2,
    InvalidRobotSpec = 3,
    MatchInProgress = 4,
    Kicked = 5,
    BadAuth = 6,
    ProtocolError = 7,
};

enum class HostAdminAction : std::uint8_t {
    AssignStation = 0,
    Kick = 1,
    SetSpectatorsEnabled = 2,
    StartMatch = 3,
    AbortMatch = 4,
    ReturnToLobby = 5,
};

enum class MatchMessageType : std::uint8_t {
    JoinRequest = 1,
    JoinAccept = 2,
    JoinReject = 3,
    RosterUpdate = 4,
    RobotSpecSync = 5,
    RobotRemoved = 6,
    ReadyState = 7,
    HostAdmin = 8,
    MatchControl = 9,
    RobotTeleport = 10,
    SoundCueEvent = 11,
    EntityLifecycle = 12,
    ClientLobbySetup = 13,
    LobbySetupResult = 14,
    ClockPing = 15,
    ClockPong = 16,
    OwnerRobotState = 17,
    WorldCoreSnapshot = 18,
    WorldHudUpdate = 19,
    WorldEntityChunk = 20,
};

struct MatchTimelineWire {
    float countdownS = 3.0f;
    float autoS = 20.0f;
    float gapS = 3.0f;
    float teleopS = 140.0f;
};

struct JoinRequestMsg {
    std::uint16_t protocolVersion = kMatchProtocolVersion;
    std::string appVersion;
    std::string displayName;
    ClientRole role = ClientRole::SimplifiedPlayer;
    Alliance preferredAlliance = Alliance::Blue;
    std::array<std::uint8_t, 16> rejoinToken{};
    bool hasRejoinToken = false;
    bool hasStartPose = false;
    RobotStartPose startPose;
    std::string robotConfigJson;
};

struct JoinAcceptMsg {
    PeerId assignedPeerId = kInvalidPeerId;
    RobotId assignedRobotId;
    proto::AllianceStation assignedStation = proto::AllianceStation::Blue1;
    ClientRole role = ClientRole::SimplifiedPlayer;
    std::array<std::uint8_t, 16> rejoinToken{};
    std::string gamePluginId;
    MatchTimelineWire timeline;
    std::array<std::uint8_t, 32> broadcastKey{};
    std::array<std::uint8_t, 32> hostSignPublicKey{};
    SimTimeUs hostNetTimeUs = 0;  // monotonic room clock (never resets on match start)
    std::uint32_t poseEpoch = 1;
    std::vector<ReplicatedEntityGroupDesc> entityGroups;
};

struct JoinRejectMsg {
    JoinRejectReason reason = JoinRejectReason::ProtocolError;
    std::string detail;
};

struct RosterEntryWire {
    PeerId peerId = kInvalidPeerId;
    RobotId robotId;
    std::string displayName;
    ClientRole role = ClientRole::SimplifiedPlayer;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    bool ready = false;
    bool connected = true;
};

struct RosterUpdateMsg {
    PeerId hostPeerId = kHostPeerId;
    bool spectatorsEnabled = true;
    MatchPhase matchPhase = MatchPhase::Lobby;
    std::vector<RosterEntryWire> entries;
};

struct RobotSpecSyncMsg {
    RobotId robotId;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    std::string displayName;
    std::string robotConfigJson;  // stripped remote-proxy config
    bool hasStartPose = false;
    RobotStartPose startPose;
};

struct RobotRemovedMsg {
    RobotId robotId;
};

struct ClientLobbySetupMsg {
    bool changeAlliance = false;
    Alliance preferredAlliance = Alliance::Blue;
    bool hasStartPose = false;
    RobotStartPose startPose;
};

struct LobbySetupResultMsg {
    bool accepted = true;
    proto::AllianceStation assignedStation = proto::AllianceStation::Blue1;
    RobotStartPose effectiveStartPose;
    std::string detail;
};

struct ReadyStateMsg {
    bool ready = false;
};

struct HostAdminMsg {
    HostAdminAction action = HostAdminAction::AssignStation;
    PeerId targetPeerId = kInvalidPeerId;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    bool flag = false;
};

struct MatchControlMsg {
    MatchPhase matchPhase = MatchPhase::Lobby;
    SimTimeUs hostNetTimeUs = 0;
    SimTimeUs matchSimTimeUs = 0;
    // Future hostNetTimeUs at which a scheduled phase transition (e.g. Countdown->Auto, Gap->Teleop,
    // or synchronized FreePlay enable) takes effect simultaneously across all peers. 0 = immediate.
    SimTimeUs scheduledTransitionNetTimeUs = 0;
    MatchPhase scheduledNextPhase = MatchPhase::Lobby;
    std::uint32_t poseEpoch = 1;
    bool resetWorld = false;
    MatchTimelineWire timeline;
    std::string gameSpecificMessage;
    std::int32_t redScore = 0;
    std::int32_t blueScore = 0;
};

// Discrete authoritative teleport issued by host only on lobby placement, match reset,
// or sustained out-of-bounds / kinematic envelope recovery (never during normal driving).
struct RobotTeleportMsg {
    RobotId robotId;
    std::uint32_t poseEpoch = 1;
    Pose3 pose;
};

struct SoundCueEventMsg {
    std::string cueId;
    SimTimeUs hostNetTimeUs = 0;
};

struct EntitySpawnWire {
    std::uint32_t id = 0;
    std::uint8_t group = 0;
    Vec3 position{};
    Vec3 velocity{};
    bool hasOrientation = false;
    Quat orientation{};
};

// Reliable-ordered dynamic game-piece lifecycle updates (zero dropped despawns / phantom entities).
struct EntityLifecycleMsg {
    SimTimeUs hostNetTimeUs = 0;
    bool resetAll = false;
    std::vector<EntitySpawnWire> spawns;
    std::vector<std::uint32_t> despawnedIds;
};

struct ClockPingMsg {
    std::uint32_t seq = 0;
    std::int64_t clientWallUs = 0;
};

struct ClockPongMsg {
    std::uint32_t seq = 0;
    std::int64_t clientWallUs = 0;
    std::int64_t hostWallUs = 0;
    SimTimeUs hostNetTimeUs = 0;  // strictly monotonic room network clock
};

struct MechanismAxisStateWire {
    std::string mechanismId;
    float position = 0.f;
    float velocity = 0.f;
    float voltageV = 0.f;
};

// Unified owner-authoritative client -> host stream (50 Hz unreliable-sequenced).
// Used identically by BOTH EmulatorPlayer (wpiemu_app) and SimplifiedPlayer (wpiemu_client).
struct OwnerRobotStateMsg {
    std::uint32_t sequence = 0;
    std::uint32_t poseEpoch = 1;
    SimTimeUs clientNetTimeUs = 0;  // client's synchronized estimate of hostNetTimeUs at sample capture
    Pose3 pose;
    Vec3 linearVelocity;
    Vec3 angularVelocity;
    std::vector<float> wheelSteerRad;
    std::vector<float> wheelSpinRad;
    std::vector<MechanismAxisStateWire> mechanisms;
};

struct RobotStateWire {
    RobotId robotId;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    bool connected = true;
    bool enabled = false;
    Pose3 pose;
    Vec3 linearVelocity;
    Vec3 angularVelocity;
    std::uint16_t heldGamePieces = 0;
    std::vector<float> wheelSteerRad;
    std::vector<float> wheelSpinRad;
    std::vector<float> mechanismPositions;
};

enum class HudWireKind : std::uint8_t { Number = 0, Bool = 1, String = 2 };

struct HudEntryWire {
    std::string key;
    HudWireKind kind = HudWireKind::Number;
    double numberValue = 0.0;
    bool boolValue = false;
    std::string stringValue;

    static HudEntryWire number(std::string k, double v) { return {std::move(k), HudWireKind::Number, v, false, {}}; }
    static HudEntryWire boolean(std::string k, bool v) { return {std::move(k), HudWireKind::Bool, 0.0, v, {}}; }
    static HudEntryWire string(std::string k, std::string v) {
        return {std::move(k), HudWireKind::String, 0.0, false, std::move(v)};
    }
};

// Compact 50 Hz host -> room broadcast (robots + match status only; HUD split to WorldHudUpdateMsg
// so 6 full robots are guaranteed < 750 B well under the 1200 B UDP MTU cap).
struct WorldCoreSnapshotMsg {
    std::uint32_t snapshotSeq = 0;
    SimTimeUs hostNetTimeUs = 0;
    SimTimeUs matchSimTimeUs = 0;
    MatchPhase matchPhase = MatchPhase::Lobby;
    std::uint32_t phaseRemainingMs = 0;
    std::uint32_t poseEpoch = 1;
    std::int32_t redScore = 0;
    std::int32_t blueScore = 0;
    std::string gameSpecificMessage;
    std::vector<RobotStateWire> robots;
};

// Lower-rate (10 Hz) + event-driven host -> room authoritative field-wide HUD broadcast (numbers, bools, strings).
struct WorldHudUpdateMsg {
    SimTimeUs hostNetTimeUs = 0;
    std::uint16_t liveEntityCount = 0;
    std::vector<HudEntryWire> entries;
};

struct EntityStateWire {
    std::uint32_t id = 0;
    std::uint8_t group = 0;
    bool sleeping = false;
    Vec3 position{};
    Vec3 velocity{};
    bool hasOrientation = false;
    Quat orientation{};
};

// 50 Hz unreliable motion updates + guaranteed sleeping-entity sweep.
struct WorldEntityChunkMsg {
    std::uint32_t snapshotSeq = 0;
    SimTimeUs hostNetTimeUs = 0;
    std::uint8_t chunkIndex = 0;
    std::uint8_t totalChunks = 1;
    std::vector<EntityStateWire> entities;
};

using MatchMessage = std::variant<
    JoinRequestMsg,
    JoinAcceptMsg,
    JoinRejectMsg,
    RosterUpdateMsg,
    RobotSpecSyncMsg,
    RobotRemovedMsg,
    ReadyStateMsg,
    HostAdminMsg,
    MatchControlMsg,
    RobotTeleportMsg,
    SoundCueEventMsg,
    EntityLifecycleMsg,
    ClientLobbySetupMsg,
    LobbySetupResultMsg,
    ClockPingMsg,
    ClockPongMsg,
    OwnerRobotStateMsg,
    WorldCoreSnapshotMsg,
    WorldHudUpdateMsg,
    WorldEntityChunkMsg>;

// Reliable-ordered (RUDP Ch 0) vs unreliable-sequenced (Ch 1 / broadcast).
inline bool isReliableMatchMessage(const MatchMessage& msg) {
    return !std::holds_alternative<OwnerRobotStateMsg>(msg) &&
           !std::holds_alternative<WorldCoreSnapshotMsg>(msg) &&
           !std::holds_alternative<WorldHudUpdateMsg>(msg) &&
           !std::holds_alternative<WorldEntityChunkMsg>(msg) &&
           !std::holds_alternative<ClockPingMsg>(msg) &&
           !std::holds_alternative<ClockPongMsg>(msg);
}

}  // namespace wpiemu::sdk::net
