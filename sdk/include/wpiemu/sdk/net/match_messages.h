#pragma once

// Header-only SDK data contracts for the multiplayer match wire protocol (standard library + SDK only).
// Codecs, transports, and cryptography live in the Qt-free `net` module.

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
#include "wpiemu/sdk/ipc/driver_station.h"

namespace wpiemu::sdk::net {

inline constexpr std::uint16_t kMatchProtocolVersion = 1;
inline constexpr std::size_t kMaxPlayersPerMatch = 6;
inline constexpr std::size_t kMaxSpectatorsPerRoom = 6;
inline constexpr std::size_t kMaxPeersPerRoom = kMaxPlayersPerMatch + kMaxSpectatorsPerRoom;
inline constexpr std::size_t kMaxDisplayNameBytes = 48;
inline constexpr std::size_t kMaxAppVersionBytes = 48;
inline constexpr std::size_t kMaxDetailBytes = 160;
inline constexpr std::size_t kMaxGameIdBytes = 48;
inline constexpr std::size_t kMaxRobotSpecJsonBytes = 56320;
inline constexpr std::size_t kMaxInputMapJsonBytes = 8192;
inline constexpr std::size_t kMaxActuatorSlots = 48;
inline constexpr std::size_t kMaxWheelsPerRobot = 8;
inline constexpr std::size_t kMaxMechanismsPerRobot = 12;
inline constexpr std::size_t kMaxEntitiesPerChunk = 52;
inline constexpr std::size_t kMaxDespawnsPerChunk = 64;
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
    ReadyState = 6,
    HostAdmin = 7,
    MatchControl = 8,
    SoundCueEvent = 9,
    ClockPing = 10,
    ClockPong = 11,
    ClientInputFrame = 12,
    ClientActuatorFrame = 13,
    WorldCoreSnapshot = 14,
    WorldEntityChunk = 15,
    ClientLobbySetup = 16,
    LobbySetupResult = 17,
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
    std::string manualInputMapJson;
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
    std::uint8_t matchPhase = 0;
    std::vector<RosterEntryWire> entries;
};

struct RobotSpecSyncMsg {
    RobotId robotId;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    std::string displayName;
    std::string robotConfigJson;
    bool hasStartPose = false;
    RobotStartPose startPose;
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
    std::uint8_t matchPhase = 0;
    SimTimeUs hostSimTimeUs = 0;
    SimTimeUs scheduledStartHostTimeUs = 0;
    MatchTimelineWire timeline;
    std::string gameSpecificMessage;
    std::int32_t redScore = 0;
    std::int32_t blueScore = 0;
};

struct SoundCueEventMsg {
    std::string cueId;
    SimTimeUs hostSimTimeUs = 0;
};

struct ClockPingMsg {
    std::uint32_t seq = 0;
    std::int64_t clientWallUs = 0;
};

struct ClockPongMsg {
    std::uint32_t seq = 0;
    std::int64_t clientWallUs = 0;
    std::int64_t hostWallUs = 0;
    SimTimeUs hostSimTimeUs = 0;
};

struct ClientInputFrameMsg {
    std::uint32_t sequence = 0;
    SimTimeUs clientSimTimeUs = 0;
    std::uint32_t lastReceivedSnapSeq = 0;
    std::array<proto::JoystickState, 6> joysticks{};
};

struct ActuatorSlotVoltageWire {
    std::string owner;
    std::string slot;
    std::int16_t milliVolts = 0;  // 1 mV resolution, +-32.767 V
};

struct MechanismAxisStateWire {
    std::string mechanismId;
    float position = 0.f;
    float velocity = 0.f;
    float voltageV = 0.f;
};

struct ClientActuatorFrameMsg {
    std::uint32_t sequence = 0;
    SimTimeUs clientSimTimeUs = 0;
    std::uint32_t lastReceivedSnapSeq = 0;
    std::vector<ActuatorSlotVoltageWire> voltages;
    // Client-authoritative locally-simulated robot kinematics & mechanism states (EmulatorPlayer).
    bool hasLocalState = false;
    Pose3 localPose;
    Vec3 localLinearVelocity;
    Vec3 localAngularVelocity;
    std::vector<float> wheelSteerRad;
    std::vector<float> wheelSpinRad;
    std::vector<MechanismAxisStateWire> mechanisms;
};

struct RobotStateWire {
    RobotId robotId;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    bool connected = true;
    bool enabled = false;
    std::uint16_t lastProcessedClientSeq = 0;
    Pose3 pose;
    Vec3 linearVelocity;
    Vec3 angularVelocity;
    std::uint16_t heldGamePieces = 0;
    std::vector<float> wheelSteerRad;
    std::vector<float> wheelSpinRad;
    std::vector<float> mechanismPositions;
};

struct HudNumberWire {
    std::string key;
    double value = 0.0;
};

struct WorldCoreSnapshotMsg {
    std::uint32_t snapshotSeq = 0;
    SimTimeUs hostSimTimeUs = 0;
    std::uint8_t matchPhase = 0;
    std::uint32_t phaseRemainingMs = 0;
    std::int32_t redScore = 0;
    std::int32_t blueScore = 0;
    std::string gameSpecificMessage;
    std::vector<RobotStateWire> robots;
    std::vector<HudNumberWire> hudNumbers;
};

struct EntityStateWire {
    std::uint32_t id = 0;
    std::uint8_t group = 0;
    bool sleeping = false;
    Vec3 position;
    Vec3 velocity;
};

struct WorldEntityChunkMsg {
    std::uint32_t snapshotSeq = 0;
    SimTimeUs hostSimTimeUs = 0;
    std::uint8_t chunkIndex = 0;
    std::uint8_t totalChunks = 1;
    bool completeSweep = false;
    std::vector<std::uint32_t> despawnedIds;
    std::vector<EntityStateWire> entities;
};

using MatchMessage = std::variant<
    JoinRequestMsg,
    JoinAcceptMsg,
    JoinRejectMsg,
    RosterUpdateMsg,
    RobotSpecSyncMsg,
    ReadyStateMsg,
    HostAdminMsg,
    MatchControlMsg,
    SoundCueEventMsg,
    ClockPingMsg,
    ClockPongMsg,
    ClientInputFrameMsg,
    ClientActuatorFrameMsg,
    WorldCoreSnapshotMsg,
    WorldEntityChunkMsg,
    ClientLobbySetupMsg,
    LobbySetupResultMsg>;

// Reliable-ordered (Ch 0) vs unreliable-sequenced (Ch 1/2).
inline bool isReliableMatchMessage(const MatchMessage& msg) {
    return !std::holds_alternative<ClientInputFrameMsg>(msg) &&
           !std::holds_alternative<ClientActuatorFrameMsg>(msg) &&
           !std::holds_alternative<WorldCoreSnapshotMsg>(msg) &&
           !std::holds_alternative<WorldEntityChunkMsg>(msg) &&
           !std::holds_alternative<ClockPingMsg>(msg) &&
           !std::holds_alternative<ClockPongMsg>(msg);
}

}  // namespace wpiemu::sdk::net
