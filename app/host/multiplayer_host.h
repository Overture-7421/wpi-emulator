#pragma once

// Qt-free authoritative multiplayer match host service v2:
// Owns authoritative MatchWorld (field, game pieces, scoring, robot-vs-robot contact), MatchController,
// HostNetLink (Relay or Direct IP), SnapshotBroadcaster, and the live lobby roster.
// Host's own robot runs locally with exact solo physics parity; all remote players (both wpiemu_app and
// wpiemu_client) simulate their own robots locally and stream validated OwnerRobotStateMsg to host proxies.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "wpiemu/core/config/config_pipeline.h"
#include "wpiemu/core/match/actuator_source.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/core/match/match_controller.h"
#include "wpiemu/core/match/match_world.h"
#include "wpiemu/net/crypto.h"
#include "wpiemu/net/match_link.h"
#include "wpiemu/net/state_replicator.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/core/stoppable_thread.h"
#include "wpiemu/sdk/game/plugin_registry.h"
#include "wpiemu/sdk/game/sound_cue_queue.h"
#include "wpiemu/sdk/net/match_messages.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::app::host {

enum class RobotHookPhase : std::uint8_t {
    PreTick = 0,
    PostTick = 1,
    WorldReset = 2,
};

struct HostMatchRegistries {
    const sdk::GamePluginRegistry* plugins = nullptr;
    const sdk::MechanismFactory* mechanisms = nullptr;
    const sdk::DrivetrainRegistry* drivetrains = nullptr;
    const sdk::TireModelRegistry* tireModels = nullptr;
    const core::config::ConfigPipeline* pipeline = nullptr;
    const sdk::IValueTextCodec* json = nullptr;
};

struct HostMatchOptions {
    std::string appVersion = "0.0.0";
    std::string hostDisplayName = "Host";
    sdk::proto::AllianceStation hostStation = sdk::proto::AllianceStation::Blue1;
    std::optional<sdk::RobotStartPose> hostStartPose;
    sdk::RobotConfig hostRobotConfig;
    std::string gamePluginId;  // empty = plain default field
    core::match::MatchTimelineConfig timeline;
    bool spectatorsEnabled = true;
    bool useRelay = false;
    std::string relayHost;
    std::uint16_t relayPort = 7777;
    std::string bindIp = "0.0.0.0";
    std::uint16_t bindPort = 0;
    std::string advertiseHost;  // direct-connect IP shown in invite link
    int physicsWorkers = 2;
    std::uint64_t seed = 1;
    std::optional<net::InviteSecret> secret;  // auto-generated if absent
    // Optional custom socket & wall clock injection (for deterministic impaired-network tests).
    std::unique_ptr<net::IPacketSocket> socket;
    const sdk::IWallClock* wallClock = nullptr;
    // Optional local host actuator source (null => DeviceHub driven directly by local robot IPC).
    std::unique_ptr<core::match::IActuatorSource> hostActuatorSource;
};

struct RosterMemberInfo {
    sdk::net::PeerId peerId = sdk::net::kInvalidPeerId;
    sdk::RobotId robotId;
    std::string displayName;
    sdk::net::ClientRole role = sdk::net::ClientRole::SimplifiedPlayer;
    sdk::proto::AllianceStation station = sdk::proto::AllianceStation::Red1;
    bool ready = false;
    bool connected = true;
    double rttMs = 0.0;
};

// Immutable UI observation snapshot so the UI thread never blocks on simulation or network locks.
struct HostUiState {
    net::LinkState linkState = net::LinkState::Idle;
    core::match::MatchPhase matchPhase = core::match::MatchPhase::Lobby;
    bool allPlayersReady = false;
    sdk::proto::AllianceStation hostStation = sdk::proto::AllianceStation::Blue1;
    sdk::RobotStartPose hostStartPose;
    std::vector<RosterMemberInfo> roster;
    std::string roomCode;
    std::string inviteLink;
};

class MultiplayerHost {
public:
    static sdk::Result<std::unique_ptr<MultiplayerHost>> create(const HostMatchRegistries& reg, HostMatchOptions opts);
    ~MultiplayerHost();

    MultiplayerHost(const MultiplayerHost&) = delete;
    MultiplayerHost& operator=(const MultiplayerHost&) = delete;

    // ---- lifecycle & stepping ------------------------------------------------------------
    // Synchronous single step (for deterministic tests): polls network, runs 0 or 1 sim tick, broadcasts updates.
    void stepOnce(bool advanceSim = true);
    void startLoop();
    void stopLoop();

    // ---- host lobby & match controls (thread-safe) ---------------------------------------
    void setHostReady(bool ready);
    void setSpectatorsEnabled(bool enabled);
    bool assignStation(sdk::net::PeerId peerId, sdk::proto::AllianceStation station);
    sdk::Status setHostAlliance(sdk::Alliance alliance);
    sdk::Status setHostStartPose(const std::optional<sdk::RobotStartPose>& pose);
    sdk::RobotStartPose hostStartPose() const;
    std::vector<sdk::StartPosition> legalStartPresetsForHost() const;
    sdk::Status validateStartPoseForHost(sdk::Alliance alliance, const sdk::RobotStartPose& pose) const;
    bool kickPeer(sdk::net::PeerId peerId);
    bool allPlayersReady() const;
    bool startMatch();                               // requires Lobby/Ended and allPlayersReady()
    bool startFreeMode(sdk::proto::RobotMode mode);  // untimed Auto/Teleop/Test execution from Lobby/Ended
    void disableFreeMode();                          // disables untimed Auto/Teleop/Test back to Lobby
    void abortMatch();                               // E-Stop + foghorn
    void returnToLobby();
    void setHostJoysticks(const std::array<sdk::proto::JoystickState, 6>& joysticks);

    // ---- local robot IPC hook (for host player running unmodified WPILib robot code) ------
    using LocalRobotHook = std::function<void(core::match::MatchWorld& world, sdk::RobotId localRobotId,
                                              const sdk::proto::DsState& ds, RobotHookPhase phase)>;
    void setLocalRobotHook(LocalRobotHook hook);
    void applyHostActuatorFrame(const sdk::proto::ActuatorFrame& frame);
    bool buildHostSensorFrame(sdk::proto::SensorFrame& out, bool fullFrame);
    sdk::proto::DsState hostDriverStation() const;
    sdk::RobotId hostRobotId() const { return hostRobotId_; }

    // ---- observation (thread-safe, lock-free against sim/net mutex) ----------------------
    std::shared_ptr<const HostUiState> uiState() const;
    net::LinkState linkState() const { return uiState()->linkState; }
    std::string roomCodeString() const { return uiState()->roomCode; }
    std::string inviteLinkString() const { return uiState()->inviteLink; }
    bool usingRelay() const { return opts_.useRelay; }
    std::vector<RosterMemberInfo> roster() const { return uiState()->roster; }
    core::match::MatchPhase matchPhase() const { return uiState()->matchPhase; }
    std::shared_ptr<const sdk::ISimSnapshot> latestSnapshot() const { return snapshotSlot_.latest(); }
    std::vector<sdk::SoundCue> takeSoundCues(std::size_t maxCues = 32);
    core::match::MatchWorld& world() { return *world_; }
    const core::match::MatchWorld& world() const { return *world_; }

private:
    struct PeerSlot {
        sdk::net::PeerId peerId = sdk::net::kInvalidPeerId;
        sdk::RobotId robotId;
        std::string displayName;
        sdk::net::ClientRole role = sdk::net::ClientRole::SimplifiedPlayer;
        sdk::proto::AllianceStation station = sdk::proto::AllianceStation::Red1;
        bool ready = false;
        bool connected = true;
        std::array<std::uint8_t, 16> rejoinToken{};
        std::string robotConfigJson;
        core::match::OwnerStateSource* ownerSource = nullptr;  // non-owning (owned by MatchWorld)
    };

    MultiplayerHost(HostMatchRegistries reg, HostMatchOptions opts);
    sdk::Status init();

    void handleNetEvent(const net::HostInboundEvent& ev);
    void handleJoinRequest(sdk::net::PeerId peerId, const sdk::net::JoinRequestMsg& req);
    void handleClientLobbySetup(sdk::net::PeerId peerId, const sdk::net::ClientLobbySetupMsg& msg);
    void handleDisconnect(sdk::net::PeerId peerId);
    std::optional<sdk::proto::AllianceStation> pickFreeStation(sdk::Alliance preferred) const;
    std::optional<sdk::proto::AllianceStation> pickFreeStationOn(sdk::Alliance alliance,
                                                                 sdk::net::PeerId ignorePeer = 0) const;
    bool stationOccupied(sdk::proto::AllianceStation station, sdk::net::PeerId ignorePeer = 0) const;
    std::size_t activeSpectatorCount() const;
    void resetMatchWorldLocked();
    void broadcastRosterLocked();
    void broadcastMatchControlLocked(bool resetWorld = false);
    void syncAllRobotSpecsToPeerLocked(sdk::net::PeerId peerId);
    void syncFullEntitiesToPeerLocked(sdk::net::PeerId peerId);
    void publishWorldBroadcastLocked(bool sendHud);
    void refreshUiStateLocked();
    std::string encodeConfigJson(const sdk::RobotConfig& cfg) const;

    HostMatchRegistries reg_;
    HostMatchOptions opts_;
    sdk::SteadyWallClock defaultWallClock_;
    const sdk::IWallClock& wallClock_;
    sdk::SoundCueQueue simSoundQueue_;  // written by MatchWorld & MatchController
    sdk::SoundCueQueue uiSoundQueue_;   // drained once by host UI (never re-broadcast!)
    sdk::LatestSnapshotSlot snapshotSlot_;

    mutable std::mutex joystickMutex_;
    std::array<sdk::proto::JoystickState, 6> hostJoysticks_{};

    mutable std::mutex uiStateMutex_;
    std::shared_ptr<const HostUiState> uiState_;

    mutable std::mutex mutex_;
    std::unique_ptr<core::match::MatchWorld> world_;
    std::unique_ptr<core::match::MatchController> controller_;
    std::unique_ptr<net::HostNetLink> link_;
    net::SnapshotBroadcaster broadcaster_;
    net::InviteSecret secret_;

    sdk::RobotId hostRobotId_;
    bool hostReady_ = true;
    bool spectatorsEnabled_ = true;
    core::match::ManualBrain* hostManualBrain_ = nullptr;
    LocalRobotHook localRobotHook_;
    std::string hostConfigJson_;

    std::map<sdk::net::PeerId, PeerSlot> peers_;
    // Disconnected players waiting to rejoin their exact slot by rejoinToken
    std::vector<PeerSlot> disconnectedSlots_;

    sdk::SimTimeUs hostNetTimeUs_ = 1'000'000;  // strictly monotonic room network clock (never resets)
    std::uint32_t poseEpoch_ = 1;
    std::uint32_t snapshotSeq_ = 0;
    std::string lastBroadcastGameMsg_;
    std::uint64_t ticksSinceBroadcast_ = 0;
    std::uint64_t ticksSinceHud_ = 0;
    std::uint64_t ticksSinceUiSnapshot_ = 0;
    sdk::StoppableThread loopThread_;
};

}  // namespace wpiemu::app::host
