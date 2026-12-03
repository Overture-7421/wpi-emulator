#pragma once

// Qt-free multiplayer client runtime v2 serving ALL three client roles:
//  - EmulatorPlayer (wpiemu_app): simulates its own robot 100% locally in 1:1 lock-step with unmodified
//    WPILib code and exact solo physics parity; streams OwnerRobotStateMsg at 50 Hz; zero RTT pullback.
//  - SimplifiedPlayer (wpiemu_client): simulates its own robot 100% locally with ManualBrain at 200 Hz
//    and exact solo physics parity; streams OwnerRobotStateMsg at 50 Hz; zero RTT pullback.
//  - Spectator: zero-physics smooth cubic-Hermite + ballistic SnapshotInterpolator for all robots & game pieces.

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

#include "host/multiplayer_host.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/core/match/match_world.h"
#include "wpiemu/net/clock_sync.h"
#include "wpiemu/net/match_link.h"
#include "wpiemu/net/state_replicator.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/core/stoppable_thread.h"
#include "wpiemu/sdk/game/sound_cue_queue.h"
#include "wpiemu/sdk/net/match_messages.h"
#include "wpiemu/sdk/telemetry/snapshot.h"

namespace wpiemu::app::host {

struct ClientMatchOptions {
    net::InviteLink invite;
    std::string appVersion = "0.0.0";
    std::string displayName = "Player";
    sdk::net::ClientRole role = sdk::net::ClientRole::SimplifiedPlayer;
    sdk::Alliance preferredAlliance = sdk::Alliance::Blue;
    std::optional<sdk::RobotStartPose> preferredStartPose;
    sdk::RobotConfig robotConfig;
    core::match::ManualInputMap inputMap;
    std::optional<std::array<std::uint8_t, 16>> rejoinToken;
    int physicsWorkers = 1;
    std::unique_ptr<net::IPacketSocket> socket;
    const sdk::IWallClock* wallClock = nullptr;
};

struct ClientNetMetrics {
    std::uint64_t appliedSnapshots = 0;
    std::uint64_t appliedTeleports = 0;
    std::uint64_t sentOwnerFrames = 0;
    double rttMs = 0.0;
    double jitterMs = 0.0;
};

enum class ClientSessionState { Connecting, Joined, Rejected, Disconnected };

// Immutable UI observation snapshot so the UI thread never blocks on simulation or network locks.
struct ClientUiState {
    ClientSessionState sessionState = ClientSessionState::Connecting;
    std::string statusDetail = "Connecting...";
    sdk::RobotId assignedRobotId;
    sdk::proto::AllianceStation assignedStation = sdk::proto::AllianceStation::Blue1;
    std::array<std::uint8_t, 16> rejoinToken{};
    std::string gamePluginId;
    core::match::MatchPhase matchPhase = core::match::MatchPhase::Lobby;
    double rttMs = 0.0;
    sdk::RobotStartPose currentStartPose;
    std::string lastSetupNotice;
    std::vector<RosterMemberInfo> roster;
};

class MultiplayerClient {
public:
    static sdk::Result<std::unique_ptr<MultiplayerClient>> create(const HostMatchRegistries& reg,
                                                                  ClientMatchOptions opts);
    ~MultiplayerClient();

    MultiplayerClient(const MultiplayerClient&) = delete;
    MultiplayerClient& operator=(const MultiplayerClient&) = delete;

    // Synchronous single step (for deterministic tests): polls network, steps local world, streams OwnerRobotStateMsg.
    void stepOnce(bool advanceSim = true);
    void startLoop();
    void stopLoop();

    // ---- player controls (thread-safe) ---------------------------------------------------
    void setReady(bool ready);
    void setJoysticks(const std::array<sdk::proto::JoystickState, 6>& joysticks);
    void setInputMap(core::match::ManualInputMap map);
    sdk::Status requestLobbySetup(std::optional<sdk::Alliance> alliance,
                                  std::optional<sdk::RobotStartPose> startPose,
                                  bool resetStartPose = false);
    std::vector<sdk::StartPosition> legalStartPresets() const;
    sdk::Status validateLocalStartPose(sdk::Alliance alliance, const sdk::RobotStartPose& pose) const;
    sdk::RobotStartPose currentStartPose() const { return uiState()->currentStartPose; }
    std::string lastSetupNotice() const { return uiState()->lastSetupNotice; }
    void clearSetupNotice();

    // ---- emulator client IPC hook (for EmulatorPlayer running local unmodified robot code) ---
    using LocalRobotHook = MultiplayerHost::LocalRobotHook;
    void setLocalRobotHook(LocalRobotHook hook);
    void applyLocalActuatorFrame(const sdk::proto::ActuatorFrame& frame);
    bool buildLocalSensorFrame(sdk::proto::SensorFrame& out, bool fullFrame);
    sdk::proto::DsState effectiveDriverStation() const;

    // ---- observation (thread-safe, lock-free against sim/net mutex) ----------------------
    std::shared_ptr<const ClientUiState> uiState() const;
    ClientSessionState sessionState() const { return uiState()->sessionState; }
    std::string statusDetail() const { return uiState()->statusDetail; }
    sdk::RobotId assignedRobotId() const { return uiState()->assignedRobotId; }
    sdk::proto::AllianceStation assignedStation() const { return uiState()->assignedStation; }
    std::array<std::uint8_t, 16> rejoinToken() const { return uiState()->rejoinToken; }
    std::string gamePluginId() const { return uiState()->gamePluginId; }
    std::vector<RosterMemberInfo> roster() const { return uiState()->roster; }
    core::match::MatchPhase matchPhase() const { return uiState()->matchPhase; }
    double rttMs() const { return uiState()->rttMs; }
    ClientNetMetrics netMetrics() const;
    std::shared_ptr<const sdk::ISimSnapshot> latestSnapshot() const { return snapshotSlot_.latest(); }
    std::vector<sdk::SoundCue> takeSoundCues(std::size_t maxCues = 32);

    core::match::MatchWorld* replicaWorld() { return replica_.get(); }
    const core::match::MatchWorld* replicaWorld() const { return replica_.get(); }

private:
    MultiplayerClient(HostMatchRegistries reg, ClientMatchOptions opts);
    sdk::Status init();

    void handleNetEvent(const net::ClientInboundEvent& ev);
    void handleJoinAccept(const sdk::net::JoinAcceptMsg& acc);
    void handleRobotSpecSync(const sdk::net::RobotSpecSyncMsg& spec);
    void handleRobotRemoved(const sdk::net::RobotRemovedMsg& msg);
    void handleMatchControl(const sdk::net::MatchControlMsg& mc);
    void handleRobotTeleport(const sdk::net::RobotTeleportMsg& tp);
    void handleCoreSnapshot(const sdk::net::WorldCoreSnapshotMsg& snap);
    void handleHudUpdate(const sdk::net::WorldHudUpdateMsg& hud);
    void handleEntityLifecycle(const sdk::net::EntityLifecycleMsg& msg);
    void handleEntityChunk(const sdk::net::WorldEntityChunkMsg& chunk);
    void resetLocalWorldLocked();
    sdk::proto::DsState effectiveDriverStationLocked() const;
    void buildReplicaWorldLocked();
    void ensureRobotInReplicaLocked(sdk::RobotId id, sdk::proto::AllianceStation station,
                                    const std::string& name, const sdk::RobotConfig& cfg,
                                    const std::optional<sdk::RobotStartPose>& startPose = std::nullopt,
                                    bool replaceConfigIfChanged = false);
    void streamOwnerRobotStateLocked();
    void appendInterpolatedEntityGroupsLocked(sdk::SimTimeUs renderHostNetTimeUs,
                                              sdk::SimSnapshotData& out) const;
    void publishClientSnapshotLocked();
    void refreshUiStateLocked();

    HostMatchRegistries reg_;
    ClientMatchOptions opts_;
    sdk::SteadyWallClock defaultWallClock_;
    const sdk::IWallClock& wallClock_;
    sdk::SoundCueQueue soundQueue_;
    sdk::LatestSnapshotSlot snapshotSlot_;

    mutable std::mutex joystickMutex_;
    std::array<sdk::proto::JoystickState, 6> localJoysticks_{};

    mutable std::mutex uiStateMutex_;
    std::shared_ptr<const ClientUiState> uiState_;

    mutable std::mutex mutex_;
    std::unique_ptr<net::ClientNetLink> link_;
    net::ClockSync clockSync_;
    net::SnapshotInterpolator interpolator_;

    ClientSessionState state_ = ClientSessionState::Connecting;
    std::string statusDetail_ = "Connecting...";
    sdk::net::PeerId assignedPeerId_ = sdk::net::kInvalidPeerId;
    sdk::RobotId assignedRobotId_;
    sdk::proto::AllianceStation assignedStation_ = sdk::proto::AllianceStation::Blue1;
    std::array<std::uint8_t, 16> rejoinToken_{};
    std::string gamePluginId_;
    std::vector<sdk::ReplicatedEntityGroupDesc> entityGroups_;
    sdk::net::MatchTimelineWire timeline_;
    core::match::MatchPhase matchPhase_ = core::match::MatchPhase::Lobby;
    sdk::SimTimeUs scheduledTransitionNetTimeUs_ = 0;
    core::match::MatchPhase scheduledNextPhase_ = core::match::MatchPhase::Lobby;
    std::uint32_t poseEpoch_ = 1;
    double phaseRemainingS_ = 0.0;
    std::string gameSpecificMessage_;
    int redScore_ = 0;
    int blueScore_ = 0;
    std::vector<RosterMemberInfo> roster_;
    std::map<sdk::RobotId, std::shared_ptr<const sdk::RobotConfig>> knownSpecs_;
    std::map<sdk::RobotId, std::string> knownNames_;
    std::map<sdk::RobotId, sdk::proto::AllianceStation> knownStations_;
    std::map<sdk::RobotId, sdk::RobotStartPose> knownStartPoses_;
    sdk::RobotStartPose currentStartPose_;
    std::string lastSetupNotice_;

    // Local physics world (own robot simulated 100% locally + drivetrain-free remote collision proxies;
    // null for watch-only spectators).
    std::unique_ptr<core::match::MatchWorld> replica_;
    core::match::ManualBrain* ownManualBrain_ = nullptr;
    LocalRobotHook localRobotHook_;
    std::vector<sdk::net::HudEntryWire> lastHostHud_;

    std::uint32_t outFrameSeq_ = 0;
    std::uint32_t lastSnapSeq_ = 0;
    std::uint32_t pingSeq_ = 0;
    bool desiredReady_ = false;
    std::uint64_t ticksSinceStream_ = 0;
    std::uint64_t ticksSinceSnapshot_ = 0;
    std::chrono::steady_clock::time_point lastPingAt_{};
    ClientNetMetrics metrics_;
    sdk::StoppableThread loopThread_;
};

}  // namespace wpiemu::app::host
