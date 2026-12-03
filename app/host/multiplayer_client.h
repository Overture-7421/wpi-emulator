#pragma once

// Qt-free multiplayer client runtime serving ALL three client roles:
//  - SimplifiedPlayer: local predictive MatchWorld replica driven by ManualBrain + hybrid reconciliation
//  - EmulatorPlayer: local predictive MatchWorld replica driven by local robot IPC lock-step + actuator
//    streaming + hybrid reconciliation
//  - Spectator: zero-physics smooth SnapshotInterpolator of all robots + all dynamic game pieces

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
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
    core::match::ReconcileParams ownReconcile{};
    core::match::ReconcileParams remoteReconcile{0.01f, 0.35f, 0.50f, 0.35f, 0.017f, 0.52f};
    std::unique_ptr<net::IPacketSocket> socket;
    const sdk::IWallClock* wallClock = nullptr;
};

struct ReconciliationMetrics {
    std::uint64_t appliedSnapshots = 0;
    std::uint64_t ownBlends = 0;
    std::uint64_t ownSnaps = 0;
    float lastOwnErrorM = 0.f;
    float maxOwnErrorM = 0.f;
};

enum class ClientSessionState { Connecting, Joined, Rejected, Disconnected };

class MultiplayerClient {
public:
    static sdk::Result<std::unique_ptr<MultiplayerClient>> create(const HostMatchRegistries& reg,
                                                                  ClientMatchOptions opts);
    ~MultiplayerClient();

    MultiplayerClient(const MultiplayerClient&) = delete;
    MultiplayerClient& operator=(const MultiplayerClient&) = delete;

    // Synchronous single step (for deterministic tests): polls network, steps replica if playing, streams inputs/actuators.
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
    sdk::RobotStartPose currentStartPose() const;
    std::string lastSetupNotice() const;
    void clearSetupNotice();

    // ---- emulator client IPC hook (for EmulatorPlayer running local unmodified robot code) ---
    using LocalRobotHook = std::function<void(core::match::MatchWorld& world, sdk::RobotId localRobotId,
                                              const sdk::proto::DsState& ds, bool preTick)>;
    void setLocalRobotHook(LocalRobotHook hook);
    void applyLocalActuatorFrame(const sdk::proto::ActuatorFrame& frame);
    bool buildLocalSensorFrame(sdk::proto::SensorFrame& out, bool fullFrame);
    sdk::proto::DsState effectiveDriverStation() const;

    // ---- observation (thread-safe) -------------------------------------------------------
    ClientSessionState sessionState() const;
    std::string statusDetail() const;
    sdk::RobotId assignedRobotId() const;
    sdk::proto::AllianceStation assignedStation() const;
    std::array<std::uint8_t, 16> rejoinToken() const;
    std::string gamePluginId() const;
    std::vector<RosterMemberInfo> roster() const;
    core::match::MatchPhase matchPhase() const;
    double rttMs() const;
    ReconciliationMetrics reconciliationMetrics() const;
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
    void handleCoreSnapshot(const sdk::net::WorldCoreSnapshotMsg& snap);
    void handleEntityChunk(const sdk::net::WorldEntityChunkMsg& chunk);
    void applyMatchPhaseLocked(core::match::MatchPhase next);
    sdk::proto::DsState effectiveDriverStationLocked() const;
    void buildReplicaWorldLocked();
    void ensureRobotInReplicaLocked(sdk::RobotId id, sdk::proto::AllianceStation station,
                                    const std::string& name, const sdk::RobotConfig& cfg,
                                    const std::optional<sdk::RobotStartPose>& startPose = std::nullopt);
    void streamInputsOrActuatorsLocked();
    void publishClientSnapshotLocked();

    HostMatchRegistries reg_;
    ClientMatchOptions opts_;
    sdk::SteadyWallClock defaultWallClock_;
    const sdk::IWallClock& wallClock_;
    sdk::SoundCueQueue soundQueue_;
    sdk::LatestSnapshotSlot snapshotSlot_;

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
    core::match::MatchPhase matchPhase_ = core::match::MatchPhase::Lobby;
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

    // Local predictive replica (playing clients only; null for spectators)
    std::unique_ptr<core::match::MatchWorld> replica_;
    core::match::ManualBrain* ownManualBrain_ = nullptr;
    LocalRobotHook localRobotHook_;
    std::array<sdk::proto::JoystickState, 6> localJoysticks_{};
    std::vector<sdk::net::HudNumberWire> lastHostHud_;

    std::uint32_t outFrameSeq_ = 0;
    std::uint32_t lastSnapSeq_ = 0;
    std::uint32_t pingSeq_ = 0;
    struct OwnPoseRecord {
        std::uint16_t seq16 = 0;
        sdk::Pose3 pose;
    };
    std::deque<OwnPoseRecord> ownPoseHistory_;
    bool desiredReady_ = false;
    std::uint64_t ticksSinceStream_ = 0;
    std::uint64_t ticksSinceSnapshot_ = 0;
    std::chrono::steady_clock::time_point lastPingAt_{};
    ReconciliationMetrics metrics_;
    sdk::StoppableThread loopThread_;
};

}  // namespace wpiemu::app::host
