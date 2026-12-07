#pragma once

// Qt-free IPC + process bridge attaching one unmodified WPILib robot project to a live
// MultiplayerHost (host player's robot) or MultiplayerClient (EmulatorPlayer's local replica).
// Preserves the lock-step 1-outstanding-tick invariant (LockstepWindow), epoch/session checks,
// watchdog stall handling (without blocking the match for other players), and full process-tree
// teardown on stop/destruction.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "host/multiplayer_host.h"
#include "host/robot_process_host.h"
#include "host/robot_session.h"
#include "wpiemu/core/match/match_world.h"
#include "wpiemu/core/runtime/robot_link.h"
#include "wpiemu/core/runtime/robot_lockstep_channel.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/telemetry/session_status.h"

namespace wpiemu::app::host {

struct MultiplayerRobotStatus {
    sdk::ProcessState process = sdk::ProcessState::Idle;
    sdk::LinkState link = sdk::LinkState::Disconnected;
    bool programStarted = false;
    bool stalled = false;
    std::uint64_t robotLoopCount = 0;
    std::string detail;
};

class MultiplayerRobotBridge {
public:
    // Launches an unmodified WPILib robot project with the HALSim extension and binds it to an IPC acceptor.
    static sdk::Result<std::unique_ptr<MultiplayerRobotBridge>> launchProject(
        const Registries& registries, const sdk::RobotConfig& config, Options options);

    // Creates a bridge directly over a pre-connected IRobotLink / MessageInbox (for deterministic IPC tests).
    static std::unique_ptr<MultiplayerRobotBridge> createForInbox(
        std::unique_ptr<core::runtime::MessageInbox> inbox, std::uint32_t watchdogMs = 2000,
        bool awaitProgramStart = false, const sdk::IWallClock* clock = nullptr);

    ~MultiplayerRobotBridge();
    MultiplayerRobotBridge(const MultiplayerRobotBridge&) = delete;
    MultiplayerRobotBridge& operator=(const MultiplayerRobotBridge&) = delete;

    // Returns a tick hook suitable for MultiplayerHost::setLocalRobotHook or MultiplayerClient::setLocalRobotHook.
    // Caller must clear the hook and stop the match loop before destroying this bridge.
    MultiplayerHost::LocalRobotHook makeHook();

    // Synchronous tick step (also invoked by makeHook()). Must be called from the MatchWorld owning thread.
    void onTick(core::match::MatchWorld& world, sdk::RobotId localRobotId, const sdk::proto::DsState& ds,
                RobotHookPhase phase);

    // Resets the lock-step epoch and sends SimCommand::Reset to the robot process when the match world resets.
    void onWorldReset(core::match::MatchWorld& world, sdk::RobotId localRobotId, const sdk::proto::DsState& ds);

    void stop();

    MultiplayerRobotStatus status() const;
    std::vector<sdk::SessionLogEntry> takeLogs(std::size_t maxEntries = 500);
    const std::string& endpoint() const;

private:
    MultiplayerRobotBridge(const sdk::IWallClock* clock, std::unique_ptr<RobotProcessHost> process,
                           core::runtime::LockstepChannelOptions channelOpts);

    core::runtime::MessageInbox& activeInbox();
    void sendDriverStation(const sdk::proto::DsState& baseDs, core::match::MatchWorld& world,
                           sdk::RobotId localRobotId);
    void refreshStatusLocked();

    sdk::SteadyWallClock defaultClock_;
    const sdk::IWallClock& clock_;

    std::unique_ptr<RobotProcessHost> process_;
    std::unique_ptr<core::runtime::MessageInbox> externalInbox_;
    std::chrono::milliseconds stopGrace_{500};

    core::runtime::RobotLockstepChannel channel_;
    std::uint64_t pendingStepUs_ = 0;
    std::chrono::steady_clock::time_point lastDsSent_{};
    sdk::proto::DsState lastDs_{};
    bool hasLastDs_ = false;
    bool useEventWait_ = true;

    std::atomic<bool> stopped_{false};
    mutable std::mutex statusMutex_;
    MultiplayerRobotStatus status_;
};

}  // namespace wpiemu::app::host
