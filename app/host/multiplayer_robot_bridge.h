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
#include "host/robot_session.h"
#include "wpiemu/core/launcher/robot_launcher.h"
#include "wpiemu/core/match/match_world.h"
#include "wpiemu/core/runtime/robot_link.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/ipc/lockstep.h"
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
    const std::string& endpoint() const { return endpoint_; }

private:
    class LogQueue;
    class OutputSink;
    class QueueLogger;

    explicit MultiplayerRobotBridge(const sdk::IWallClock* clock);

    void handleEvent(core::runtime::InboundEvent& ev, core::match::MatchWorld& world, sdk::RobotId localRobotId,
                     const sdk::proto::DsState& ds);
    void handleMessage(sdk::proto::Message& msg, core::match::MatchWorld& world, sdk::RobotId localRobotId,
                       const sdk::proto::DsState& ds);
    void handleHello(const sdk::proto::Hello& hello, core::match::MatchWorld& world, sdk::RobotId localRobotId,
                     const sdk::proto::DsState& ds);
    void handleActuator(const sdk::proto::ActuatorFrame& frame, core::match::MatchWorld& world,
                        sdk::RobotId localRobotId);
    void handleDisconnect(const std::string& why, core::match::MatchWorld& world, sdk::RobotId localRobotId);
    void sendToRobot(const sdk::proto::Message& msg, core::match::MatchWorld& world, sdk::RobotId localRobotId);
    void sendDriverStation(const sdk::proto::DsState& baseDs, core::match::MatchWorld& world,
                           sdk::RobotId localRobotId);
    void sendLoopbackIfChanged(core::match::MatchWorld& world, sdk::RobotId localRobotId, bool force);
    void sendVisionSetup(core::match::MatchWorld& world, sdk::RobotId localRobotId);
    void closeLink();
    void refreshStatusLocked();

    sdk::SteadyWallClock defaultClock_;
    const sdk::IWallClock& clock_;

    std::unique_ptr<LogQueue> logs_;
    std::unique_ptr<QueueLogger> logger_;
    std::unique_ptr<OutputSink> sink_;

    std::unique_ptr<core::runtime::MessageInbox> inbox_;
    std::unique_ptr<core::runtime::RobotLinkAcceptor> acceptor_;
    std::unique_ptr<core::launcher::RobotLauncher> launcher_;
    std::string endpoint_;

    int expectedWpilibYear_ = 0;
    bool allowWpilibYearMismatch_ = false;
    std::string expectedWpilibVersion_;
    std::string photonVersion_;
    std::uint32_t preferredWatchdogMs_ = 0;
    bool awaitProgramStart_ = true;
    std::chrono::milliseconds stopGrace_{500};

    // IPC lockstep state (owned by MatchWorld thread during onTick)
    std::shared_ptr<core::runtime::IRobotLink> link_;
    std::uint64_t linkId_ = 0;
    bool helloDone_ = false;
    bool programStarted_ = false;
    bool firstActuator_ = true;
    bool needFull_ = true;
    std::uint64_t sessionCounter_ = 0;
    std::uint64_t epochCounter_ = 0;
    std::uint64_t commandCounter_ = 0;
    std::uint64_t sentLoopbackRevision_ = ~std::uint64_t{0};
    std::uint32_t watchdogMs_ = sdk::proto::kDefaultWatchdogTimeoutMs;
    sdk::proto::LockstepWindow window_;
    std::uint64_t pendingStepUs_ = 0;
    std::chrono::steady_clock::time_point tickDeadline_{};
    std::chrono::steady_clock::time_point lastDsSent_{};
    sdk::proto::DsState lastDs_{};
    bool hasLastDs_ = false;
    bool useEventWait_ = true;
    std::uint64_t robotLoops_ = 0;
    std::string refusal_;

    std::atomic<bool> stopped_{false};
    mutable std::mutex statusMutex_;
    MultiplayerRobotStatus status_;
};

}  // namespace wpiemu::app::host
