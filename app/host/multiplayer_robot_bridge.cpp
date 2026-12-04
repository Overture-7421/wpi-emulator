#include "host/multiplayer_robot_bridge.h"

#include <algorithm>
#include <utility>

namespace wpiemu::app::host {
namespace {

using namespace wpiemu::sdk;
namespace launcher = core::launcher;
namespace runtime = core::runtime;

bool dsChangedSignificantly(const proto::DsState& a, const proto::DsState& b) {
    if (a.enabled != b.enabled || a.eStop != b.eStop || a.mode != b.mode || a.station != b.station ||
        a.dsAttached != b.dsAttached || a.fmsAttached != b.fmsAttached ||
        a.gameSpecificMessage != b.gameSpecificMessage) {
        return true;
    }
    for (std::size_t i = 0; i < a.joysticks.size(); ++i) {
        const auto& ja = a.joysticks[i];
        const auto& jb = b.joysticks[i];
        if (ja.present != jb.present || ja.buttons != jb.buttons || ja.buttonCount != jb.buttonCount ||
            ja.axes != jb.axes || ja.povs != jb.povs) {
            return true;
        }
    }
    return false;
}

}  // namespace

MultiplayerRobotBridge::MultiplayerRobotBridge(const sdk::IWallClock* clock, runtime::LockstepChannelOptions channelOpts)
    : clock_(clock != nullptr ? *clock : defaultClock_),
      process_(std::make_unique<RobotProcessHost>()),
      channel_(process_->logger(), std::move(channelOpts),
               runtime::LockstepChannelCallbacks{
                   .onHelloAccepted =
                       [this](const proto::Hello&) {
                           pendingStepUs_ = 0;
                           hasLastDs_ = false;
                       },
                   .onStalled =
                       [this]() {
                           process_->logger().warn(
                               "multiplayer", "local robot stalled; match continues without blocking peers");
                       },
               }) {}

MultiplayerRobotBridge::~MultiplayerRobotBridge() { stop(); }

const std::string& MultiplayerRobotBridge::endpoint() const { return process_->endpoint(); }

runtime::MessageInbox& MultiplayerRobotBridge::activeInbox() {
    return externalInbox_ ? *externalInbox_ : process_->inbox();
}

Result<std::unique_ptr<MultiplayerRobotBridge>> MultiplayerRobotBridge::launchProject(
    const Registries& reg, const RobotConfig& config, Options options) {
    applyEnvironmentLaunchOptions(options);

    // Prepare with a temporary process host's logger so diagnostics are captured in the bridge's log queue.
    runtime::LockstepChannelOptions chOpts;
    chOpts.logCategory = "multiplayer";
    chOpts.preferredWatchdogMs = options.watchdogMs;
    chOpts.allowWpilibYearMismatch = options.allowWpilibYearMismatch;
    chOpts.awaitProgramStart = true;

    std::unique_ptr<MultiplayerRobotBridge> self(new MultiplayerRobotBridge(nullptr, chOpts));
    auto prepRes = RobotProcessHost::prepareProject(reg, config, options, self->process_->logger());
    if (!prepRes) return prepRes.error();
    PreparedProjectLaunch prep = std::move(prepRes).value();

    // Re-create bridge channel options now that inspection populated WPILib/PhotonLib versions.
    chOpts.expectedWpilibYear = prep.expectedWpilibYear;
    chOpts.expectedWpilibVersion = prep.expectedWpilibVersion;
    chOpts.photonVersion = prep.photonVersion;
    std::unique_ptr<MultiplayerRobotBridge> launched(new MultiplayerRobotBridge(nullptr, std::move(chOpts)));
    launched->stopGrace_ = options.stopGrace;

    if (Status s = launched->process_->startAcceptor(); !s) return s.error();
    if (prep.expectedWpilibYear <= 0) prep.expectedWpilibYear = config.project.wpilibYear;
    if (Status s = launched->process_->launchProcess(reg, options, prep); !s) return s.error();

    launched->process_->logger().info("multiplayer", "launching local robot project (" + prep.language + ")");
    {
        std::lock_guard lock(launched->statusMutex_);
        launched->status_.process = ProcessState::Starting;
        launched->status_.link = LinkState::Connecting;
        launched->status_.detail = "Building and starting local robot project...";
    }
    return launched;
}

std::unique_ptr<MultiplayerRobotBridge> MultiplayerRobotBridge::createForInbox(
    std::unique_ptr<runtime::MessageInbox> inbox, std::uint32_t watchdogMs, bool awaitProgramStart,
    const sdk::IWallClock* clock) {
    runtime::LockstepChannelOptions chOpts;
    chOpts.logCategory = "multiplayer";
    chOpts.preferredWatchdogMs = watchdogMs;
    chOpts.awaitProgramStart = awaitProgramStart;

    std::unique_ptr<MultiplayerRobotBridge> self(new MultiplayerRobotBridge(clock, std::move(chOpts)));
    self->externalInbox_ = std::move(inbox);
    // In deterministic tests (custom manual clock), never block waiting on wall-clock timeouts.
    self->useEventWait_ = (clock == nullptr);
    std::lock_guard lock(self->statusMutex_);
    self->status_.process = ProcessState::Running;
    self->status_.link = LinkState::Connecting;
    self->status_.detail = "Waiting for local robot IPC link...";
    return self;
}

MultiplayerHost::LocalRobotHook MultiplayerRobotBridge::makeHook() {
    return [this](core::match::MatchWorld& world, RobotId localRobotId, const proto::DsState& ds,
                  RobotHookPhase phase) { onTick(world, localRobotId, ds, phase); };
}

void MultiplayerRobotBridge::stop() {
    if (stopped_.exchange(true)) return;
    if (channel_.connected()) (void)channel_.sendControl(proto::SimCommand::Stop);
    channel_.closeLink();
    process_->stopProcess(stopGrace_);
    process_->stopAcceptorAndInbox();
    if (externalInbox_) externalInbox_->close();
    std::lock_guard lock(statusMutex_);
    status_.process = ProcessState::Exited;
    status_.link = LinkState::Disconnected;
    status_.programStarted = false;
    status_.detail = "Local robot stopped";
}

MultiplayerRobotStatus MultiplayerRobotBridge::status() const {
    std::lock_guard lock(statusMutex_);
    return status_;
}

std::vector<SessionLogEntry> MultiplayerRobotBridge::takeLogs(std::size_t maxEntries) {
    return process_->takeLogs(maxEntries);
}

void MultiplayerRobotBridge::sendDriverStation(const proto::DsState& baseDs, core::match::MatchWorld& world,
                                               RobotId localRobotId) {
    if (!channel_.connected()) return;
    proto::DsState ds = baseDs;
    if (world.batteryBrownedOut(localRobotId)) ds.enabled = false;
    if (auto gmsg = world.gameSpecificMessage()) ds.gameSpecificMessage = std::move(*gmsg);
    lastDs_ = ds;
    hasLastDs_ = true;
    lastDsSent_ = clock_.now();
    channel_.sendDriverStation(std::move(ds), world.hubOf(localRobotId));
}

void MultiplayerRobotBridge::refreshStatusLocked() {
    if (stopped_.load()) return;
    if (!channel_.refusal().empty()) {
        status_.process = ProcessState::FailedToStart;
        status_.link = LinkState::ProtocolMismatch;
        status_.detail = "Robot refused: " + channel_.refusal();
        return;
    }
    if (const auto* launcherPtr = process_->launcher()) {
        const auto ls = launcherPtr->status();
        if (ls.phase == launcher::LaunchPhase::Failed || ls.phase == launcher::LaunchPhase::Exited ||
            ls.phase == launcher::LaunchPhase::Stopped) {
            status_.process = ls.phase == launcher::LaunchPhase::Failed ? ProcessState::Crashed : ProcessState::Exited;
            status_.link = LinkState::Disconnected;
            status_.programStarted = false;
            status_.detail = ls.detail.empty() ? "Local robot process exited" : ls.detail;
            return;
        }
    }
    status_.process = channel_.connected() ? ProcessState::Running : ProcessState::Starting;
    status_.stalled = channel_.stalled();
    status_.programStarted = channel_.connected() && channel_.programStarted();
    status_.robotLoopCount = channel_.robotLoopCount();
    if (channel_.connected()) {
        status_.link = channel_.stalled() ? LinkState::Stalled : LinkState::Connected;
        status_.detail = channel_.stalled()
                             ? "Local robot stalled"
                             : (channel_.programStarted() ? "Local robot connected"
                                                          : "Robot connected, initializing...");
    } else {
        status_.link = LinkState::Connecting;
        status_.detail = process_->launcher() ? "Building and starting local robot..." : "Waiting for robot link...";
    }
}

void MultiplayerRobotBridge::onWorldReset(core::match::MatchWorld& world, RobotId localRobotId,
                                          const proto::DsState& ds) {
    if (stopped_.load() || !channel_.connected()) return;
    // Bump runEpoch and notify the HALSim extension via SimCommand::Reset so resetting MatchWorld's
    // tick counter to 0 never trips LockstepFollower's monotonic tick ProtocolError!
    (void)channel_.beginNewEpoch();
    pendingStepUs_ = 0;
    (void)channel_.sendControl(proto::SimCommand::Reset, world.hubOf(localRobotId));
    sendDriverStation(ds, world, localRobotId);
    std::lock_guard lock(statusMutex_);
    refreshStatusLocked();
}

void MultiplayerRobotBridge::onTick(core::match::MatchWorld& world, RobotId localRobotId, const proto::DsState& ds,
                                    RobotHookPhase phase) {
    if (stopped_.load()) return;

    if (phase == RobotHookPhase::WorldReset) {
        onWorldReset(world, localRobotId, ds);
        return;
    }

    auto* hub = world.hubOf(localRobotId);
    const auto visionSetup = world.visionSetupOf(localRobotId);
    auto& inbox = activeInbox();

    if (phase == RobotHookPhase::PreTick) {
        runtime::InboundEvent ev;
        const bool wasConnected = channel_.connected();
        // Event-driven 1:1 lock-step wait: if an ActuatorFrame is in flight, wait briefly on inbox
        // so normal 1-4 ms WPILib loops complete in exact lock-step without waking on coarse sleeps.
        if (useEventWait_ && channel_.connected() && channel_.outstanding()) {
            if (inbox.waitPop(ev, std::chrono::milliseconds{4})) {
                channel_.handleEvent(ev, hub, visionSetup);
            }
        }
        for (int n = 0; n < 64 && inbox.tryPop(ev); ++n) {
            channel_.handleEvent(ev, hub, visionSetup);
        }
        if (!wasConnected && channel_.connected()) sendDriverStation(ds, world, localRobotId);
        std::lock_guard lock(statusMutex_);
        refreshStatusLocked();
        return;
    }

    // PostTick: advance accumulated step budget for the robot's HAL clock so brief JVM/GC pauses
    // never leave WPILib's FPGA clock running permanently behind match time.
    const std::uint64_t fixedStepUs =
        static_cast<std::uint64_t>(std::max<sdk::SimTimeUs>(1000, world.clock().fixedStepUs()));
    if (channel_.connected() && channel_.programStarted()) {
        pendingStepUs_ = std::min<std::uint64_t>(pendingStepUs_ + fixedStepUs, 20'000u);
    }

    const auto now = clock_.now();
    (void)channel_.checkTickWatchdog(now);

    if (channel_.connected()) {
        if (!hasLastDs_ || dsChangedSignificantly(lastDs_, ds) ||
            (now - lastDsSent_) >= std::chrono::milliseconds{20}) {
            sendDriverStation(ds, world, localRobotId);
        }

        if (channel_.canSendTick() && pendingStepUs_ > 0) {
            proto::SensorFrame frame;
            if (world.buildSensorFrameFor(localRobotId, frame, channel_.needFullFrame())) {
                frame.stepUs = static_cast<std::uint32_t>(pendingStepUs_);
                if (channel_.sendSensorFrame(frame, visionSetup, now, hub)) {
                    pendingStepUs_ = 0;
                }
            }
        }
    }

    std::lock_guard lock(statusMutex_);
    refreshStatusLocked();
}

}  // namespace wpiemu::app::host
