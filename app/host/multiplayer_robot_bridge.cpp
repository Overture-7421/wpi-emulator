#include "host/multiplayer_robot_bridge.h"

#include <algorithm>
#include <deque>
#include <filesystem>

#include "wpiemu/core/launcher/extension_locator.h"
#include "wpiemu/core/launcher/jdk_policy.h"
#include "wpiemu/core/launcher/output_level.h"
#include "wpiemu/core/launcher/project_inspector.h"
#include "wpiemu/ipc/binary_codec.h"
#include "wpiemu/ipc/endpoint.h"
#include "wpiemu/ipc/local_ipc.h"
#include "wpiemu/sdk/core/environment.h"
#include "wpiemu/sdk/ipc/lifecycle.h"

namespace wpiemu::app::host {
namespace {

using namespace wpiemu::sdk;
namespace fs = std::filesystem;
namespace launcher = core::launcher;
namespace runtime = core::runtime;

constexpr bool kWindows = fs::path::preferred_separator == '\\';
constexpr std::size_t kMaxQueuedLogs = 20000;

std::int64_t wallMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

std::string detectLanguage(const fs::path& dir, const std::string& configured) {
    if (configured == "java" || configured == "cpp") return configured;
    std::error_code ec;
    if (fs::exists(dir / "src" / "main" / "cpp", ec) && !fs::exists(dir / "src" / "main" / "java", ec)) return "cpp";
    return "java";
}

fs::path pickJdkHome(const Options& options, int wpilibYear, std::string_view installFolder) {
    std::optional<launcher::WpilibInstall> install;
    if (!options.wpilibHome.empty()) install = launcher::wpilibInstallAt(options.wpilibHome, wpilibYear);
    else if (wpilibYear > 0) install = launcher::findWpilibInstall(wpilibYear, {}, installFolder);
    const std::optional<std::string> javaHomeEnv = sdk::readEnvironment("JAVA_HOME");
    for (const launcher::JdkSource source : launcher::kJdkSources) {
        switch (source) {
            case launcher::JdkSource::Setting:
                if (!options.javaHome.empty()) return options.javaHome;
                break;
            case launcher::JdkSource::WpilibInstall:
                if (install && !install->jdkHome.empty()) return install->jdkHome;
                break;
            case launcher::JdkSource::JavaHome:
                if (javaHomeEnv && !javaHomeEnv->empty()) {
                    std::error_code ec;
                    const fs::path candidate(*javaHomeEnv);
                    if (fs::is_regular_file(candidate / "bin" / (kWindows ? "java.exe" : "java"), ec) ||
                        fs::is_regular_file(candidate / "bin" / (kWindows ? "java" : "java.exe"), ec))
                        return candidate;
                }
                break;
            case launcher::JdkSource::Path:
            case launcher::JdkSource::WpilibOtherSeason:
            case launcher::JdkSource::Managed:
                break;
        }
    }
    return {};
}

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

class MultiplayerRobotBridge::LogQueue {
public:
    void add(SessionLogEntry entry) {
        std::lock_guard lock(mutex_);
        queue_.push_back(std::move(entry));
        if (queue_.size() > kMaxQueuedLogs) queue_.pop_front();
    }
    std::vector<SessionLogEntry> take(std::size_t max) {
        std::lock_guard lock(mutex_);
        std::vector<SessionLogEntry> out;
        const std::size_t n = std::min(max, queue_.size());
        out.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            out.push_back(std::move(queue_.front()));
            queue_.pop_front();
        }
        return out;
    }

private:
    mutable std::mutex mutex_;
    std::deque<SessionLogEntry> queue_;
};

class MultiplayerRobotBridge::OutputSink final : public launcher::ILogSink {
public:
    explicit OutputSink(LogQueue& queue) : queue_(queue) {}
    void line(launcher::OutputStream stream, std::string_view text) override {
        SessionLogEntry e;
        e.timestampMs = wallMs();
        e.stream = stream == launcher::OutputStream::Stderr ? LogStream::Stderr : LogStream::Stdout;
        e.level = launcher::classifyOutputLine(stream, text);
        e.source = stream == launcher::OutputStream::Stderr ? "robot.stderr" : "robot";
        e.text = std::string(text);
        queue_.add(std::move(e));
    }

private:
    LogQueue& queue_;
};

class MultiplayerRobotBridge::QueueLogger final : public ILogger {
public:
    explicit QueueLogger(LogQueue& queue) : queue_(queue) {}
    void log(LogLevel level, std::string_view category, std::string_view message) override {
        if (level == LogLevel::Trace) return;
        SessionLogEntry e;
        e.timestampMs = wallMs();
        e.level = level;
        e.stream = LogStream::Emulator;
        e.source = std::string(category);
        e.text = std::string(message);
        queue_.add(std::move(e));
    }

private:
    LogQueue& queue_;
};

MultiplayerRobotBridge::MultiplayerRobotBridge(const sdk::IWallClock* clock)
    : clock_(clock != nullptr ? *clock : defaultClock_),
      logs_(std::make_unique<LogQueue>()),
      logger_(std::make_unique<QueueLogger>(*logs_)),
      sink_(std::make_unique<OutputSink>(*logs_)) {}

MultiplayerRobotBridge::~MultiplayerRobotBridge() { stop(); }

Result<std::unique_ptr<MultiplayerRobotBridge>> MultiplayerRobotBridge::launchProject(
    const Registries& reg, const RobotConfig& config, Options options) {
    if (reg.json == nullptr) return makeError(ErrorCode::InvalidArgument, "incomplete registries for robot launch");

    std::error_code ec;
    if (options.projectDir.empty() || !fs::is_directory(options.projectDir, ec))
        return makeError(ErrorCode::NotFound, "Robot project folder does not exist: " + options.projectDir.string());
    const fs::path wrapper = launcher::gradleWrapperPath(options.projectDir, kWindows);
    if (!fs::exists(wrapper, ec))
        return makeError(ErrorCode::NotFound, "Project has no Gradle wrapper (" + wrapper.filename().string() + ")");

    const auto projectReport = launcher::ProjectInspector(*reg.json).inspect(options.projectDir);
    const int expectedWpilibYear = projectReport ? projectReport.value().wpilibYear : 0;
    const sdk::SeasonProfile* season = reg.seasons != nullptr ? reg.seasons->find(expectedWpilibYear) : nullptr;
    if (season == nullptr && reg.seasons != nullptr) season = reg.seasons->defaultSeason();

    fs::path resolvedExtension = options.extensionLibrary;
    if (!resolvedExtension.empty()) {
        if (!fs::exists(resolvedExtension, ec))
            return makeError(ErrorCode::NotFound, "HALSim extension not found: " + resolvedExtension.string());
    } else {
        const int extensionYear =
            season != nullptr ? season->year : (expectedWpilibYear > 0 ? expectedWpilibYear : config.project.wpilibYear);
        const fs::path buildTree = (extensionYear > 0 && extensionYear == options.extensionSearch.buildTreeSeason)
                                       ? options.extensionSearch.buildTreeLibrary
                                       : fs::path();
        resolvedExtension = launcher::locateHalsimExtension(options.extensionSearch.applicationDir, &sdk::readEnvironment,
                                                            extensionYear, buildTree);
        if (resolvedExtension.empty())
            return makeError(ErrorCode::NotFound, "No HALSim extension found for WPILib " + std::to_string(extensionYear));
    }

    std::unique_ptr<MultiplayerRobotBridge> self(new MultiplayerRobotBridge(nullptr));
    self->expectedWpilibYear_ = expectedWpilibYear;
    self->allowWpilibYearMismatch_ = options.allowWpilibYearMismatch;
    if (projectReport) {
        self->expectedWpilibVersion_ = projectReport.value().gradleRioVersion;
        self->photonVersion_ = projectReport.value().photonLibVersion();
    }
    self->preferredWatchdogMs_ = options.watchdogMs;
    self->awaitProgramStart_ = true;
    self->stopGrace_ = options.stopGrace;
    self->inbox_ = std::make_unique<runtime::MessageInbox>();

    const ipc::ConnectionEndpoint endpoint = ipc::ConnectionEndpoint::generate();
    auto server = ipc::makeLocalServer(endpoint);
    if (!server) return makeError(server.error().code, "cannot open IPC endpoint: " + server.error().message);
    self->acceptor_ = std::make_unique<runtime::RobotLinkAcceptor>(
        std::move(server).value(), std::make_shared<ipc::BinaryMessageCodec>(), *self->inbox_, self->logger_.get());
    if (Status s = self->acceptor_->start(); !s)
        return makeError(s.error().code, "cannot listen for local robot: " + s.error().message);
    self->endpoint_ = self->acceptor_->endpoint();

    launcher::LaunchRequest req;
    req.projectDir = options.projectDir;
    req.language = detectLanguage(options.projectDir, config.project.language);
    req.wpilibYear = projectReport ? projectReport.value().wpilibYear : config.project.wpilibYear;
    if (season != nullptr) req.launchProfile = season->launchProfile;
    req.mode = options.launchMode;
    req.release = options.release;
    req.extensionLibrary = resolvedExtension;
    req.ipcEndpoint = self->endpoint_;
    req.scratchDir = options.scratchDir.empty() ? fs::temp_directory_path() / "wpiemu" : options.scratchDir;
    req.javaHome =
        pickJdkHome(options, req.wpilibYear, season != nullptr ? std::string_view(season->installFolder) : std::string_view());
    req.gradleOffline = options.gradleOffline;
    req.extraGradleArgs = options.extraGradleArgs;
    req.extraEnv[sdk::env_names::kLiveDiscovery] = options.preStartPolling ? "1" : "0";
    for (const auto& [k, v] : options.extraEnv) req.extraEnv[k] = v;
    fs::create_directories(req.scratchDir, ec);

    self->launcher_ = std::make_unique<launcher::RobotLauncher>(launcher::systemProcessFactory(), *reg.json, *self->logger_);
    if (Status s = self->launcher_->launch(req, *self->sink_); !s)
        return makeError(s.error().code, "Could not launch robot project: " + s.error().message);

    self->logger_->info("multiplayer", "launching local robot project (" + req.language + ")");
    {
        std::lock_guard lock(self->statusMutex_);
        self->status_.process = ProcessState::Starting;
        self->status_.link = LinkState::Connecting;
        self->status_.detail = "Building and starting local robot project...";
    }
    return self;
}

std::unique_ptr<MultiplayerRobotBridge> MultiplayerRobotBridge::createForInbox(
    std::unique_ptr<runtime::MessageInbox> inbox, std::uint32_t watchdogMs, bool awaitProgramStart,
    const sdk::IWallClock* clock) {
    std::unique_ptr<MultiplayerRobotBridge> self(new MultiplayerRobotBridge(clock));
    self->inbox_ = std::move(inbox);
    self->preferredWatchdogMs_ = watchdogMs;
    self->awaitProgramStart_ = awaitProgramStart;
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
                  RobotHookPhase phase) {
        onTick(world, localRobotId, ds, phase);
    };
}

void MultiplayerRobotBridge::stop() {
    if (stopped_.exchange(true)) return;
    if (link_ && helloDone_) {
        proto::SimControl stopMsg;
        stopMsg.command = proto::SimCommand::Stop;
        stopMsg.commandId = ++commandCounter_;
        stopMsg.sessionId = window_.sessionId();
        stopMsg.runEpoch = window_.runEpoch();
        (void)link_->send(stopMsg);
    }
    closeLink();
    if (launcher_) {
        launcher_->stop(stopGrace_);
        launcher_.reset();
    }
    if (acceptor_) {
        acceptor_->stop();
        acceptor_.reset();
    }
    if (inbox_) inbox_->close();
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

std::vector<SessionLogEntry> MultiplayerRobotBridge::takeLogs(std::size_t maxEntries) { return logs_->take(maxEntries); }

void MultiplayerRobotBridge::closeLink() {
    if (link_) link_->close();
    link_.reset();
    linkId_ = 0;
}

void MultiplayerRobotBridge::sendToRobot(const proto::Message& msg, core::match::MatchWorld& world,
                                         RobotId localRobotId) {
    if (!link_) return;
    if (Status s = link_->send(msg); !s) handleDisconnect("send failed: " + s.error().message, world, localRobotId);
}

void MultiplayerRobotBridge::sendVisionSetup(core::match::MatchWorld& world, RobotId localRobotId) {
    if (!link_ || !helloDone_) return;
    if (auto setup = world.visionSetupOf(localRobotId)) {
        setup->photonVersion = photonVersion_;
        sendToRobot(*setup, world, localRobotId);
    }
}

void MultiplayerRobotBridge::sendLoopbackIfChanged(core::match::MatchWorld& world, RobotId localRobotId, bool force) {
    if (!link_ || !helloDone_) return;
    auto* hub = world.hubOf(localRobotId);
    if (!hub) return;
    const std::uint64_t rev = hub->mappingRevision();
    if (!force && rev == sentLoopbackRevision_) return;
    sentLoopbackRevision_ = rev;
    sendToRobot(hub->loopbackSet(), world, localRobotId);
}

void MultiplayerRobotBridge::sendDriverStation(const proto::DsState& baseDs, core::match::MatchWorld& world,
                                               RobotId localRobotId) {
    if (!link_ || !helloDone_) return;
    proto::DsState ds = baseDs;
    if (world.batteryBrownedOut(localRobotId)) ds.enabled = false;
    if (auto gmsg = world.gameSpecificMessage()) ds.gameSpecificMessage = std::move(*gmsg);
    ds.sessionId = window_.sessionId();
    ds.runEpoch = window_.runEpoch();
    lastDs_ = ds;
    hasLastDs_ = true;
    lastDsSent_ = clock_.now();
    sendToRobot(ds, world, localRobotId);
}

void MultiplayerRobotBridge::handleHello(const proto::Hello& hello, core::match::MatchWorld& world,
                                         RobotId localRobotId, const proto::DsState& ds) {
    if (helloDone_) return;
    proto::HelloAck ack;
    const bool protocolMismatch = hello.protocolVersion < proto::kMinCompatibleProtocolVersion;
    const bool seasonMismatch =
        expectedWpilibYear_ > 0 && hello.wpilibYear > 0 && hello.wpilibYear != expectedWpilibYear_;
    if (protocolMismatch || (seasonMismatch && !allowWpilibYearMismatch_)) {
        ack.accepted = false;
        ack.reason = protocolMismatch
                         ? "protocol version " + std::to_string(hello.protocolVersion) + " is too old"
                         : "WPILib year " + std::to_string(hello.wpilibYear) + " does not match project year " +
                               std::to_string(expectedWpilibYear_);
        refusal_ = ack.reason;
        sendToRobot(ack, world, localRobotId);
        logger_->error("multiplayer", "local robot refused: " + ack.reason);
        closeLink();
        return;
    }

    if (!seasonMismatch && !expectedWpilibVersion_.empty() && !hello.wpilibVersion.empty() &&
        hello.wpilibVersion != expectedWpilibVersion_) {
        logger_->warn("multiplayer", "project uses WPILib " + expectedWpilibVersion_ +
                                         " while HALSim extension was built for " + hello.wpilibVersion);
    }

    programStarted_ = !awaitProgramStart_;
    if (auto* hub = world.hubOf(localRobotId)) hub->clearDevices();
    watchdogMs_ = proto::negotiateWatchdogTimeoutMs(hello.proposedWatchdogMs, preferredWatchdogMs_);
    window_.begin(++sessionCounter_, ++epochCounter_);
    pendingStepUs_ = 0;
    needFull_ = true;
    firstActuator_ = true;
    sentLoopbackRevision_ = ~std::uint64_t{0};

    ack.accepted = true;
    ack.clockMode = proto::ClockMode::Lockstep;
    ack.stepUs = static_cast<std::uint32_t>(world.clock().fixedStepUs());
    ack.sessionId = window_.sessionId();
    ack.discoveryOnly = false;
    ack.enableL3Hooks = false;
    ack.runEpoch = window_.runEpoch();
    ack.watchdogTimeoutMs = watchdogMs_;
    ack.watchdogPolicy = proto::WatchdogPolicy::ResumeRealtime;
    sendToRobot(ack, world, localRobotId);
    helloDone_ = true;

    sendVisionSetup(world, localRobotId);
    sendLoopbackIfChanged(world, localRobotId, true);
    sendDriverStation(ds, world, localRobotId);
    logger_->info("multiplayer", "local robot connected (" + hello.programName + ", WPILib " + hello.wpilibVersion + ")");
}

void MultiplayerRobotBridge::handleActuator(const proto::ActuatorFrame& frame, core::match::MatchWorld& world,
                                            RobotId localRobotId) {
    if (window_.stalled()) return;
    switch (window_.onAck(frame)) {
        case proto::AckVerdict::Completed:
            robotLoops_ = frame.robotLoopCount;
            if (auto* hub = world.hubOf(localRobotId)) {
                hub->onActuatorFrame(frame);
                if (firstActuator_) {
                    firstActuator_ = false;
                    hub->markDiscoveryComplete();
                }
            }
            sendLoopbackIfChanged(world, localRobotId, false);
            break;
        case proto::AckVerdict::Dropped:
            break;
        case proto::AckVerdict::Stalled:
            logger_->warn("multiplayer", "local robot reported a stall; match continues without blocking peers");
            break;
        case proto::AckVerdict::Stopped:
            handleDisconnect("robot left lock-step", world, localRobotId);
            break;
        case proto::AckVerdict::ProtocolError:
            handleDisconnect("protocol error from local robot", world, localRobotId);
            break;
    }
}

void MultiplayerRobotBridge::handleDisconnect(const std::string& why, core::match::MatchWorld& world,
                                              RobotId localRobotId) {
    if (!link_) return;
    logger_->warn("multiplayer", "local robot disconnected: " + why);
    closeLink();
    helloDone_ = false;
    programStarted_ = false;
    sentLoopbackRevision_ = ~std::uint64_t{0};
    window_.begin(window_.sessionId(), window_.runEpoch());
    if (auto* hub = world.hubOf(localRobotId)) hub->clearDevices();
}

void MultiplayerRobotBridge::handleMessage(proto::Message& msg, core::match::MatchWorld& world, RobotId localRobotId,
                                           const proto::DsState& ds) {
    if (const auto* hello = std::get_if<proto::Hello>(&msg)) {
        handleHello(*hello, world, localRobotId, ds);
        return;
    }
    if (!helloDone_) return;

    if (const auto* announce = std::get_if<proto::DeviceAnnounce>(&msg)) {
        if (auto* hub = world.hubOf(localRobotId)) hub->onAnnounce(*announce);
        sendLoopbackIfChanged(world, localRobotId, false);
    } else if (const auto* act = std::get_if<proto::ActuatorFrame>(&msg)) {
        handleActuator(*act, world, localRobotId);
    } else if (const auto* log = std::get_if<proto::Log>(&msg)) {
        if (proto::isLifecycleLog(*log, proto::kLifecycleProgramStarted)) {
            if (!programStarted_) {
                programStarted_ = true;
                logger_->info("multiplayer", "local robot program started; entering lock-step");
            }
            return;
        }
        logger_->log(log->level, "robot." + log->source, log->message);
    } else if (const auto* bye = std::get_if<proto::Goodbye>(&msg)) {
        handleDisconnect("robot said goodbye: " + bye->reason, world, localRobotId);
    }
}

void MultiplayerRobotBridge::handleEvent(runtime::InboundEvent& ev, core::match::MatchWorld& world,
                                         RobotId localRobotId, const proto::DsState& ds) {
    switch (ev.kind) {
        case runtime::InboundEvent::Kind::Connected:
            if (link_) handleDisconnect("replaced by a new connection", world, localRobotId);
            link_ = std::move(ev.link);
            linkId_ = ev.linkId;
            helloDone_ = false;
            break;
        case runtime::InboundEvent::Kind::Disconnected:
            if (ev.linkId == linkId_) handleDisconnect(ev.detail, world, localRobotId);
            break;
        case runtime::InboundEvent::Kind::Message:
            if (ev.linkId == linkId_) handleMessage(ev.message, world, localRobotId, ds);
            break;
    }
}

void MultiplayerRobotBridge::refreshStatusLocked() {
    if (stopped_.load()) return;
    if (!refusal_.empty()) {
        status_.process = ProcessState::FailedToStart;
        status_.link = LinkState::ProtocolMismatch;
        status_.detail = "Robot refused: " + refusal_;
        return;
    }
    if (launcher_) {
        const auto ls = launcher_->status();
        if (ls.phase == launcher::LaunchPhase::Failed || ls.phase == launcher::LaunchPhase::Exited ||
            ls.phase == launcher::LaunchPhase::Stopped) {
            status_.process = ls.phase == launcher::LaunchPhase::Failed ? ProcessState::Crashed : ProcessState::Exited;
            status_.link = LinkState::Disconnected;
            status_.programStarted = false;
            status_.detail = ls.detail.empty() ? "Local robot process exited" : ls.detail;
            return;
        }
    }
    status_.process = (link_ && helloDone_) ? ProcessState::Running : ProcessState::Starting;
    status_.stalled = window_.stalled();
    status_.programStarted = helloDone_ && programStarted_;
    status_.robotLoopCount = robotLoops_;
    if (link_ && helloDone_) {
        status_.link = window_.stalled() ? LinkState::Stalled : LinkState::Connected;
        status_.detail = window_.stalled()
                             ? "Local robot stalled"
                             : (programStarted_ ? "Local robot connected" : "Robot connected, initializing...");
    } else {
        status_.link = LinkState::Connecting;
        status_.detail = launcher_ ? "Building and starting local robot..." : "Waiting for robot link...";
    }
}

void MultiplayerRobotBridge::onWorldReset(core::match::MatchWorld& world, RobotId localRobotId,
                                          const proto::DsState& ds) {
    if (stopped_.load() || !link_ || !helloDone_) return;
    // Bump runEpoch and notify the HALSim extension via SimCommand::Reset so resetting MatchWorld's
    // tick counter to 0 never trips LockstepFollower's monotonic tick ProtocolError!
    ++epochCounter_;
    window_.begin(window_.sessionId(), epochCounter_);
    pendingStepUs_ = 0;
    needFull_ = true;

    proto::SimControl resetMsg;
    resetMsg.command = proto::SimCommand::Reset;
    resetMsg.commandId = ++commandCounter_;
    resetMsg.sessionId = window_.sessionId();
    resetMsg.runEpoch = window_.runEpoch();
    sendToRobot(resetMsg, world, localRobotId);
    sendDriverStation(ds, world, localRobotId);
    std::lock_guard lock(statusMutex_);
    refreshStatusLocked();
}

void MultiplayerRobotBridge::onTick(core::match::MatchWorld& world, RobotId localRobotId, const proto::DsState& ds,
                                    RobotHookPhase phase) {
    if (stopped_.load() || !inbox_) return;

    if (phase == RobotHookPhase::WorldReset) {
        onWorldReset(world, localRobotId, ds);
        return;
    }

    if (phase == RobotHookPhase::PreTick) {
        runtime::InboundEvent ev;
        // Event-driven 1:1 lock-step wait: if an ActuatorFrame is in flight, wait briefly on inbox_
        // so normal 1-4 ms WPILib loops complete in exact lock-step without waking on coarse sleeps.
        if (useEventWait_ && link_ && helloDone_ && window_.outstanding()) {
            const auto waitBudget = std::chrono::milliseconds{4};
            if (inbox_->waitPop(ev, waitBudget)) {
                handleEvent(ev, world, localRobotId, ds);
            }
        }
        for (int n = 0; n < 64 && inbox_->tryPop(ev); ++n) {
            handleEvent(ev, world, localRobotId, ds);
        }
        std::lock_guard lock(statusMutex_);
        refreshStatusLocked();
        return;
    }

    // PostTick: advance accumulated step budget for the robot's HAL clock so brief JVM/GC pauses
    // never leave WPILib's FPGA clock running permanently behind match time.
    const std::uint64_t fixedStepUs = static_cast<std::uint64_t>(std::max<sdk::SimTimeUs>(1000, world.clock().fixedStepUs()));
    if (link_ && helloDone_ && programStarted_) {
        pendingStepUs_ = std::min<std::uint64_t>(pendingStepUs_ + fixedStepUs, 20'000u);
    }

    const auto now = clock_.now();
    if (link_ && helloDone_ && window_.outstanding() && now >= tickDeadline_) {
        window_.onWatchdogExpired();
        logger_->warn("multiplayer", "local robot watchdog expired (" + std::to_string(watchdogMs_) +
                                         " ms); match continues while robot recovers");
    }

    if (link_ && helloDone_) {
        if (!hasLastDs_ || dsChangedSignificantly(lastDs_, ds) ||
            (now - lastDsSent_) >= std::chrono::milliseconds{20}) {
            sendDriverStation(ds, world, localRobotId);
        }

        if (programStarted_ && window_.canSend() && pendingStepUs_ > 0) {
            proto::SensorFrame frame;
            frame.sessionId = window_.sessionId();
            frame.runEpoch = window_.runEpoch();
            const bool firstOfEpoch = needFull_;
            if (world.buildSensorFrameFor(localRobotId, frame, needFull_)) {
                frame.stepUs = static_cast<std::uint32_t>(pendingStepUs_);
                needFull_ = false;
                if (window_.onSent(frame).ok()) {
                    pendingStepUs_ = 0;
                    if (firstOfEpoch) sendVisionSetup(world, localRobotId);
                    sendToRobot(frame, world, localRobotId);
                    tickDeadline_ = now + std::chrono::milliseconds{watchdogMs_};
                }
            }
        }
    }

    std::lock_guard lock(statusMutex_);
    refreshStatusLocked();
}

}  // namespace wpiemu::app::host
