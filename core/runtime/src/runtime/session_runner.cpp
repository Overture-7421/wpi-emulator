#include "wpiemu/core/runtime/session_runner.h"

#include <algorithm>

namespace wpiemu::core::runtime {

using namespace wpiemu::sdk;
using Clock = std::chrono::steady_clock;

namespace {

LockstepChannelOptions makeChannelOptions(const RunnerOptions& opts, SimTimeUs stepUs) {
    LockstepChannelOptions co;
    co.logCategory = "runner";
    co.preferredWatchdogMs = opts.preferredWatchdogMs;
    co.watchdogPolicy = opts.watchdogPolicy;
    co.discoveryOnly = opts.discoveryOnly;
    co.enableL3Hooks = opts.enableL3Hooks;
    co.expectedWpilibYear = opts.expectedWpilibYear;
    co.allowWpilibYearMismatch = opts.allowWpilibYearMismatch;
    co.expectedWpilibVersion = opts.expectedWpilibVersion;
    co.awaitProgramStart = opts.awaitProgramStart;
    co.photonVersion = opts.photonVersion;
    co.fixedStepUs = stepUs;
    return co;
}

}  // namespace

SessionRunner::SessionRunner(SimulationSession& session, MessageInbox& inbox, ISnapshotSink& sink, ILogger& logger,
                             RunnerOptions options, const IWallClock* clock)
    : session_(session),
      inbox_(inbox),
      sink_(sink),
      logger_(logger),
      options_(options),
      clock_(clock != nullptr ? *clock : defaultClock_),
      channel_(
          logger_, makeChannelOptions(options, session.clock().fixedStepUs()),
          LockstepChannelCallbacks{
              .onHelloAccepted =
                  [this](const proto::Hello&) {
                      resetForNewEpoch(false);
                      armed_ = options_.discoveryOnly;
                      awaitingBeginAck_ = false;
                  },
              .onHandshakeComplete =
                  [this](const proto::Hello&) {
                      sendDriverStation();
                      if (paused_) sendPauseState();
                      snapshotDirty_ = true;
                  },
              .onProgramStarted =
                  [this]() {
                      nextTickAt_ = clock_.now();
                      snapshotDirty_ = true;
                  },
              .onActuatorCompleted = [this](const proto::ActuatorFrame&) { snapshotDirty_ = true; },
              .onControlAck =
                  [this](const proto::SimControlAck& ack) {
                      if (ack.commandId == resetCommandId_ && awaitingResetAck_) {
                          awaitingResetAck_ = false;
                          if (awaitingBeginAck_) {
                              awaitingBeginAck_ = false;
                              if (ack.result != proto::ControlResult::Applied) {
                                  armed_ = true;
                                  logger_.warn("runner", "the robot refused to start lock-step: " + ack.detail);
                              }
                          } else if (ack.result != proto::ControlResult::Applied) {
                              logger_.warn("runner", "Reset was not applied by the robot: " + ack.detail);
                          }
                      } else if (ack.commandId == stopCommandId_ && stopping_) {
                          finish();
                      } else if (ack.commandId == pauseCommandId_ && ack.result != proto::ControlResult::Applied) {
                          logger_.warn("runner", "the robot did not apply Pause/Resume: " + ack.detail);
                      }
                  },
              .onStalled = [this]() { snapshotDirty_ = true; },
              .onRobotStopped = [this]() { finish(); },
              .onDisconnected =
                  [this](const std::string&) {
                      awaitingResetAck_ = false;
                      stopping_ = false;
                      snapshotDirty_ = true;
                  },
          }),
      paused_(options.startPaused),
      timeScale_(std::max(0.0, options.timeScale)),
      requestedDs_(session.driverStation()) {
    nextTickAt_ = clock_.now();
    publishSnapshot(clock_.now(), true);
}

SessionRunner::~SessionRunner() {
    stop();
    channel_.closeLink();
}

// ---- thread-safe controller side ----------------------------------------------------------------------------

void SessionRunner::enqueue(Command command) {
    {
        std::lock_guard lock(commandMutex_);
        commands_.push_back(std::move(command));
    }
    inbox_.wake();
}

void SessionRunner::setDriverStation(const proto::DsState& ds) { enqueue(SetDs{ds}); }
void SessionRunner::control(const proto::SimControl& command) { enqueue(Control{command}); }
void SessionRunner::bindSlot(const SlotAddress& slot, const DeviceKey& device) { enqueue(Bind{slot, device}); }
void SessionRunner::unbindSlot(const SlotAddress& slot) { enqueue(Unbind{slot}); }
void SessionRunner::setStartPlacement(const std::optional<RobotStartPose>& pose) { enqueue(SetStart{pose}); }
void SessionRunner::setExternalWrench(const Vec3& forceWorldN, const Vec3& torqueWorldNm) {
    enqueue(SetWrench{forceWorldN, torqueWorldNm});
}

std::optional<proto::Hello> SessionRunner::robotHello() const {
    std::lock_guard lock(helloMutex_);
    return hello_;
}

std::string SessionRunner::refusal() const {
    std::lock_guard lock(helloMutex_);
    return refusal_;
}

void SessionRunner::syncObservationFromChannel() {
    programStarted_.store(channel_.programStarted());
    robotLoops_.store(channel_.robotLoopCount());
    dropped_.store(channel_.droppedFrames());
    epoch_.store(channel_.runEpoch());
    std::lock_guard lock(helloMutex_);
    hello_ = channel_.robotHello();
    refusal_ = channel_.refusal();
}

// ---- thread -------------------------------------------------------------------------------------------------

void SessionRunner::start() {
    if (thread_.joinable()) return;
    thread_.resetStop();
    thread_.start([this](const StopToken& stop) {
        while (!stop.stopRequested() && !finished_) poll(std::chrono::milliseconds(10));
    });
}

void SessionRunner::stop() {
    thread_.requestStop();
    inbox_.wake();
    thread_.join();
}

// ---- the iteration ------------------------------------------------------------------------------------------

void SessionRunner::poll(std::chrono::milliseconds maxWait) {
    std::vector<Command> batch;
    {
        std::lock_guard lock(commandMutex_);
        batch.swap(commands_);
    }
    applyCommands(batch);

    if (!finished_) {
        InboundEvent ev;
        if (inbox_.waitPop(ev, waitHint(maxWait, clock_.now()))) {
            handle(ev);
            while (inbox_.tryPop(ev)) handle(ev);
        }
        checkWatchdog();
        const auto now = clock_.now();
        if (shouldTick(now)) doTick(now);
    }
    syncObservationFromChannel();
    refreshState();
    publishSnapshot(clock_.now(), false);
}

std::chrono::milliseconds SessionRunner::waitHint(std::chrono::milliseconds maxWait, Clock::time_point now) const {
    using ms = std::chrono::milliseconds;
    auto until = [&](Clock::time_point t) {
        if (t <= now) return ms(0);
        return std::min(maxWait, std::chrono::duration_cast<ms>(t - now) + ms(1));
    };
    if (shouldTick(now)) return ms(0);
    if (channel_.connected() && !finished_) {
        if (channel_.outstanding()) return until(channel_.tickDeadline());
        if (awaitingResetAck_ || stopping_) return until(ackDeadline_);
        if (!paused_ && !channel_.stalled() && !armed_ && channel_.programStarted() && timeScale_ > 0.0)
            return until(nextTickAt_);
    }
    return maxWait;
}

bool SessionRunner::shouldTick(Clock::time_point now) const {
    if (finished_ || stopping_ || armed_ || awaitingResetAck_) return false;
    if (!channel_.canSendTick()) return false;
    if (paused_) return stepCredits_ > 0;
    return timeScale_ <= 0.0 || now >= nextTickAt_;
}

void SessionRunner::doTick(Clock::time_point now) {
    proto::SensorFrame frame;
    session_.tick(frame, channel_.needFullFrame());

    if (!channel_.sendSensorFrame(frame, session_.vision().setup(), now, &session_.hub())) return;
    ++ticksSent_;

    if (paused_) {
        --stepCredits_;
    } else if (timeScale_ > 0.0) {
        const auto interval = std::chrono::microseconds(
            static_cast<std::int64_t>(static_cast<double>(session_.clock().fixedStepUs()) / timeScale_));
        nextTickAt_ += interval;
        if (now - nextTickAt_ > std::chrono::milliseconds(100))
            nextTickAt_ = now + interval;  // fell behind: resync, no catch-up burst
    }

    if (const bool powerOff = session_.battery().powerDisabled(); powerOff != brownoutSent_) {
        brownoutSent_ = powerOff;
        if (session_.battery().breakerTripped()) logger_.warn("runner", "main breaker tripped: robot disabled");
        else logger_.warn("runner", powerOff ? "brownout: robot disabled" : "brownout cleared");
        sendDriverStation();
    } else if (session_.gameSpecificMessage() != gameMessageSent_) {
        sendDriverStation();  // the game plugin latched (or cleared) its FMS game data during this tick
    }
    if (++ticksSinceSnapshot_ >= std::max<std::uint32_t>(1, options_.snapshotEveryTicks)) {
        ticksSinceSnapshot_ = 0;
        snapshotDirty_ = true;
    }
}

void SessionRunner::checkWatchdog() {
    const auto now = clock_.now();
    (void)channel_.checkTickWatchdog(now);
    if (awaitingResetAck_ && now >= ackDeadline_) {
        awaitingResetAck_ = false;
        const bool wasBegin = awaitingBeginAck_;
        if (wasBegin) {
            awaitingBeginAck_ = false;
            armed_ = true;
        }
        channel_.markStalled();
        logger_.error("runner", std::string("robot did not acknowledge ") + (wasBegin ? "BeginLockstep" : "Reset") +
                                    " within " + std::to_string(channel_.watchdogMs()) + " ms");
        snapshotDirty_ = true;
    }
    if (stopping_ && now >= ackDeadline_) {
        logger_.warn("runner", "robot did not acknowledge Stop; closing the link");
        finish();
    }
}

// ---- commands -------------------------------------------------------------------------------------------------

void SessionRunner::applyCommands(std::vector<Command>& batch) {
    for (Command& c : batch) {
        if (auto* ds = std::get_if<SetDs>(&c)) {
            requestedDs_ = ds->ds;
            sendDriverStation();
        } else if (auto* ctl = std::get_if<Control>(&c)) {
            applyControl(ctl->command);
        } else if (auto* bind = std::get_if<Bind>(&c)) {
            if (Status s = session_.bindSlot(bind->slot, bind->device); !s)
                logger_.warn("runner", "bind " + bind->slot.toString() + " failed: " + s.error().message);
            channel_.sendLoopbackIfChanged(&session_.hub(), false);
        } else if (auto* start = std::get_if<SetStart>(&c)) {
            session_.setStartPlacement(start->pose);
        } else if (auto* wrench = std::get_if<SetWrench>(&c)) {
            session_.setExternalWrench(wrench->forceWorldN, wrench->torqueWorldNm);
        } else if (auto* unbind = std::get_if<Unbind>(&c)) {
            session_.hub().unbind(unbind->slot);
            channel_.sendLoopbackIfChanged(&session_.hub(), false);
        }
        snapshotDirty_ = true;
    }
}

void SessionRunner::applyControl(const proto::SimControl& c) {
    switch (c.command) {
        case proto::SimCommand::Pause:
            paused_ = true;
            sendPauseState();
            break;
        case proto::SimCommand::Resume:
            paused_ = false;
            nextTickAt_ = clock_.now();
            sendPauseState();
            break;
        case proto::SimCommand::Step:
            if (paused_)
                stepCredits_ = std::min(options_.maxStepCredits, stepCredits_ + std::max<std::uint32_t>(1, c.stepCount));
            else
                logger_.debug("runner", "Step ignored: the simulation is running");
            break;
        case proto::SimCommand::SetTimeScale:
            timeScale_ = std::max(0.0, c.timeScale);
            nextTickAt_ = clock_.now();
            break;
        case proto::SimCommand::Reset: {
            resetForNewEpoch(true);
            if (channel_.connected()) {
                resetCommandId_ = channel_.sendControl(proto::SimCommand::Reset, &session_.hub());
                awaitingResetAck_ = true;
                ackDeadline_ = clock_.now() + std::chrono::milliseconds(channel_.watchdogMs());
                sendDriverStation();
            }
            break;
        }
        case proto::SimCommand::BeginLockstep: {
            if (!channel_.peerSupportsArmed()) {
                logger_.warn("runner", "BeginLockstep unsupported: peer did not advertise Armed capability");
                break;
            }
            if (!channel_.connected() || !armed_ || !channel_.programStarted() || awaitingBeginAck_) {
                logger_.warn("runner", "BeginLockstep ignored: not armed with a started robot program");
                break;
            }
            resetForNewEpoch(true);
            resetCommandId_ = channel_.sendControl(proto::SimCommand::BeginLockstep, &session_.hub());
            awaitingResetAck_ = true;
            awaitingBeginAck_ = true;
            ackDeadline_ = clock_.now() + std::chrono::milliseconds(channel_.watchdogMs());
            armed_ = false;  // ticks start once the ack arrives (shouldTick waits for awaitingResetAck_)
            sendDriverStation();
            break;
        }
        case proto::SimCommand::EndLockstep: {
            if (!channel_.peerSupportsArmed()) {
                logger_.warn("runner", "EndLockstep unsupported: peer did not advertise Armed capability");
                break;
            }
            if (!channel_.connected() || armed_) {
                logger_.warn("runner", "EndLockstep ignored: not in lock-step");
                break;
            }
            resetForNewEpoch(true);
            awaitingResetAck_ = false;
            awaitingBeginAck_ = false;
            armed_ = true;
            paused_ = false;
            (void)channel_.sendControl(proto::SimCommand::EndLockstep, &session_.hub());
            sendDriverStation();
            break;
        }
        case proto::SimCommand::Stop: {
            if (channel_.connected() && !stopping_) {
                stopCommandId_ = channel_.sendControl(proto::SimCommand::Stop, &session_.hub());
                stopping_ = true;
                ackDeadline_ = clock_.now() + std::chrono::milliseconds(channel_.watchdogMs());
            } else if (!stopping_) {
                finish();
            }
            break;
        }
    }
}

void SessionRunner::resetForNewEpoch(bool advanceChannelEpoch) {
    if (advanceChannelEpoch) (void)channel_.beginNewEpoch();
    epoch_ = channel_.runEpoch();
    session_.reset();
    stepCredits_ = 0;
    nextTickAt_ = clock_.now();
    ticksSinceSnapshot_ = 0;
    brownoutSent_ = false;
    snapshotDirty_ = true;
}

// ---- inbound ----------------------------------------------------------------------------------------------------

void SessionRunner::handle(InboundEvent& ev) {
    if (ev.kind == InboundEvent::Kind::Connected || ev.kind == InboundEvent::Kind::Message) snapshotDirty_ = true;
    channel_.handleEvent(ev, &session_.hub(), session_.vision().setup());
}

void SessionRunner::finish() {
    channel_.closeLink();
    stopping_ = false;
    finished_ = true;
    snapshotDirty_ = true;
    syncObservationFromChannel();
    refreshState();
    publishSnapshot(clock_.now(), true);
}

// ---- outbound ---------------------------------------------------------------------------------------------------

proto::DsState SessionRunner::effectiveDs() const {
    proto::DsState ds = requestedDs_;
    if (session_.battery().powerDisabled()) ds.enabled = false;
    if (auto message = session_.gameSpecificMessage()) ds.gameSpecificMessage = std::move(*message);
    ds.sessionId = channel_.sessionId();
    ds.runEpoch = channel_.runEpoch();
    return ds;
}

void SessionRunner::sendDriverStation() {
    const proto::DsState ds = effectiveDs();
    gameMessageSent_ = session_.gameSpecificMessage();
    session_.setDriverStation(ds);
    channel_.sendDriverStation(ds, &session_.hub());
}

void SessionRunner::sendPauseState() {
    if (!channel_.connected()) return;
    pauseCommandId_ = channel_.sendControl(paused_ ? proto::SimCommand::Pause : proto::SimCommand::Resume,
                                           &session_.hub());
}

// ---- state / snapshot -------------------------------------------------------------------------------------------

void SessionRunner::refreshState() {
    RunnerState s = RunnerState::Running;
    if (finished_) s = RunnerState::Stopped;
    else if (!channel_.connected()) s = RunnerState::WaitingForRobot;
    else if (channel_.stalled()) s = RunnerState::RobotStalled;
    else if (paused_) s = RunnerState::Paused;
    if (state_.exchange(s) != s) snapshotDirty_ = true;
}

void SessionRunner::publishSnapshot(Clock::time_point now, bool force) {
    if (!force && (!snapshotDirty_ || now - lastPublish_ < options_.snapshotMinInterval)) return;
    std::vector<HubWarning> extra;
    if (channel_.stalled() && channel_.hasLink())
        extra.push_back({Severity::Error, DeviceId{}, "robot_stalled", "the robot stopped answering; Reset or restart it"});
    sink_.publish(session_.buildSnapshot(paused_, channel_.connected(), extra));
    snapshotDirty_ = false;
    lastPublish_ = now;
}

}  // namespace wpiemu::core::runtime
