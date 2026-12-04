#include "wpiemu/core/runtime/robot_lockstep_channel.h"

#include <utility>

#include "wpiemu/sdk/ipc/lifecycle.h"

namespace wpiemu::core::runtime {

using namespace wpiemu::sdk;

RobotLockstepChannel::RobotLockstepChannel(ILogger& logger, LockstepChannelOptions options,
                                           LockstepChannelCallbacks callbacks)
    : logger_(logger), options_(std::move(options)), callbacks_(std::move(callbacks)) {}

RobotLockstepChannel::~RobotLockstepChannel() { closeLink(); }

void RobotLockstepChannel::closeLink() {
    if (link_) link_->close();
    link_.reset();
    linkId_ = 0;
}

void RobotLockstepChannel::sendRaw(const proto::Message& message, DeviceHub* hub) {
    if (!link_) return;
    if (Status s = link_->send(message); !s) disconnect("send failed: " + s.error().message, hub);
}

void RobotLockstepChannel::sendDriverStation(proto::DsState ds, DeviceHub* hub) {
    if (!connected()) return;
    ds.sessionId = window_.sessionId();
    ds.runEpoch = window_.runEpoch();
    sendRaw(ds, hub);
}

std::uint64_t RobotLockstepChannel::sendControl(proto::SimCommand command, DeviceHub* hub) {
    if (!connected()) return 0;
    proto::SimControl msg;
    msg.command = command;
    msg.commandId = ++commandCounter_;
    msg.sessionId = window_.sessionId();
    msg.runEpoch = window_.runEpoch();
    sendRaw(msg, hub);
    return msg.commandId;
}

void RobotLockstepChannel::sendVisionSetup(const std::optional<VisionSetup>& visionSetup, DeviceHub* hub) {
    if (!connected() || !visionSetup) return;
    VisionSetup setup = *visionSetup;
    setup.photonVersion = options_.photonVersion;
    sendRaw(setup, hub);
}

void RobotLockstepChannel::sendLoopbackIfChanged(DeviceHub* hub, bool force) {
    if (!connected() || hub == nullptr) return;
    const std::uint64_t rev = hub->mappingRevision();
    if (!force && rev == sentLoopbackRevision_) return;
    sentLoopbackRevision_ = rev;
    sendRaw(hub->loopbackSet(), hub);
}

std::uint64_t RobotLockstepChannel::beginNewEpoch() {
    const std::uint64_t nextEpoch = ++epochCounter_;
    window_.begin(window_.sessionId(), nextEpoch);
    needFull_ = true;
    return nextEpoch;
}

void RobotLockstepChannel::markStalled() { window_.onWatchdogExpired(); }

bool RobotLockstepChannel::sendSensorFrame(proto::SensorFrame& frame, const std::optional<VisionSetup>& visionSetup,
                                           std::chrono::steady_clock::time_point now, DeviceHub* hub) {
    if (!connected()) return false;
    frame.sessionId = window_.sessionId();
    frame.runEpoch = window_.runEpoch();
    const bool firstOfEpoch = needFull_;
    needFull_ = false;

    if (Status s = window_.onSent(frame); !s) {
        logger_.error(options_.logCategory, "lock-step violation: " + s.error().message);
        return false;
    }
    if (firstOfEpoch) {
        sendVisionSetup(visionSetup, hub);
        if (!link_) return false;
    }
    if (Status s = link_->send(frame); !s) {
        disconnect("send failed: " + s.error().message, hub);
        return false;
    }
    tickDeadline_ = now + std::chrono::milliseconds(watchdogMs_);
    return true;
}

bool RobotLockstepChannel::checkTickWatchdog(std::chrono::steady_clock::time_point now) {
    if (window_.outstanding() && now >= tickDeadline_) {
        window_.onWatchdogExpired();
        logger_.error(options_.logCategory, "robot stalled: no ActuatorFrame within " + std::to_string(watchdogMs_) +
                                                " ms; lock-step suspended");
        if (callbacks_.onStalled) callbacks_.onStalled();
        return true;
    }
    return false;
}

void RobotLockstepChannel::disconnect(const std::string& reason, DeviceHub* hub) {
    if (!link_) return;
    logger_.warn(options_.logCategory, "robot disconnected: " + reason);
    closeLink();
    helloDone_ = false;
    programStarted_ = false;
    sentLoopbackRevision_ = ~std::uint64_t{0};
    window_.begin(window_.sessionId(), window_.runEpoch());
    if (hub != nullptr) hub->clearDevices();
    if (callbacks_.onDisconnected) callbacks_.onDisconnected(reason);
}

void RobotLockstepChannel::handleEvent(InboundEvent& ev, DeviceHub* hub,
                                       const std::optional<VisionSetup>& visionSetup) {
    switch (ev.kind) {
        case InboundEvent::Kind::Connected:
            if (link_) {
                logger_.info(options_.logCategory, "a new robot connection replaces the previous one");
                disconnect("replaced by a new connection", hub);
            }
            link_ = std::move(ev.link);
            linkId_ = ev.linkId;
            helloDone_ = false;
            peerSupportsArmed_ = false;
            break;
        case InboundEvent::Kind::Disconnected:
            if (ev.linkId == linkId_ && link_) disconnect(ev.detail, hub);
            break;
        case InboundEvent::Kind::Message:
            if (ev.linkId != linkId_ || !link_) {
                ++dropped_;  // late message of a replaced / closed link
                break;
            }
            handleMessage(ev.message, hub, visionSetup);
            break;
    }
}

void RobotLockstepChannel::handleMessage(proto::Message& message, DeviceHub* hub,
                                         const std::optional<VisionSetup>& visionSetup) {
    if (const auto* hello = std::get_if<proto::Hello>(&message)) {
        handleHello(*hello, hub, visionSetup);
        return;
    }
    if (!helloDone_) {
        logger_.warn(options_.logCategory, "message before Hello ignored");
        ++dropped_;
        return;
    }
    if (const auto* announce = std::get_if<proto::DeviceAnnounce>(&message)) {
        if (hub != nullptr) hub->onAnnounce(*announce);
        sendLoopbackIfChanged(hub, false);
    } else if (const auto* actuator = std::get_if<proto::ActuatorFrame>(&message)) {
        handleActuator(*actuator, hub);
    } else if (const auto* ack = std::get_if<proto::SimControlAck>(&message)) {
        if (callbacks_.onControlAck) callbacks_.onControlAck(*ack);
    } else if (const auto* log = std::get_if<proto::Log>(&message)) {
        if (proto::isLifecycleLog(*log, proto::kLifecycleProgramStarted)) {
            if (!programStarted_) {
                programStarted_ = true;
                logger_.info(options_.logCategory, "robot program started");
                if (callbacks_.onProgramStarted) callbacks_.onProgramStarted();
            }
            return;
        }
        logger_.log(log->level, "robot." + log->source, log->message);
    } else if (const auto* bye = std::get_if<proto::Goodbye>(&message)) {
        disconnect("robot said goodbye: " + bye->reason, hub);
    } else {
        logger_.warn(options_.logCategory, "unexpected message type from the robot ignored");
        ++dropped_;
    }
}

void RobotLockstepChannel::handleHello(const proto::Hello& hello, DeviceHub* hub,
                                       const std::optional<VisionSetup>& visionSetup) {
    if (helloDone_) {
        logger_.warn(options_.logCategory, "duplicate Hello ignored");
        return;
    }
    proto::HelloAck ack;
    const bool protocolMismatch = hello.protocolVersion < proto::kMinCompatibleProtocolVersion;
    const bool armedUnsupported = options_.discoveryOnly && !hello.supportsArmed;
    const bool seasonMismatch = options_.expectedWpilibYear > 0 && hello.wpilibYear > 0 &&
                                hello.wpilibYear != options_.expectedWpilibYear;
    if (protocolMismatch || armedUnsupported || (seasonMismatch && !options_.allowWpilibYearMismatch)) {
        ack.accepted = false;
        if (protocolMismatch) {
            ack.reason = "protocol version " + std::to_string(hello.protocolVersion) + " is too old";
        } else if (armedUnsupported) {
            ack.reason = "Armed operation requires the extension's explicit supportsArmed capability";
        } else {
            ack.reason = "WPILib year " + std::to_string(hello.wpilibYear) + " does not match project year " +
                         std::to_string(options_.expectedWpilibYear);
        }
        refusal_ = ack.reason;
        sendRaw(ack, hub);
        logger_.error(options_.logCategory, "robot refused: " + ack.reason);
        closeLink();
        return;
    }
    if (seasonMismatch)
        logger_.warn(options_.logCategory, "explicit HALSim extension WPILib year " + std::to_string(hello.wpilibYear) +
                                               " differs from project year " +
                                               std::to_string(options_.expectedWpilibYear));
    if (!seasonMismatch && !options_.expectedWpilibVersion.empty() && !hello.wpilibVersion.empty() &&
        hello.wpilibVersion != options_.expectedWpilibVersion)
        logger_.warn(options_.logCategory,
                     "the robot project uses WPILib " + options_.expectedWpilibVersion +
                         " but the HALSim extension was built for " + hello.wpilibVersion +
                         "; continuing on a best-effort basis (a HAL change between releases can break the run)");

    hello_ = hello;
    refusal_.clear();
    programStarted_ = !options_.awaitProgramStart;
    peerSupportsArmed_ = hello.supportsArmed;
    if (hub != nullptr) hub->clearDevices();
    watchdogMs_ = proto::negotiateWatchdogTimeoutMs(hello.proposedWatchdogMs, options_.preferredWatchdogMs);
    const std::uint64_t newSession = ++sessionCounter_;
    const std::uint64_t newEpoch = ++epochCounter_;
    window_.begin(newSession, newEpoch);
    needFull_ = true;
    firstActuator_ = true;
    sentLoopbackRevision_ = ~std::uint64_t{0};

    if (callbacks_.onHelloAccepted) callbacks_.onHelloAccepted(hello);

    ack.accepted = true;
    ack.clockMode = proto::ClockMode::Lockstep;
    ack.stepUs = static_cast<std::uint32_t>(options_.fixedStepUs);
    ack.sessionId = window_.sessionId();
    ack.discoveryOnly = options_.discoveryOnly;
    ack.enableL3Hooks = options_.enableL3Hooks;
    ack.runEpoch = window_.runEpoch();
    ack.watchdogTimeoutMs = watchdogMs_;
    ack.watchdogPolicy = options_.watchdogPolicy;
    sendRaw(ack, hub);
    helloDone_ = true;

    sendVisionSetup(visionSetup, hub);
    logger_.info(options_.logCategory, "robot connected: pid " + std::to_string(hello.pid) + ", " + hello.programName +
                                           ", WPILib " + hello.wpilibVersion + ", session " +
                                           std::to_string(window_.sessionId()) + ", epoch " +
                                           std::to_string(window_.runEpoch()));
    sendLoopbackIfChanged(hub, true);
    if (callbacks_.onHandshakeComplete) callbacks_.onHandshakeComplete(hello);
}

void RobotLockstepChannel::handleActuator(const proto::ActuatorFrame& frame, DeviceHub* hub) {
    if (window_.stalled()) {  // late answer after watchdog fired: stay suspended until Reset/reconnect
        ++dropped_;
        return;
    }
    switch (window_.onAck(frame)) {
        case proto::AckVerdict::Completed:
            robotLoops_ = frame.robotLoopCount;
            if (hub != nullptr) {
                hub->onActuatorFrame(frame);
                if (firstActuator_) {
                    firstActuator_ = false;
                    hub->markDiscoveryComplete();
                }
            }
            sendLoopbackIfChanged(hub, false);
            if (callbacks_.onActuatorCompleted) callbacks_.onActuatorCompleted(frame);
            break;
        case proto::AckVerdict::Dropped: ++dropped_; break;
        case proto::AckVerdict::Stalled:
            logger_.error(options_.logCategory, "the robot reported a stall; lock-step suspended");
            if (callbacks_.onStalled) callbacks_.onStalled();
            break;
        case proto::AckVerdict::Stopped:
            logger_.info(options_.logCategory, "the robot left lock-step (Stopped)");
            if (callbacks_.onRobotStopped) callbacks_.onRobotStopped();
            else disconnect("robot left lock-step", hub);
            break;
        case proto::AckVerdict::ProtocolError:
            logger_.error(options_.logCategory, "protocol error from the robot; closing the connection");
            disconnect("protocol error", hub);
            break;
    }
}

}  // namespace wpiemu::core::runtime
