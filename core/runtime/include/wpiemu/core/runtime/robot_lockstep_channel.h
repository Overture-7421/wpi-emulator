#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "wpiemu/core/runtime/device_hub.h"
#include "wpiemu/core/runtime/robot_link.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/core/logger.h"
#include "wpiemu/sdk/ipc/lockstep.h"
#include "wpiemu/sdk/ipc/messages.h"

namespace wpiemu::core::runtime {

struct LockstepChannelOptions {
    std::string logCategory = "runner";
    std::uint32_t preferredWatchdogMs = 0;
    sdk::proto::WatchdogPolicy watchdogPolicy = sdk::proto::WatchdogPolicy::ResumeRealtime;
    bool discoveryOnly = false;
    bool enableL3Hooks = false;
    int expectedWpilibYear = 0;
    bool allowWpilibYearMismatch = false;
    std::string expectedWpilibVersion;
    bool awaitProgramStart = false;
    std::string photonVersion;
    sdk::SimTimeUs fixedStepUs = sdk::kDefaultStepUs;
};

struct LockstepChannelCallbacks {
    // Called after Hello is accepted and sessionId/watchdogMs are set, before HelloAck is sent.
    // Callers that manage a SimulationSession reset it here before the first tick of the new session.
    std::function<void(const sdk::proto::Hello&)> onHelloAccepted{};
    // Called after HelloAck, VisionSetup, and initial LoopbackSet have been transmitted.
    std::function<void(const sdk::proto::Hello&)> onHandshakeComplete{};
    std::function<void()> onProgramStarted{};
    std::function<void(const sdk::proto::ActuatorFrame&)> onActuatorCompleted{};
    std::function<void(const sdk::proto::SimControlAck&)> onControlAck{};
    std::function<void()> onStalled{};
    std::function<void()> onRobotStopped{};
    std::function<void(const std::string&)> onDisconnected{};
};

// Pure, thread-free HALSim lock-step protocol state machine shared by solo SessionRunner and
// multiplayer MultiplayerRobotBridge. Owns Hello/HelloAck validation, LockstepWindow (1 outstanding
// tick), epoch/session stamping, VisionSetup, LoopbackSet diffing, lifecycle logs, and tick watchdog.
class RobotLockstepChannel {
public:
    RobotLockstepChannel(sdk::ILogger& logger, LockstepChannelOptions options = {},
                         LockstepChannelCallbacks callbacks = {});
    ~RobotLockstepChannel();

    RobotLockstepChannel(const RobotLockstepChannel&) = delete;
    RobotLockstepChannel& operator=(const RobotLockstepChannel&) = delete;

    // Processes one inbound IPC event (Connected / Disconnected / Message).
    void handleEvent(InboundEvent& ev, DeviceHub* hub, const std::optional<sdk::VisionSetup>& visionSetup);

    // Stamps sessionId/runEpoch, sends VisionSetup before the first frame of an epoch, validates
    // the 1-outstanding-tick window, transmits the SensorFrame, and arms the tick watchdog deadline.
    // Returns true if the frame was transmitted.
    bool sendSensorFrame(sdk::proto::SensorFrame& frame, const std::optional<sdk::VisionSetup>& visionSetup,
                         std::chrono::steady_clock::time_point now, DeviceHub* hub = nullptr);

    // Checks whether an outstanding tick exceeded the negotiated watchdog timeout.
    // Returns true on the transition into stalled state.
    bool checkTickWatchdog(std::chrono::steady_clock::time_point now);

    // Starts a fresh runEpoch on the current session and marks the next SensorFrame as full.
    std::uint64_t beginNewEpoch();

    // Outbound helpers (all stamp sessionId/runEpoch when applicable).
    void sendDriverStation(sdk::proto::DsState ds, DeviceHub* hub = nullptr);
    std::uint64_t sendControl(sdk::proto::SimCommand command, DeviceHub* hub = nullptr);
    void sendLoopbackIfChanged(DeviceHub* hub, bool force);
    void sendVisionSetup(const std::optional<sdk::VisionSetup>& visionSetup, DeviceHub* hub = nullptr);
    void sendRaw(const sdk::proto::Message& message, DeviceHub* hub = nullptr);

    void markStalled();
    void disconnect(const std::string& reason, DeviceHub* hub);
    void closeLink();

    // ---- observation (single-thread / owning thread) -------------------------------------
    bool hasLink() const { return link_ != nullptr; }
    bool connected() const { return link_ != nullptr && helloDone_; }
    bool programStarted() const { return programStarted_; }
    bool peerSupportsArmed() const { return peerSupportsArmed_; }
    bool canSendTick() const { return connected() && programStarted_ && window_.canSend(); }
    bool outstanding() const { return window_.outstanding(); }
    bool stalled() const { return window_.stalled(); }
    bool needFullFrame() const { return needFull_; }
    std::uint64_t sessionId() const { return window_.sessionId(); }
    std::uint64_t runEpoch() const { return window_.runEpoch(); }
    std::uint32_t watchdogMs() const { return watchdogMs_; }
    std::chrono::steady_clock::time_point tickDeadline() const { return tickDeadline_; }
    std::uint64_t droppedFrames() const { return dropped_; }
    std::uint64_t robotLoopCount() const { return robotLoops_; }
    const std::optional<sdk::proto::Hello>& robotHello() const { return hello_; }
    const std::string& refusal() const { return refusal_; }

private:
    void handleMessage(sdk::proto::Message& message, DeviceHub* hub,
                       const std::optional<sdk::VisionSetup>& visionSetup);
    void handleHello(const sdk::proto::Hello& hello, DeviceHub* hub,
                     const std::optional<sdk::VisionSetup>& visionSetup);
    void handleActuator(const sdk::proto::ActuatorFrame& frame, DeviceHub* hub);

    sdk::ILogger& logger_;
    LockstepChannelOptions options_;
    LockstepChannelCallbacks callbacks_;

    std::shared_ptr<IRobotLink> link_;
    std::uint64_t linkId_ = 0;
    bool helloDone_ = false;
    bool programStarted_ = false;
    bool peerSupportsArmed_ = false;
    bool firstActuator_ = true;
    bool needFull_ = true;

    std::uint64_t sessionCounter_ = 0;
    std::uint64_t epochCounter_ = 0;
    std::uint64_t commandCounter_ = 0;
    std::uint32_t watchdogMs_ = sdk::proto::kDefaultWatchdogTimeoutMs;
    sdk::proto::LockstepWindow window_;
    std::chrono::steady_clock::time_point tickDeadline_{};
    std::uint64_t sentLoopbackRevision_ = ~std::uint64_t{0};

    std::uint64_t dropped_ = 0;
    std::uint64_t robotLoops_ = 0;
    std::optional<sdk::proto::Hello> hello_;
    std::string refusal_;
};

}  // namespace wpiemu::core::runtime
