#pragma once

// Actuator / state source abstraction for a RobotInstance inside MatchWorld.
// A robot may be driven by:
//  - a local WPILib robot process (DeviceHub fed by IPC lock-step),
//  - a local ManualBrain driven by keyboard/gamepad inputs (host manual or wpiemu_client), or
//  - OwnerStateSource (validated owner-authoritative state streamed from a remote playing peer).

#include <cstdint>
#include <mutex>
#include <utility>
#include <vector>

#include "wpiemu/sdk/config/robot_config.h"
#include "wpiemu/sdk/core/interface.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/devices/slot.h"
#include "wpiemu/sdk/ipc/driver_station.h"
#include "wpiemu/sdk/mechanisms/mechanism.h"
#include "wpiemu/sdk/physics/drivetrain.h"

namespace wpiemu::core::match {

struct RobotActuationContext {
    const sdk::RobotConfig& config;
    const sdk::proto::DsState& ds;
    sdk::Pose3 chassisPose;
    const sdk::IDrivetrain* drivetrain = nullptr;
    const sdk::IMechanismDirectory* mechanisms = nullptr;
    double dtSeconds = 0.005;
    sdk::SimTimeUs simTimeUs = 0;
    sdk::SimTimeUs netTimeUs = 0;
    bool connected = true;
};

struct ReplicatedMechanismAxis {
    std::string id;
    double position = 0.0;
    double velocity = 0.0;
    double voltageV = 0.0;
};

struct RobotActuatorOutput {
    // When non-empty (size == drivetrain wheel count), drives the drivetrain directly (ManualBrain).
    std::vector<sdk::WheelCommand> wheelCommands;
    // Direct slot voltage overrides applied into DeviceHub before mechanism/drivetrain ticks (ManualBrain).
    std::vector<std::pair<sdk::SlotAddress, double>> slotVoltages;
    // Owner-authoritative state streamed from a remote player (both EmulatorPlayer and SimplifiedPlayer).
    // The host tracks the proxy hull cleanly in Box3D and mirrors mechanisms/zones for authoritative rules.
    bool hasOwnerState = false;
    sdk::Pose3 ownerPose;
    sdk::Vec3 ownerLinearVelocity;
    sdk::Vec3 ownerAngularVelocity;
    sdk::SimTimeUs ownerActionNetTimeUs = 0;
    std::vector<float> wheelSteerRad;
    std::vector<float> wheelSpinRad;
    std::vector<ReplicatedMechanismAxis> mechanismStates;
    bool neutral = false;  // true => zero all direct slot voltages and wheel outputs
};

class IActuatorSource {
    WPIEMU_INTERFACE(IActuatorSource)
public:
    virtual void produce(const RobotActuationContext& ctx, RobotActuatorOutput& out) = 0;
    virtual void reset() {}
};

// Buffers validated owner-authoritative state frames arriving over UDP from a remote player
// (both wpiemu_app and wpiemu_client), rejecting stale pose epochs / out-of-order sequences
// and falling back to neutral after hold timeout, disconnect, or FMS disable.
class OwnerStateSource final : public IActuatorSource {
public:
    struct Frame {
        std::uint32_t sequence = 0;
        std::uint32_t poseEpoch = 1;
        sdk::SimTimeUs clientNetTimeUs = 0;
        sdk::Pose3 pose;
        sdk::Vec3 linearVelocity;
        sdk::Vec3 angularVelocity;
        std::vector<float> wheelSteerRad;
        std::vector<float> wheelSpinRad;
        std::vector<ReplicatedMechanismAxis> mechanismStates;
    };

    explicit OwnerStateSource(sdk::SimTimeUs holdTimeoutUs = 300'000) : holdTimeoutUs_(holdTimeoutUs) {}

    // Advances the active pose epoch (e.g. match start, lobby teleport) and discards older frames.
    void setPoseEpoch(std::uint32_t epoch) {
        std::lock_guard lock(mutex_);
        if (epoch > activePoseEpoch_) {
            activePoseEpoch_ = epoch;
            hasAccepted_ = false;
            lastSequence_ = 0;
            latest_ = Frame{};
        }
    }

    // Thread-safe: called when an OwnerRobotStateMsg arrives from the owning client.
    bool pushFrame(Frame frame, sdk::SimTimeUs receiveNetTimeUs) {
        std::lock_guard lock(mutex_);
        if (frame.poseEpoch < activePoseEpoch_) return false;
        if (hasAccepted_ && frame.poseEpoch == latest_.poseEpoch &&
            static_cast<std::int32_t>(frame.sequence - lastSequence_) <= 0) {
            return false;
        }
        hasAccepted_ = true;
        lastSequence_ = frame.sequence;
        lastReceiveNetUs_ = receiveNetTimeUs;
        latest_ = std::move(frame);
        return true;
    }

    std::uint32_t lastProcessedSequence() const {
        std::lock_guard lock(mutex_);
        return hasAccepted_ ? lastSequence_ : 0;
    }

    void produce(const RobotActuationContext& ctx, RobotActuatorOutput& out) override {
        out.wheelCommands.clear();
        out.slotVoltages.clear();
        out.hasOwnerState = false;
        out.wheelSteerRad.clear();
        out.wheelSpinRad.clear();
        out.mechanismStates.clear();
        if (!ctx.connected || !ctx.ds.enabled || ctx.ds.eStop) {
            out.neutral = true;
            return;
        }
        std::lock_guard lock(mutex_);
        if (!hasAccepted_ || (ctx.netTimeUs - lastReceiveNetUs_) > holdTimeoutUs_) {
            out.neutral = true;
            return;
        }
        out.neutral = false;
        out.hasOwnerState = true;
        out.ownerPose = latest_.pose;
        out.ownerLinearVelocity = latest_.linearVelocity;
        out.ownerAngularVelocity = latest_.angularVelocity;
        out.ownerActionNetTimeUs = latest_.clientNetTimeUs > 0 ? latest_.clientNetTimeUs : lastReceiveNetUs_;
        out.wheelSteerRad = latest_.wheelSteerRad;
        out.wheelSpinRad = latest_.wheelSpinRad;
        out.mechanismStates = latest_.mechanismStates;
    }

    void reset() override {
        std::lock_guard lock(mutex_);
        hasAccepted_ = false;
        lastSequence_ = 0;
        lastReceiveNetUs_ = 0;
        latest_ = Frame{};
    }

private:
    sdk::SimTimeUs holdTimeoutUs_;
    mutable std::mutex mutex_;
    std::uint32_t activePoseEpoch_ = 1;
    bool hasAccepted_ = false;
    std::uint32_t lastSequence_ = 0;
    sdk::SimTimeUs lastReceiveNetUs_ = 0;
    Frame latest_;
};

}  // namespace wpiemu::core::match
