#pragma once

// Actuator source abstraction for a RobotInstance inside MatchWorld.
// A robot may be driven by:
//  - a local WPILib robot process (DeviceHub fed by IPC lock-step),
//  - a remote emulator client's streamed motor slot voltages (NetworkSlotActuatorSource), or
//  - a simplified client's generic ManualBrain driven by joystick/keyboard inputs.

#include <cstdint>
#include <deque>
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
    bool connected = true;
};

struct RobotActuatorOutput {
    // When non-empty (size == drivetrain wheel count), drives the drivetrain directly;
    // otherwise the drivetrain reads its slots from DeviceHub as usual.
    std::vector<sdk::WheelCommand> wheelCommands;
    // Direct slot voltage overrides applied into DeviceHub before mechanism/drivetrain ticks.
    std::vector<std::pair<sdk::SlotAddress, double>> slotVoltages;
    bool neutral = false;  // true => zero all direct slot voltages and wheel outputs
};

class IActuatorSource {
    WPIEMU_INTERFACE(IActuatorSource)
public:
    virtual void produce(const RobotActuationContext& ctx, RobotActuatorOutput& out) = 0;
    virtual void reset() {}
};

// Buffers timestamped motor-slot voltage frames arriving over the network from a remote emulator client,
// with jitter handling, out-of-order rejection, and neutral fallback after hold timeout or disconnect.
class NetworkSlotActuatorSource final : public IActuatorSource {
public:
    struct Frame {
        std::uint32_t sequence = 0;
        sdk::SimTimeUs clientTimeUs = 0;
        std::vector<std::pair<sdk::SlotAddress, double>> slotVoltages;
    };

    explicit NetworkSlotActuatorSource(sdk::SimTimeUs holdTimeoutUs = 250'000)
        : holdTimeoutUs_(holdTimeoutUs) {}

    // Thread-safe: called by the network pump when a client actuator frame arrives.
    void pushFrame(Frame frame, sdk::SimTimeUs receiveSimTimeUs) {
        std::lock_guard lock(mutex_);
        if (hasAccepted_ && static_cast<std::int32_t>(frame.sequence - lastSequence_) <= 0) return;
        hasAccepted_ = true;
        lastSequence_ = frame.sequence;
        lastReceiveUs_ = receiveSimTimeUs;
        latest_ = std::move(frame.slotVoltages);
    }

    void produce(const RobotActuationContext& ctx, RobotActuatorOutput& out) override {
        out.wheelCommands.clear();
        out.slotVoltages.clear();
        if (!ctx.connected || !ctx.ds.enabled || ctx.ds.eStop) {
            out.neutral = true;
            return;
        }
        std::lock_guard lock(mutex_);
        if (!hasAccepted_ || (ctx.simTimeUs - lastReceiveUs_) > holdTimeoutUs_) {
            out.neutral = true;
            return;
        }
        out.neutral = false;
        out.slotVoltages = latest_;
    }

    void reset() override {
        std::lock_guard lock(mutex_);
        hasAccepted_ = false;
        lastSequence_ = 0;
        lastReceiveUs_ = 0;
        latest_.clear();
    }

private:
    sdk::SimTimeUs holdTimeoutUs_;
    std::mutex mutex_;
    bool hasAccepted_ = false;
    std::uint32_t lastSequence_ = 0;
    sdk::SimTimeUs lastReceiveUs_ = 0;
    std::vector<std::pair<sdk::SlotAddress, double>> latest_;
};

}  // namespace wpiemu::core::match
