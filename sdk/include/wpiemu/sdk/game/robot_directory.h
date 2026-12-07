#pragma once

// Read-only view of every robot present in a simulated world (1 robot in single-robot sessions,
// up to 6 in a 3v3 match). Game plugins read this through SimContext::robots() so game rules
// work identically for single-robot and multi-robot worlds without depending on core.

#include <span>
#include <string>

#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/core/interface.h"
#include "wpiemu/sdk/core/math.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/ipc/driver_station.h"

namespace wpiemu::sdk {

struct RobotConfig;
class IMechanismDirectory;

struct RobotView {
    RobotId id;
    std::string displayName;
    proto::AllianceStation station = proto::AllianceStation::Red1;
    BodyId chassisBody;
    const RobotConfig* config = nullptr;
    IMechanismDirectory* mechanisms = nullptr;
    const proto::DsState* driverStation = nullptr;
    bool connected = true;
    bool isLocal = false;
    // Validated owner-reported kinematics & synchronized host network timestamp for remote robots
    // on an authoritative match host. Game plugins can use these for accurate shoot-on-the-move
    // spawning and lag-compensated pickup arbitration without knowing anything about networking.
    bool hasOwnerKinematics = false;
    Pose3 ownerPose{};
    Vec3 ownerLinearVelocity{};
    SimTimeUs actionNetTimeUs = 0;

    Alliance alliance() const { return proto::allianceOf(station); }
};

class IRobotDirectory {
    WPIEMU_INTERFACE(IRobotDirectory)
public:
    virtual std::span<const RobotView> robots() const = 0;

    virtual const RobotView* find(RobotId id) const {
        for (const RobotView& r : robots())
            if (r.id == id) return &r;
        return nullptr;
    }

    // The primary (local) robot, or the first robot if none is flagged local, or nullptr if empty.
    virtual const RobotView* primary() const {
        const auto all = robots();
        for (const RobotView& r : all)
            if (r.isLocal) return &r;
        return all.empty() ? nullptr : &all.front();
    }
};

// Convenience directory exposing a single robot (used by single-robot sessions and tests).
class SingleRobotDirectory final : public IRobotDirectory {
public:
    SingleRobotDirectory() = default;
    explicit SingleRobotDirectory(RobotView view) : view_(std::move(view)), populated_(true) {}

    void set(RobotView view) {
        view_ = std::move(view);
        populated_ = true;
    }
    void clear() { populated_ = false; }

    std::span<const RobotView> robots() const override {
        return populated_ ? std::span<const RobotView>(&view_, 1) : std::span<const RobotView>{};
    }

private:
    RobotView view_;
    bool populated_ = false;
};

}  // namespace wpiemu::sdk
