#pragma once

// Header-only fake IRobotDirectory for unit tests.

#include <algorithm>
#include <span>
#include <utility>
#include <vector>

#include "wpiemu/sdk/game/robot_directory.h"

namespace wpiemu::sdk::testing {

class FakeRobotDirectory final : public IRobotDirectory {
public:
    void add(RobotView view) { robots_.push_back(std::move(view)); }

    bool remove(RobotId id) {
        const auto it = std::find_if(robots_.begin(), robots_.end(), [&](const RobotView& r) { return r.id == id; });
        if (it == robots_.end()) return false;
        robots_.erase(it);
        return true;
    }

    void clear() { robots_.clear(); }

    std::span<const RobotView> robots() const override { return robots_; }

private:
    std::vector<RobotView> robots_;
};

}  // namespace wpiemu::sdk::testing
