#pragma once

// Timed external chassis disturbance evaluation for the headless match runner.

#include <span>

#include "host/match_runner_scenario.h"
#include "wpiemu/sdk/core/math.h"

namespace wpiemu::app::host {

// Net world-frame external force (N) and torque (N*m) applied to the chassis COM.
struct ChassisWrench {
    sdk::Vec3 forceWorldN{};
    sdk::Vec3 torqueWorldNm{};

    constexpr bool operator==(const ChassisWrench&) const = default;
};

// Sums all disturbances active at `simRelS` (startS <= simRelS < startS + durationS).
// Robot-relative disturbances are rotated into the world frame using `chassisRotation`.
ChassisWrench evaluateDisturbances(std::span<const ChassisDisturbance> disturbances, double simRelS,
                                   const sdk::Quat& chassisRotation);

}  // namespace wpiemu::app::host
