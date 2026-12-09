#include "wpiemu/core/runtime/sim_clock.h"

#include <algorithm>
#include <cmath>

namespace wpiemu::core::runtime {

double BatteryModel::update(double totalCurrentA, double dtSeconds) {
    if (breakerTripped_) {
        currentA_ = 0.0;
        voltageV_ = 0.0;
        return 0.0;
    }

    currentA_ = std::max(0.0, totalCurrentA);
    if (config_.mainBreakerEnabled && dtSeconds > 0.0) {
        const double rating = std::max(config_.mainBreakerRatingA, 1.0);
        const double ratio = currentA_ / rating;
        if (ratio > kBreakerHoldRatio) {
            const double excess = ratio - 1.0;
            const double tripTimeS = std::max(kBreakerMinTripS, kBreakerTripConstantS / (excess * excess));
            breakerHeat_ += dtSeconds / tripTimeS;
            if (breakerHeat_ >= 1.0) {
                breakerHeat_ = 1.0;
                breakerTripped_ = true;
                currentA_ = 0.0;
                voltageV_ = 0.0;
                return 0.0;
            }
        } else if (breakerHeat_ > 0.0) {
            const double loadFrac = std::clamp(ratio / kBreakerHoldRatio, 0.0, 1.0);
            const double coolRate = (1.0 - 0.5 * loadFrac * loadFrac) / kBreakerCoolTauS;
            breakerHeat_ *= std::exp(-dtSeconds * coolRate);
            if (breakerHeat_ < 1e-9) breakerHeat_ = 0.0;
        }
    }

    voltageV_ = std::clamp(config_.nominalVoltageV - currentA_ * config_.internalResistanceOhm, 0.0, config_.nominalVoltageV);
    if (!brownedOut_ && voltageV_ < config_.brownoutVoltageV) {
        brownedOut_ = true;
        ++brownoutCount_;
    } else if (brownedOut_ && voltageV_ >= config_.brownoutVoltageV + kRecoveryMarginV) {
        brownedOut_ = false;
    }
    return voltageV_;
}

void BatteryModel::reset() {
    voltageV_ = config_.nominalVoltageV;
    currentA_ = 0.0;
    brownedOut_ = false;
    breakerHeat_ = 0.0;
    breakerTripped_ = false;
}

}  // namespace wpiemu::core::runtime
