#pragma once

#include <cmath>

#include "wpiemu/sdk/core/result.h"

namespace wpiemu::sdk {

// Season-declared match period durations (seconds).
// On the Driver Station and FMS wire, TELEOP is one continuous period of `teleopTotalS()` seconds
// (where ENDGAME is the final `endgameS` seconds of that period).
struct MatchTiming {
    double autoS = 20.0;
    double gapS = 3.0;
    double teleopS = 140.0;
    double endgameS = 0.0;

    constexpr double teleopTotalS() const { return teleopS + endgameS; }

    constexpr bool operator==(const MatchTiming&) const = default;

    Status validate() const {
        if (!std::isfinite(autoS) || !std::isfinite(gapS) || !std::isfinite(teleopS) || !std::isfinite(endgameS)) {
            return makeError(ErrorCode::InvalidArgument, "MatchTiming durations must be finite");
        }
        if (autoS <= 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming autoS must be > 0");
        if (gapS < 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming gapS must be >= 0");
        if (teleopS < 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming teleopS must be >= 0");
        if (endgameS < 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming endgameS must be >= 0");
        if (teleopTotalS() <= 0.0) return makeError(ErrorCode::InvalidArgument, "MatchTiming teleopTotalS must be > 0");
        return okStatus();
    }
};

inline constexpr MatchTiming kDefaultMatchTiming{20.0, 3.0, 140.0, 0.0};

}  // namespace wpiemu::sdk
