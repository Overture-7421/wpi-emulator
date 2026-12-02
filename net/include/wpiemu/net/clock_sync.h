#pragma once

// Filtered NTP-style host clock & latency estimator (clock-sync).
// Tracks RTT, one-way latency, and estimated host simulation time using a median window
// so jitter spikes do not jerk scheduled match transitions or interpolation buffers.

#include <cstdint>
#include <deque>

#include "wpiemu/sdk/core/units.h"

namespace wpiemu::net {

class ClockSync {
public:
    static constexpr std::size_t kWindowSize = 9;

    void recordSample(std::int64_t clientSendWallUs, std::int64_t clientRecvWallUs,
                      std::int64_t hostWallUs, sdk::SimTimeUs hostSimTimeUs);

    bool synced() const { return !samples_.empty(); }
    std::int64_t rttUs() const { return rttUs_; }
    std::int64_t oneWayLatencyUs() const { return rttUs_ / 2; }
    double rttMs() const { return static_cast<double>(rttUs_) / 1000.0; }

    // Estimates the host's current simulation time given the client's current monotonic wall time.
    sdk::SimTimeUs estimatedHostSimTimeUs(std::int64_t clientNowWallUs) const;

    void reset();

private:
    struct Sample {
        std::int64_t rttUs = 0;
        std::int64_t simOffsetUs = 0;  // hostSimTimeUs - clientMidWallUs
    };

    std::deque<Sample> samples_;
    std::int64_t rttUs_ = 0;
    std::int64_t simOffsetUs_ = 0;
};

}  // namespace wpiemu::net
