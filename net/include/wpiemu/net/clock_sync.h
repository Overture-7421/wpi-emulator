#pragma once

// Monotonic host network-clock & latency/jitter estimator (clock-sync v2).
// Tracks RTT, jitter, and a smooth offset to the host's strictly monotonic `hostNetTimeUs`
// (which NEVER resets on match start), so interpolation buffers and scheduled phase transitions
// stay smooth even under 100-150 ms internet RTT and variable jitter.

#include <cstdint>
#include <deque>

#include "wpiemu/sdk/core/units.h"

namespace wpiemu::net {

class ClockSync {
public:
    static constexpr std::size_t kWindowSize = 11;

    // Seed initial offset immediately on JoinAccept before the first ClockPong completes.
    void seedFromHostTime(std::int64_t clientNowWallUs, sdk::SimTimeUs hostNetTimeUs);

    void recordSample(std::int64_t clientSendWallUs, std::int64_t clientRecvWallUs,
                      std::int64_t hostWallUs, sdk::SimTimeUs hostNetTimeUs);

    bool synced() const { return hasOffset_; }
    std::size_t rttSampleCount() const { return samples_.size(); }
    std::int64_t rttUs() const { return rttUs_; }
    std::int64_t jitterUs() const { return jitterUs_; }
    std::int64_t oneWayLatencyUs() const { return rttUs_ / 2; }
    double rttMs() const { return static_cast<double>(rttUs_) / 1000.0; }

    // Recommended interpolation buffer delay: tight on clean LAN (~35-40 ms), smoothly widens up to
    // 100 ms when network jitter increases so remote robots never stutter or freeze.
    sdk::SimTimeUs recommendedInterpDelayUs() const;

    // Estimates the host's current monotonic network clock given the client's monotonic wall time.
    sdk::SimTimeUs estimatedHostNetTimeUs(std::int64_t clientNowWallUs) const;

    void reset();

private:
    struct Sample {
        std::int64_t rttUs = 0;
        std::int64_t netOffsetUs = 0;  // hostNetTimeUs - clientMidWallUs
    };

    std::deque<Sample> samples_;
    bool hasOffset_ = false;
    std::int64_t rttUs_ = 0;
    std::int64_t jitterUs_ = 0;
    std::int64_t netOffsetUs_ = 0;
};

}  // namespace wpiemu::net
