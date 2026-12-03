#include "wpiemu/net/clock_sync.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

namespace wpiemu::net {

void ClockSync::seedFromHostTime(std::int64_t clientNowWallUs, sdk::SimTimeUs hostNetTimeUs) {
    if (samples_.empty()) {
        netOffsetUs_ = hostNetTimeUs - clientNowWallUs;
        hasOffset_ = true;
    }
}

void ClockSync::recordSample(std::int64_t clientSendWallUs, std::int64_t clientRecvWallUs,
                             std::int64_t /*hostWallUs*/, sdk::SimTimeUs hostNetTimeUs) {
    const std::int64_t rtt = clientRecvWallUs - clientSendWallUs;
    if (rtt < 0 || rtt > 5'000'000) return;

    const std::int64_t midClientWallUs = clientSendWallUs + rtt / 2;
    const std::int64_t rawOffset = hostNetTimeUs - midClientWallUs;

    samples_.push_back({rtt, rawOffset});
    if (samples_.size() > kWindowSize) samples_.pop_front();

    // Sort by RTT and use the lowest-RTT samples (least queuing delay) for the cleanest offset estimate.
    std::vector<Sample> byRtt(samples_.begin(), samples_.end());
    std::sort(byRtt.begin(), byRtt.end(), [](const Sample& a, const Sample& b) { return a.rttUs < b.rttUs; });

    const std::int64_t medianRtt = byRtt[byRtt.size() / 2].rttUs;
    rttUs_ = medianRtt;

    // Median absolute deviation of RTT (robust jitter estimator).
    std::vector<std::int64_t> absDev;
    absDev.reserve(byRtt.size());
    for (const Sample& s : byRtt) absDev.push_back(std::llabs(s.rttUs - medianRtt));
    std::sort(absDev.begin(), absDev.end());
    jitterUs_ = absDev[absDev.size() / 2];

    // Pick median offset among the best half of RTT samples (rejecting queuing spikes).
    const std::size_t bestCount = std::max<std::size_t>(1, (byRtt.size() + 1) / 2);
    std::vector<std::int64_t> bestOffsets;
    bestOffsets.reserve(bestCount);
    for (std::size_t i = 0; i < bestCount; ++i) bestOffsets.push_back(byRtt[i].netOffsetUs);
    std::sort(bestOffsets.begin(), bestOffsets.end());
    const std::int64_t targetOffset = bestOffsets[bestOffsets.size() / 2];

    if (!hasOffset_ || samples_.size() <= 2) {
        netOffsetUs_ = targetOffset;
        hasOffset_ = true;
    } else {
        const std::int64_t err = targetOffset - netOffsetUs_;
        if (std::llabs(err) > 250'000) {
            // Large discontinuity (e.g. initial seed correction or host stall recovery): snap cleanly.
            netOffsetUs_ = targetOffset;
        } else {
            // Smooth PLL slew so render time never stutters or steps backwards.
            netOffsetUs_ += static_cast<std::int64_t>(static_cast<double>(err) * 0.25);
        }
    }
}

sdk::SimTimeUs ClockSync::recommendedInterpDelayUs() const {
    // 2 snapshot intervals (40 ms at 50 Hz) + 2x jitter margin, clamped to [40 ms, 110 ms].
    // Independent of base RTT (100+ ms RTT does NOT bloat interpolation lag — only jitter does).
    return std::clamp<sdk::SimTimeUs>(40'000 + 2 * jitterUs_, 40'000, 110'000);
}

sdk::SimTimeUs ClockSync::estimatedHostNetTimeUs(std::int64_t clientNowWallUs) const {
    if (!hasOffset_) return 0;
    const std::int64_t est = clientNowWallUs + netOffsetUs_;
    return est > 0 ? est : 0;
}

void ClockSync::reset() {
    samples_.clear();
    hasOffset_ = false;
    rttUs_ = 0;
    jitterUs_ = 0;
    netOffsetUs_ = 0;
}

}  // namespace wpiemu::net
