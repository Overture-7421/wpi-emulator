#include "wpiemu/net/clock_sync.h"

#include <algorithm>
#include <vector>

namespace wpiemu::net {

void ClockSync::recordSample(std::int64_t clientSendWallUs, std::int64_t clientRecvWallUs,
                             std::int64_t /*hostWallUs*/, sdk::SimTimeUs hostSimTimeUs) {
    const std::int64_t rtt = clientRecvWallUs - clientSendWallUs;
    if (rtt < 0 || rtt > 5'000'000) return;

    const std::int64_t midClientWallUs = clientSendWallUs + rtt / 2;
    const std::int64_t offset = hostSimTimeUs - midClientWallUs;

    samples_.push_back({rtt, offset});
    if (samples_.size() > kWindowSize) samples_.pop_front();

    std::vector<std::int64_t> rtts;
    std::vector<std::int64_t> offsets;
    rtts.reserve(samples_.size());
    offsets.reserve(samples_.size());
    for (const Sample& s : samples_) {
        rtts.push_back(s.rttUs);
        offsets.push_back(s.simOffsetUs);
    }
    std::sort(rtts.begin(), rtts.end());
    std::sort(offsets.begin(), offsets.end());
    rttUs_ = rtts[rtts.size() / 2];
    simOffsetUs_ = offsets[offsets.size() / 2];
}

sdk::SimTimeUs ClockSync::estimatedHostSimTimeUs(std::int64_t clientNowWallUs) const {
    if (samples_.empty()) return 0;
    const std::int64_t est = clientNowWallUs + simOffsetUs_;
    return est > 0 ? est : 0;
}

void ClockSync::reset() {
    samples_.clear();
    rttUs_ = 0;
    simOffsetUs_ = 0;
}

}  // namespace wpiemu::net
