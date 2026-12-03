#include "wpiemu/net/rudp_channel.h"

#include <algorithm>
#include <cstring>

namespace wpiemu::net {
namespace {

constexpr std::uint8_t kKindReliable = 1;
constexpr std::uint8_t kKindUnreliable = 2;
constexpr std::uint8_t kKindAckOnly = 3;

void writeBe16(std::byte* p, std::uint16_t v) {
    p[0] = static_cast<std::byte>((v >> 8) & 0xFFu);
    p[1] = static_cast<std::byte>(v & 0xFFu);
}

void writeBe32(std::byte* p, std::uint32_t v) {
    p[0] = static_cast<std::byte>((v >> 24) & 0xFFu);
    p[1] = static_cast<std::byte>((v >> 16) & 0xFFu);
    p[2] = static_cast<std::byte>((v >> 8) & 0xFFu);
    p[3] = static_cast<std::byte>(v & 0xFFu);
}

std::uint16_t readBe16(const std::byte* p) {
    return static_cast<std::uint16_t>((static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(p[0])) << 8) |
                                      static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(p[1])));
}

std::uint32_t readBe32(const std::byte* p) {
    return (static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(p[0])) << 24) |
           (static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(p[1])) << 16) |
           (static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(p[2])) << 8) |
           static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(p[3]));
}

}  // namespace

RudpPeer::RudpPeer(TimePoint now) : lastAckSentAt_(now), lastRecvTime_(now) {}

void RudpPeer::reset(TimePoint now) {
    nextReliableSeq_ = 1;
    nextUnreliableSeq_ = 1;
    hasRecvReliable_ = false;
    highestRecvReliable_ = 0;
    recvAckBits_ = 0;
    nextDeliverReliableSeq_ = 1;
    recvBuffer_.clear();
    reassembly_.clear();
    expectedFragIdx_ = 0;
    expectedFragCount_ = 0;
    hasRecvUnreliable_ = false;
    highestRecvUnreliable_ = 0;
    queuedReliable_.clear();
    sentReliable_.clear();
    pendingUnreliable_.clear();
    ackDirty_ = false;
    lastAckSentAt_ = now;
    lastRecvTime_ = now;
    srttMs_ = 60.0;
    hasRttSample_ = false;
    delivered_.clear();
    stats_ = {};
}

sdk::Status RudpPeer::sendReliable(std::span<const std::byte> message, TimePoint now) {
    if (message.size() > kMaxReliableMessageBytes)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "reliable message exceeds 64 KiB cap");

    const std::size_t fragCount =
        std::max<std::size_t>(1, (message.size() + kMaxFragmentBodyBytes - 1) / kMaxFragmentBodyBytes);
    if (fragCount > kMaxReliableFragments)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "reliable message exceeds fragment cap");
    if (sentReliable_.size() + queuedReliable_.size() + fragCount > kMaxQueuedReliable)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "reliable send queue full");

    for (std::size_t i = 0; i < fragCount; ++i) {
        const std::size_t off = i * kMaxFragmentBodyBytes;
        const std::size_t len = std::min(kMaxFragmentBodyBytes, message.size() - off);
        PendingReliable pr;
        pr.seq = nextReliableSeq_++;
        if (nextReliableSeq_ == 0) nextReliableSeq_ = 1;
        pr.fragIndex = static_cast<std::uint8_t>(i);
        pr.fragCount = static_cast<std::uint8_t>(fragCount);
        pr.body.assign(message.begin() + static_cast<std::ptrdiff_t>(off),
                       message.begin() + static_cast<std::ptrdiff_t>(off + len));
        pr.firstSentAt = now;
        pr.lastSentAt = TimePoint{};
        pr.sendCount = 0;
        queuedReliable_.push_back(std::move(pr));
    }
    return sdk::okStatus();
}

sdk::Status RudpPeer::sendUnreliable(std::span<const std::byte> message) {
    if (message.size() > kMaxFragmentBodyBytes)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "unreliable message exceeds fragment MTU");
    const std::uint16_t seq = nextUnreliableSeq_++;
    pendingUnreliable_.push_back(buildPacket(kKindUnreliable, seq, 0, 1, message));
    if (pendingUnreliable_.size() > 64) pendingUnreliable_.pop_front();
    return sdk::okStatus();
}

std::vector<std::byte> RudpPeer::buildPacket(std::uint8_t kind, std::uint16_t seq, std::uint8_t fragIdx,
                                             std::uint8_t fragCnt, std::span<const std::byte> body) const {
    std::vector<std::byte> out(kRudpHeaderBytes + body.size());
    out[0] = static_cast<std::byte>(kind);
    out[1] = static_cast<std::byte>(fragCnt > 1 ? 1u : 0u);
    writeBe16(out.data() + 2, seq);
    writeBe16(out.data() + 4, highestRecvReliable_);
    writeBe32(out.data() + 6, recvAckBits_);
    out[10] = static_cast<std::byte>(fragIdx);
    out[11] = static_cast<std::byte>(fragCnt);
    if (!body.empty()) std::memcpy(out.data() + kRudpHeaderBytes, body.data(), body.size());
    return out;
}

void RudpPeer::processAck(std::uint16_t ack, std::uint32_t ackBits, TimePoint now) {
    if (ack == 0) return;
    auto markAcked = [&](std::uint16_t s) {
        const auto it = sentReliable_.find(s);
        if (it == sentReliable_.end()) return;
        if (it->second.sendCount == 1) {
            const double rtt = std::chrono::duration<double, std::milli>(now - it->second.firstSentAt).count();
            if (rtt >= 0.0 && rtt < 5000.0) {
                srttMs_ = hasRttSample_ ? (0.85 * srttMs_ + 0.15 * rtt) : rtt;
                hasRttSample_ = true;
                stats_.rttMs = srttMs_;
            }
        }
        sentReliable_.erase(it);
    };
    markAcked(ack);
    for (int i = 0; i < 32; ++i) {
        if ((ackBits & (1u << static_cast<unsigned>(i))) != 0u) {
            std::uint16_t s = static_cast<std::uint16_t>(ack - 1 - i);
            if (s == 0) s = 0xFFFF;
            markAcked(s);
        }
    }
}

void RudpPeer::deliverContiguousReliable() {
    while (true) {
        const auto it = recvBuffer_.find(nextDeliverReliableSeq_);
        if (it == recvBuffer_.end()) break;
        const ReceivedReliable& rec = it->second;
        if (rec.fragCount <= 1) {
            reassembly_.clear();
            expectedFragIdx_ = 0;
            expectedFragCount_ = 0;
            delivered_.emplace_back(rec.body, true);
        } else {
            if (rec.fragIndex == 0) {
                reassembly_.clear();
                expectedFragIdx_ = 0;
                expectedFragCount_ = rec.fragCount;
            }
            if (rec.fragIndex == expectedFragIdx_ && rec.fragCount == expectedFragCount_) {
                reassembly_.insert(reassembly_.end(), rec.body.begin(), rec.body.end());
                ++expectedFragIdx_;
                if (expectedFragIdx_ == expectedFragCount_) {
                    delivered_.emplace_back(std::move(reassembly_), true);
                    reassembly_.clear();
                    expectedFragIdx_ = 0;
                    expectedFragCount_ = 0;
                }
            }
        }
        recvBuffer_.erase(it);
        ++nextDeliverReliableSeq_;
        if (nextDeliverReliableSeq_ == 0) nextDeliverReliableSeq_ = 1;
    }
}

sdk::Status RudpPeer::onIncoming(std::span<const std::byte> packet, TimePoint now) {
    if (packet.size() < kRudpHeaderBytes)
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "RUDP packet shorter than header");

    const std::uint8_t kind = std::to_integer<std::uint8_t>(packet[0]);
    const std::uint16_t seq = readBe16(packet.data() + 2);
    const std::uint16_t ack = readBe16(packet.data() + 4);
    const std::uint32_t ackBits = readBe32(packet.data() + 6);
    const std::uint8_t fragIdx = std::to_integer<std::uint8_t>(packet[10]);
    const std::uint8_t fragCnt = std::to_integer<std::uint8_t>(packet[11]);
    const auto body = packet.subspan(kRudpHeaderBytes);

    lastRecvTime_ = now;
    ++stats_.packetsReceived;
    stats_.bytesReceived += packet.size();
    processAck(ack, ackBits, now);

    if (kind == kKindAckOnly) return sdk::okStatus();

    if (kind == kKindUnreliable) {
        if (!hasRecvUnreliable_ || seqGreater(seq, highestRecvUnreliable_)) {
            hasRecvUnreliable_ = true;
            highestRecvUnreliable_ = seq;
            delivered_.emplace_back(std::vector<std::byte>(body.begin(), body.end()), false);
        }
        return sdk::okStatus();
    }

    if (kind == kKindReliable) {
        if (seq == 0 || fragCnt == 0 || fragCnt > kMaxReliableFragments || fragIdx >= fragCnt)
            return sdk::makeError(sdk::ErrorCode::ProtocolError, "invalid RUDP reliable fragment metadata");

        ackDirty_ = true;
        if (!hasRecvReliable_) {
            hasRecvReliable_ = true;
            highestRecvReliable_ = seq;
            recvAckBits_ = 0;
        } else if (seqGreater(seq, highestRecvReliable_)) {
            const std::uint16_t diff = static_cast<std::uint16_t>(seq - highestRecvReliable_);
            if (diff > 32) {
                recvAckBits_ = 0;
            } else if (diff == 32) {
                recvAckBits_ = 1u << 31;
            } else {
                recvAckBits_ = (recvAckBits_ << diff) | (1u << (diff - 1));
            }
            highestRecvReliable_ = seq;
        } else if (seq != highestRecvReliable_) {
            const std::uint16_t diff = static_cast<std::uint16_t>(highestRecvReliable_ - seq);
            if (diff >= 1 && diff <= 32) recvAckBits_ |= (1u << (diff - 1));
        }

        // Only buffer packets at or ahead of nextDeliverReliableSeq_ (ignore old duplicates)
        if (seq == nextDeliverReliableSeq_ || seqGreater(seq, nextDeliverReliableSeq_)) {
            if (recvBuffer_.size() < kMaxQueuedReliable && recvBuffer_.find(seq) == recvBuffer_.end()) {
                recvBuffer_.emplace(seq, ReceivedReliable{fragIdx, fragCnt,
                                                          std::vector<std::byte>(body.begin(), body.end())});
            }
            deliverContiguousReliable();
        }
        return sdk::okStatus();
    }

    return sdk::makeError(sdk::ErrorCode::ProtocolError, "unknown RUDP packet kind");
}

void RudpPeer::collectOutgoing(TimePoint now, std::vector<std::vector<std::byte>>& outPackets) {
    // Admit queued fragments into the active sliding wire window while keeping
    // the span from oldest unacked to newest in-flight strictly within 32 (the SACK bitmask width).
    auto oldestUnackedSeq = [&]() -> std::uint16_t {
        std::uint16_t oldest = sentReliable_.begin()->first;
        for (const auto& [s, _] : sentReliable_) {
            if (seqGreater(oldest, s)) oldest = s;
        }
        return oldest;
    };
    while (!queuedReliable_.empty() && sentReliable_.size() < kMaxWireWindow) {
        const std::uint16_t nextSeq = queuedReliable_.front().seq;
        if (!sentReliable_.empty() && seqDistance(oldestUnackedSeq(), nextSeq) >= kMaxWireWindow) break;
        PendingReliable pr = std::move(queuedReliable_.front());
        queuedReliable_.pop_front();
        sentReliable_.emplace(pr.seq, std::move(pr));
    }

    const auto rto = std::chrono::milliseconds(
        static_cast<long long>(std::clamp(srttMs_ * 2.2 + 25.0, 50.0, 600.0)));

    bool piggybackedAck = false;
    std::size_t reliableSentThisFlush = 0;
    for (auto& [seq, pr] : sentReliable_) {
        if (reliableSentThisFlush >= kMaxReliableBurstPerFlush) break;
        const bool due = (pr.sendCount == 0) || ((now - pr.lastSentAt) >= rto);
        if (!due) continue;
        if (pr.sendCount > 0) ++stats_.retransmits;
        else pr.firstSentAt = now;
        pr.lastSentAt = now;
        ++pr.sendCount;
        auto pkt = buildPacket(kKindReliable, pr.seq, pr.fragIndex, pr.fragCount, pr.body);
        ++stats_.packetsSent;
        stats_.bytesSent += pkt.size();
        outPackets.push_back(std::move(pkt));
        ++reliableSentThisFlush;
        piggybackedAck = true;
    }

    while (!pendingUnreliable_.empty()) {
        auto pkt = std::move(pendingUnreliable_.front());
        pendingUnreliable_.pop_front();
        // Refresh piggybacked ACK fields to latest state
        writeBe16(pkt.data() + 4, highestRecvReliable_);
        writeBe32(pkt.data() + 6, recvAckBits_);
        ++stats_.packetsSent;
        stats_.bytesSent += pkt.size();
        outPackets.push_back(std::move(pkt));
        piggybackedAck = true;
    }

    if (ackDirty_ && !piggybackedAck) {
        auto pkt = buildPacket(kKindAckOnly, 0, 0, 1, {});
        ++stats_.packetsSent;
        stats_.bytesSent += pkt.size();
        outPackets.push_back(std::move(pkt));
        piggybackedAck = true;
    }
    if (piggybackedAck) {
        ackDirty_ = false;
        lastAckSentAt_ = now;
    }
    if (stats_.packetsSent > 0) {
        stats_.lossRatio = std::clamp(
            static_cast<double>(stats_.retransmits) / static_cast<double>(stats_.packetsSent), 0.0, 1.0);
    }
}

bool RudpPeer::popReceived(std::vector<std::byte>& messageOut, bool& wasReliableOut) {
    if (delivered_.empty()) return false;
    messageOut = std::move(delivered_.front().first);
    wasReliableOut = delivered_.front().second;
    delivered_.pop_front();
    return true;
}

}  // namespace wpiemu::net
