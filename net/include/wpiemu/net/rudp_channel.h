#pragma once

// Lightweight reliable-ordered (with automatic fragmentation up to 64 KiB) and unreliable-sequenced
// datagram framing layer sitting inside the E2E encrypted peer channel.
//
// Wire layout of each encrypted payload chunk (header = 12 bytes):
//   [0]      kind: 1 = ReliableFragment, 2 = UnreliableSequenced, 3 = AckOnly
//   [1]      flags: bit0 = fragmented (reliable only)
//   [2..3]   seq (u16_be): reliable packet seq or unreliable sequence
//   [4..5]   ack (u16_be): highest contiguous/received reliable seq from peer
//   [6..9]   ackBits (u32_be): bit i = (ack - 1 - i) received
//   [10]     fragIndex (u8)
//   [11]     fragCount (u8)  (1..64; 1 = unfragmented)
//   [12..]   body (<= kMaxFragmentBodyBytes, fits comfortably inside 1200 B UDP MTU after relay + AEAD headers)

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <span>
#include <vector>

#include "wpiemu/sdk/core/result.h"

namespace wpiemu::net {

inline constexpr std::size_t kRudpHeaderBytes = 12;
inline constexpr std::size_t kMaxFragmentBodyBytes = 1024;
inline constexpr std::size_t kMaxReliableMessageBytes = 64 * 1024;
inline constexpr std::size_t kMaxReliableFragments = 64;
// Active wire sliding window <= 32 so every in-flight packet fits inside the 32-bit SACK bitmask
// (zero SACK blindness / zero retransmit storms), while queuedReliable_ buffers up to 512 fragments
// so 6-robot join bursts never drop RobotSpecSync or EntityLifecycle messages.
inline constexpr std::size_t kMaxWireWindow = 32;
inline constexpr std::size_t kMaxQueuedReliable = 512;
inline constexpr std::size_t kMaxReliableBurstPerFlush = 16;

struct LinkStats {
    double rttMs = 0.0;
    double lossRatio = 0.0;
    std::uint64_t packetsSent = 0;
    std::uint64_t packetsReceived = 0;
    std::uint64_t retransmits = 0;
    std::uint64_t bytesSent = 0;
    std::uint64_t bytesReceived = 0;
};

class RudpPeer {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    explicit RudpPeer(TimePoint now = {});

    // Queues a reliable-ordered message (up to 64 KiB; fragmented automatically).
    sdk::Status sendReliable(std::span<const std::byte> message, TimePoint now);

    // Queues an unreliable-sequenced message (must fit in one fragment <= kMaxFragmentBodyBytes).
    sdk::Status sendUnreliable(std::span<const std::byte> message);

    // Feeds one decrypted incoming datagram from the peer.
    sdk::Status onIncoming(std::span<const std::byte> packet, TimePoint now);

    // Collects outgoing encrypted-ready datagrams (new sends, retransmits due at `now`, and pending ACKs).
    void collectOutgoing(TimePoint now, std::vector<std::vector<std::byte>>& outPackets);

    // Pops the next delivered complete message (reliable in order, or latest unreliable).
    bool popReceived(std::vector<std::byte>& messageOut, bool& wasReliableOut);

    void reset(TimePoint now);

    const LinkStats& stats() const { return stats_; }
    TimePoint lastReceiveTime() const { return lastRecvTime_; }
    std::size_t pendingReliableCount() const { return sentReliable_.size() + queuedReliable_.size(); }

private:
    struct PendingReliable {
        std::uint16_t seq = 0;
        std::uint8_t fragIndex = 0;
        std::uint8_t fragCount = 1;
        std::vector<std::byte> body;
        TimePoint firstSentAt;
        TimePoint lastSentAt;
        int sendCount = 0;
    };
    struct ReceivedReliable {
        std::uint8_t fragIndex = 0;
        std::uint8_t fragCount = 1;
        std::vector<std::byte> body;
    };

    static bool seqGreater(std::uint16_t a, std::uint16_t b) {
        return static_cast<std::int16_t>(a - b) > 0;
    }
    static std::uint16_t seqDistance(std::uint16_t older, std::uint16_t newer) {
        return static_cast<std::uint16_t>(newer - older);
    }

    std::vector<std::byte> buildPacket(std::uint8_t kind, std::uint16_t seq, std::uint8_t fragIdx,
                                       std::uint8_t fragCnt, std::span<const std::byte> body) const;
    void processAck(std::uint16_t ack, std::uint32_t ackBits, TimePoint now);
    void deliverContiguousReliable();

    std::uint16_t nextReliableSeq_ = 1;
    std::uint16_t nextUnreliableSeq_ = 1;

    // Reliable receive state
    bool hasRecvReliable_ = false;
    std::uint16_t highestRecvReliable_ = 0;
    std::uint32_t recvAckBits_ = 0;
    std::uint16_t nextDeliverReliableSeq_ = 1;
    std::map<std::uint16_t, ReceivedReliable> recvBuffer_;
    std::vector<std::byte> reassembly_;
    std::uint8_t expectedFragIdx_ = 0;
    std::uint8_t expectedFragCount_ = 0;

    // Unreliable receive state
    bool hasRecvUnreliable_ = false;
    std::uint16_t highestRecvUnreliable_ = 0;

    // Outbound queues: queuedReliable_ feeds sentReliable_ within the 32-seq sliding wire window.
    std::deque<PendingReliable> queuedReliable_;
    std::map<std::uint16_t, PendingReliable> sentReliable_;
    std::deque<std::vector<std::byte>> pendingUnreliable_;
    bool ackDirty_ = false;
    TimePoint lastAckSentAt_{};
    TimePoint lastRecvTime_{};
    double srttMs_ = 60.0;
    bool hasRttSample_ = false;

    std::deque<std::pair<std::vector<std::byte>, bool>> delivered_;
    LinkStats stats_;
};

}  // namespace wpiemu::net
