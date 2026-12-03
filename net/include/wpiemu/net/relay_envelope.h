#pragma once

// Exact 28-byte big-endian relay datagram envelope shared with the C#/.NET relay (docs/reference/relay-envelope.md).

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::net {

inline constexpr std::array<std::uint8_t, 4> kRelayMagic{'W', 'P', 'R', '1'};
inline constexpr std::uint8_t kRelayProtocolVersion = 1;
inline constexpr std::size_t kRelayHeaderBytes = 28;
inline constexpr std::size_t kMaxUdpDatagramBytes = 1200;
inline constexpr std::size_t kMaxRelayPayloadBytes = kMaxUdpDatagramBytes - kRelayHeaderBytes;
inline constexpr std::size_t kMinChallengeRequestBytes = 68;
inline constexpr std::size_t kMinProbePingBytes = 64;

using RoomId = std::array<std::uint8_t, 16>;
using Token32 = std::array<std::uint8_t, 32>;

enum class RelayPacketType : std::uint8_t {
    ChallengeRequest = 1,
    ChallengeResponse = 2,
    CreateRoom = 3,
    CreateRoomAck = 4,
    JoinRoom = 5,
    JoinRoomAck = 6,
    ForwardUnicast = 7,
    ForwardBroadcast = 8,
    KeepAlive = 9,
    LeaveRoom = 10,
    PeerDisconnected = 11,
    ProbePing = 12,
    ProbePong = 13,
};

enum class RelayAckStatus : std::uint8_t {
    Ok = 0,
    BadCookie = 1,
    RoomExistsOrNotFound = 2,
    ServerFullOrBadToken = 3,
    RoomFullOrInvalid = 4,
};

struct RelayHeader {
    RelayPacketType type = RelayPacketType::KeepAlive;
    std::uint8_t flags = 0;
    RoomId roomId{};
    sdk::net::PeerId senderPeerId = sdk::net::kInvalidPeerId;
    sdk::net::PeerId destPeerId = sdk::net::kInvalidPeerId;
};

struct RelayPacketView {
    RelayHeader header;
    std::span<const std::byte> payload;
};

// Encodes `header` + `payload` into `out` (appending). Rejects oversized payloads or invalid packet types.
sdk::Status encodeRelayEnvelope(const RelayHeader& header, std::span<const std::byte> payload,
                                std::vector<std::byte>& out);

// Decodes a raw UDP datagram into a zero-copy RelayPacketView. Safe on arbitrary untrusted bytes.
sdk::Result<RelayPacketView> decodeRelayEnvelope(std::span<const std::byte> datagram);

}  // namespace wpiemu::net
