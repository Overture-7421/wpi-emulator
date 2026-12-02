#include "wpiemu/net/relay_envelope.h"

#include <cstring>

namespace wpiemu::net {
namespace {

void writeBe16(std::byte* p, std::uint16_t v) {
    p[0] = static_cast<std::byte>((v >> 8) & 0xFFu);
    p[1] = static_cast<std::byte>(v & 0xFFu);
}

std::uint16_t readBe16(const std::byte* p) {
    return static_cast<std::uint16_t>((static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(p[0])) << 8) |
                                      static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(p[1])));
}

bool validPacketType(std::uint8_t t) {
    return t >= static_cast<std::uint8_t>(RelayPacketType::ChallengeRequest) &&
           t <= static_cast<std::uint8_t>(RelayPacketType::ProbePong);
}

}  // namespace

sdk::Status encodeRelayEnvelope(const RelayHeader& header, std::span<const std::byte> payload,
                                std::vector<std::byte>& out) {
    const auto typeByte = static_cast<std::uint8_t>(header.type);
    if (!validPacketType(typeByte))
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invalid relay packet type");
    if (payload.size() > kMaxRelayPayloadBytes)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "relay payload exceeds MTU limit");

    const std::size_t start = out.size();
    out.resize(start + kRelayHeaderBytes + payload.size());
    std::byte* p = out.data() + start;

    for (std::size_t i = 0; i < 4; ++i) p[i] = static_cast<std::byte>(kRelayMagic[i]);
    p[4] = static_cast<std::byte>(kRelayProtocolVersion);
    p[5] = static_cast<std::byte>(typeByte);
    p[6] = static_cast<std::byte>(header.flags);
    p[7] = std::byte{0};
    std::memcpy(p + 8, header.roomId.data(), header.roomId.size());
    writeBe16(p + 24, header.senderPeerId);
    writeBe16(p + 26, header.destPeerId);
    if (!payload.empty()) std::memcpy(p + kRelayHeaderBytes, payload.data(), payload.size());
    return sdk::okStatus();
}

sdk::Result<RelayPacketView> decodeRelayEnvelope(std::span<const std::byte> datagram) {
    if (datagram.size() < kRelayHeaderBytes || datagram.size() > kMaxUdpDatagramBytes)
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "relay datagram length out of range");

    for (std::size_t i = 0; i < 4; ++i) {
        if (std::to_integer<std::uint8_t>(datagram[i]) != kRelayMagic[i])
            return sdk::makeError(sdk::ErrorCode::ProtocolError, "bad relay magic");
    }
    if (std::to_integer<std::uint8_t>(datagram[4]) != kRelayProtocolVersion)
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "unsupported relay protocol version");

    const std::uint8_t typeByte = std::to_integer<std::uint8_t>(datagram[5]);
    if (!validPacketType(typeByte))
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "unknown relay packet type");

    RelayPacketView view;
    view.header.type = static_cast<RelayPacketType>(typeByte);
    view.header.flags = std::to_integer<std::uint8_t>(datagram[6]);
    std::memcpy(view.header.roomId.data(), datagram.data() + 8, view.header.roomId.size());
    view.header.senderPeerId = readBe16(datagram.data() + 24);
    view.header.destPeerId = readBe16(datagram.data() + 26);
    view.payload = datagram.subspan(kRelayHeaderBytes);
    return view;
}

}  // namespace wpiemu::net
