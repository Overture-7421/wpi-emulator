#pragma once

// Hostile-input-safe bounded binary codec for sdk::net::MatchMessage (all 15 message types)
// with fixed-point quantization for high-rate snapshots (robots + dynamic game pieces).

#include <cstddef>
#include <span>
#include <vector>

#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::net {

// Appends the encoded message bytes to `out` (caller clears if desired).
sdk::Status encodeMatchMessage(const sdk::net::MatchMessage& msg, std::vector<std::byte>& out);

// Decodes one message frame; rejects truncated, oversized, trailing-garbage, or out-of-range inputs.
sdk::Result<sdk::net::MatchMessage> decodeMatchMessage(std::span<const std::byte> bytes);

}  // namespace wpiemu::net
