#pragma once

// End-to-end cryptography primitives and invite secrets for multiplayer matches.
// Private implementation uses Monocypher (X25519, XChaCha20-Poly1305, EdDSA, BLAKE2b) and
// OS CSPRNG (BCryptGenRandom / getentropy). Zero third-party headers leak out of this file.

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "wpiemu/net/relay_envelope.h"
#include "wpiemu/sdk/core/result.h"

namespace wpiemu::net {

using Key32 = std::array<std::uint8_t, 32>;
using Signature64 = std::array<std::uint8_t, 64>;

// Fills `out` with cryptographically strong OS randomness (never falls back to weak PRNG).
sdk::Status fillRandom(std::span<std::byte> out);
sdk::Status fillRandomBytes(std::span<std::uint8_t> out);

// Short 5-character Crockford Base32 room/invite code (25 bits of OS randomness).
// Derives four domain-separated values via BLAKE2b so the relay never sees the invite secret or PSK.
class InviteSecret {
public:
    static constexpr std::size_t kCodeLength = 5;

    static sdk::Result<InviteSecret> generate();
    static sdk::Result<InviteSecret> parse(std::string_view text);

    std::string format() const;
    const std::array<std::uint8_t, 16>& raw() const { return raw_; }

    RoomId roomId() const;
    Token32 hostJoinToken() const;
    Token32 clientJoinToken() const;
    Key32 roomPsk() const;

    bool operator==(const InviteSecret&) const = default;

private:
    std::array<std::uint8_t, 16> raw_{};
};

// Parsed invite URI or room code connection target:
//   Plain room code: <secret>  (resolved against the configured relay host & port)
//   Direct shorthand: <host>:<port>/<secret>
//   Full URI: wpiemu://relay/<host>:<port>/<secret> or wpiemu://direct/<host>:<port>/<secret>
struct InviteLink {
    bool useRelay = true;
    std::string host;
    std::uint16_t port = 7777;
    InviteSecret secret;

    std::string format() const;
    static sdk::Result<InviteLink> parse(std::string_view uri);
    static sdk::Result<InviteLink> parseCodeOrUri(std::string_view input, std::string_view defaultRelayHost,
                                                  std::uint16_t defaultRelayPort = 7777);
};

// Sliding 2048-bit anti-replay window for 64-bit monotonic packet sequence numbers.
class ReplayWindow {
public:
    static constexpr std::uint64_t kWindowBits = 2048;
    // Returns true if `seq` is fresh and records it; false if duplicate or too old.
    bool accept(std::uint64_t seq);
    void reset();

private:
    bool initialized_ = false;
    std::uint64_t highest_ = 0;
    std::array<std::uint64_t, kWindowBits / 64> bitmap_{};
};

// Pairwise host <-> client E2E encrypted channel:
//  1. Each side generates an ephemeral X25519 keypair and exchanges public keys (32 B) authenticated
//     by BLAKE2b-MAC(roomPsk, role || pubKey || roomId).
//  2. Both sides derive separate host->client and client->host XChaCha20-Poly1305 keys via BLAKE2b(shared || psk || roomId).
//  3. Each sealed record carries [seq:u64_be][tag:16][ciphertext] with AAD = roomId || direction || seq.
class PairwiseCipher {
public:
    static constexpr std::size_t kHandshakeBytes = 64;  // 32 B X25519 pub + 32 B keyed BLAKE2b auth tag
    static constexpr std::size_t kOverheadBytes = 8 + 16;  // 8 B seq + 16 B Poly1305 MAC

    // Initializes local ephemeral X25519 keypair and outputs the 64-byte handshake message.
    sdk::Result<std::array<std::byte, kHandshakeBytes>> beginHandshake(
        bool isHost, const RoomId& roomId, const Key32& roomPsk);

    // Completes handshake upon receiving the peer's 64-byte handshake message.
    sdk::Status completeHandshake(std::span<const std::byte> peerHandshake);

    bool ready() const { return ready_; }

    sdk::Status seal(std::span<const std::byte> plaintext, std::vector<std::byte>& out);
    sdk::Status open(std::span<const std::byte> record, std::vector<std::byte>& plaintextOut);

    std::uint64_t droppedBadRecords() const { return droppedBad_; }
    std::uint64_t droppedReplays() const { return droppedReplays_; }

private:
    bool isHost_ = false;
    bool handshakeBegun_ = false;
    bool ready_ = false;
    RoomId roomId_{};
    Key32 roomPsk_{};
    Key32 localSecret_{};
    Key32 localPublic_{};
    Key32 sendKey_{};
    Key32 recvKey_{};
    std::uint64_t sendSeq_ = 1;
    ReplayWindow replay_;
    std::uint64_t droppedBad_ = 0;
    std::uint64_t droppedReplays_ = 0;
};

// Host -> all room members broadcast channel:
//  - Confidentiality vs the relay via room broadcastKey (XChaCha20-Poly1305).
//  - Unforgeable host authenticity vs malicious room members via per-room EdDSA signature (64 B).
// Record layout: [seq:u64_be][tag:16][signature:64][ciphertext] (88 B overhead).
class BroadcastCipher {
public:
    static constexpr std::size_t kOverheadBytes = 8 + 16 + 64;

    // Host: generates random 32 B broadcastKey + EdDSA keypair.
    sdk::Status initHost(const RoomId& roomId);
    // Client: initialized from broadcastKey + hostSignPublicKey delivered inside JoinAccept over PairwiseCipher.
    void initClient(const RoomId& roomId, const Key32& broadcastKey, const Key32& hostSignPublicKey);

    bool canSeal() const { return isHost_ && ready_; }
    bool canOpen() const { return !isHost_ && ready_; }

    const Key32& broadcastKey() const { return broadcastKey_; }
    const Key32& hostSignPublicKey() const { return signPublicKey_; }

    sdk::Status seal(std::span<const std::byte> plaintext, std::vector<std::byte>& out);
    sdk::Status open(std::span<const std::byte> record, std::vector<std::byte>& plaintextOut);

    std::uint64_t droppedBadRecords() const { return droppedBad_; }
    std::uint64_t droppedReplays() const { return droppedReplays_; }

private:
    bool isHost_ = false;
    bool ready_ = false;
    RoomId roomId_{};
    Key32 broadcastKey_{};
    std::array<std::uint8_t, 64> signSecretKey_{};
    Key32 signPublicKey_{};
    std::uint64_t sendSeq_ = 1;
    ReplayWindow replay_;
    std::uint64_t droppedBad_ = 0;
    std::uint64_t droppedReplays_ = 0;
};

}  // namespace wpiemu::net
