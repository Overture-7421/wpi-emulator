#include "wpiemu/net/crypto.h"

#include <monocypher.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstring>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <bcrypt.h>
#else
#include <sys/random.h>
#endif

namespace wpiemu::net {
namespace {

constexpr char kCrockfordAlphabet[] = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";

int decodeCrockfordChar(char c) {
    const unsigned char uc = static_cast<unsigned char>(c);
    char u = static_cast<char>(std::toupper(uc));
    if (u == 'O') u = '0';
    if (u == 'I' || u == 'L') u = '1';
    for (int i = 0; i < 32; ++i)
        if (kCrockfordAlphabet[i] == u) return i;
    return -1;
}

void writeBe64(std::uint8_t* p, std::uint64_t v) {
    for (int i = 7; i >= 0; --i) {
        p[i] = static_cast<std::uint8_t>(v & 0xFFu);
        v >>= 8;
    }
}

std::uint64_t readBe64(const std::byte* p) {
    std::uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v = (v << 8) | static_cast<std::uint64_t>(std::to_integer<std::uint8_t>(p[i]));
    return v;
}

void deriveDomain(std::span<const std::uint8_t> key, std::string_view domain,
                  std::span<const std::uint8_t> context, std::span<std::uint8_t> out) {
    crypto_blake2b_ctx ctx;
    crypto_blake2b_keyed_init(&ctx, out.size(), key.data(), key.size());
    crypto_blake2b_update(&ctx, reinterpret_cast<const std::uint8_t*>(domain.data()), domain.size());
    if (!context.empty()) crypto_blake2b_update(&ctx, context.data(), context.size());
    crypto_blake2b_final(&ctx, out.data());
}

void makeNonce(std::uint8_t dirByte, const RoomId& roomId, std::uint64_t seq, std::array<std::uint8_t, 24>& nonce) {
    nonce[0] = dirByte;
    std::memcpy(nonce.data() + 1, roomId.data(), 15);
    writeBe64(nonce.data() + 16, seq);
}

void makeAad(std::uint8_t dirByte, const RoomId& roomId, std::uint64_t seq, std::array<std::uint8_t, 25>& aad) {
    aad[0] = dirByte;
    std::memcpy(aad.data() + 1, roomId.data(), 16);
    writeBe64(aad.data() + 17, seq);
}

void computeHandshakeTag(const Key32& psk, bool isHost, const RoomId& roomId, const Key32& pub,
                         std::uint8_t outTag[32]) {
    crypto_blake2b_ctx ctx;
    crypto_blake2b_keyed_init(&ctx, 32, psk.data(), psk.size());
    const std::uint8_t domain[] = {'w', 'p', 'i', 'e', 'm', 'u', '-', 'h', 's', '-', isHost ? std::uint8_t{'H'} : std::uint8_t{'C'}};
    crypto_blake2b_update(&ctx, domain, sizeof(domain));
    crypto_blake2b_update(&ctx, roomId.data(), roomId.size());
    crypto_blake2b_update(&ctx, pub.data(), pub.size());
    crypto_blake2b_final(&ctx, outTag);
}

}  // namespace

sdk::Status fillRandom(std::span<std::byte> out) {
    if (out.empty()) return sdk::okStatus();
#if defined(_WIN32)
    const NTSTATUS st = BCryptGenRandom(nullptr, reinterpret_cast<PUCHAR>(out.data()),
                                        static_cast<ULONG>(out.size()), BCRYPT_USE_SYSTEM_PREFERRED_RNG);
    if (st != 0) return sdk::makeError(sdk::ErrorCode::Internal, "BCryptGenRandom failed");
    return sdk::okStatus();
#else
    std::size_t off = 0;
    while (off < out.size()) {
        const std::size_t chunk = std::min<std::size_t>(out.size() - off, 256);
        if (getentropy(out.data() + off, chunk) != 0)
            return sdk::makeError(sdk::ErrorCode::Internal, "getentropy failed");
        off += chunk;
    }
    return sdk::okStatus();
#endif
}

sdk::Status fillRandomBytes(std::span<std::uint8_t> out) {
    return fillRandom(std::as_writable_bytes(out));
}

// ---- InviteSecret ---------------------------------------------------------------------------

sdk::Result<InviteSecret> InviteSecret::generate() {
    InviteSecret s;
    if (auto st = fillRandomBytes(s.raw_); !st) return st.error();
    return s;
}

std::string InviteSecret::format() const {
    // 128 bits = 26 base32 chars (top 128 bits of 130 bits, 2 zero pad bits at end).
    std::string rawChars;
    rawChars.reserve(26);
    std::uint32_t acc = 0;
    int bits = 0;
    for (std::uint8_t b : raw_) {
        acc = (acc << 8) | b;
        bits += 8;
        while (bits >= 5) {
            bits -= 5;
            rawChars.push_back(kCrockfordAlphabet[(acc >> bits) & 31u]);
        }
    }
    if (bits > 0) rawChars.push_back(kCrockfordAlphabet[(acc << (5 - bits)) & 31u]);

    std::string grouped;
    grouped.reserve(32);
    for (std::size_t i = 0; i < rawChars.size(); ++i) {
        if (i > 0 && (i % 4) == 0) grouped.push_back('-');
        grouped.push_back(rawChars[i]);
    }
    return grouped;
}

sdk::Result<InviteSecret> InviteSecret::parse(std::string_view text) {
    std::vector<int> vals;
    vals.reserve(26);
    for (char c : text) {
        if (c == '-' || c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        const int v = decodeCrockfordChar(c);
        if (v < 0) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invalid character in invite secret");
        vals.push_back(v);
    }
    if (vals.size() != 26)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invite secret must decode to 26 Crockford characters");

    InviteSecret out;
    std::uint32_t acc = 0;
    int bits = 0;
    std::size_t byteIdx = 0;
    for (int v : vals) {
        acc = (acc << 5) | static_cast<std::uint32_t>(v);
        bits += 5;
        if (bits >= 8 && byteIdx < out.raw_.size()) {
            bits -= 8;
            out.raw_[byteIdx++] = static_cast<std::uint8_t>((acc >> bits) & 0xFFu);
        }
    }
    return out;
}

RoomId InviteSecret::roomId() const {
    RoomId out{};
    deriveDomain(raw_, "wpiemu.v1.room_id", {}, out);
    return out;
}

Token32 InviteSecret::hostJoinToken() const {
    Token32 out{};
    deriveDomain(raw_, "wpiemu.v1.host_join_token", {}, out);
    return out;
}

Token32 InviteSecret::clientJoinToken() const {
    Token32 out{};
    deriveDomain(raw_, "wpiemu.v1.client_join_token", {}, out);
    return out;
}

Key32 InviteSecret::roomPsk() const {
    Key32 out{};
    deriveDomain(raw_, "wpiemu.v1.room_psk", {}, out);
    return out;
}

// ---- InviteLink -----------------------------------------------------------------------------

std::string InviteLink::format() const {
    const bool needsBrackets = host.find(':') != std::string::npos && !host.empty() && host.front() != '[';
    std::string h = needsBrackets ? ("[" + host + "]") : host;
    return std::string("wpiemu://") + (useRelay ? "relay/" : "direct/") + h + ":" + std::to_string(port) + "/" +
           secret.format();
}

sdk::Result<InviteLink> InviteLink::parse(std::string_view uri) {
    while (!uri.empty() && std::isspace(static_cast<unsigned char>(uri.front()))) uri.remove_prefix(1);
    while (!uri.empty() && std::isspace(static_cast<unsigned char>(uri.back()))) uri.remove_suffix(1);

    constexpr std::string_view kScheme = "wpiemu://";
    if (!uri.starts_with(kScheme))
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invite link must start with wpiemu://");
    uri.remove_prefix(kScheme.size());

    InviteLink out;
    if (uri.starts_with("relay/")) {
        out.useRelay = true;
        uri.remove_prefix(6);
    } else if (uri.starts_with("direct/")) {
        out.useRelay = false;
        uri.remove_prefix(7);
    } else {
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invite link mode must be relay/ or direct/");
    }

    const std::size_t slash = uri.find('/');
    if (slash == std::string_view::npos)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invite link missing /<secret>");

    const std::string_view hostPort = uri.substr(0, slash);
    const std::string_view secretStr = uri.substr(slash + 1);
    if (hostPort.empty()) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invite link missing host:port");

    std::string_view hostPart;
    std::string_view portPart;
    if (hostPort.front() == '[') {
        const std::size_t close = hostPort.find(']');
        if (close == std::string_view::npos || close + 2 > hostPort.size() || hostPort[close + 1] != ':')
            return sdk::makeError(sdk::ErrorCode::InvalidArgument, "malformed IPv6 host:port in invite link");
        hostPart = hostPort.substr(1, close - 1);
        portPart = hostPort.substr(close + 2);
    } else {
        const std::size_t colon = hostPort.rfind(':');
        if (colon == std::string_view::npos)
            return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invite link missing :port");
        hostPart = hostPort.substr(0, colon);
        portPart = hostPort.substr(colon + 1);
    }
    if (hostPart.empty() || portPart.empty())
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "empty host or port in invite link");

    unsigned portNum = 0;
    const auto [ptr, ec] = std::from_chars(portPart.data(), portPart.data() + portPart.size(), portNum);
    if (ec != std::errc{} || ptr != portPart.data() + portPart.size() || portNum == 0 || portNum > 65535)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invalid port in invite link");

    auto sec = InviteSecret::parse(secretStr);
    if (!sec) return sec.error();

    out.host = std::string(hostPart);
    out.port = static_cast<std::uint16_t>(portNum);
    out.secret = sec.value();
    return out;
}

sdk::Result<InviteLink> InviteLink::parseCodeOrUri(std::string_view input, std::string_view defaultRelayHost,
                                                   std::uint16_t defaultRelayPort) {
    while (!input.empty() && std::isspace(static_cast<unsigned char>(input.front()))) input.remove_prefix(1);
    while (!input.empty() && std::isspace(static_cast<unsigned char>(input.back()))) input.remove_suffix(1);
    if (input.empty()) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "enter a room code");

    if (input.starts_with("wpiemu://")) return parse(input);
    if (input.find('/') != std::string_view::npos) return parse(std::string("wpiemu://direct/") + std::string(input));

    auto sec = InviteSecret::parse(input);
    if (!sec) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invalid room code");
    if (defaultRelayHost.empty() || defaultRelayPort == 0)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "no relay server configured for this room code");

    InviteLink out;
    out.useRelay = true;
    out.host = std::string(defaultRelayHost);
    out.port = defaultRelayPort;
    out.secret = sec.value();
    return out;
}

// ---- ReplayWindow ---------------------------------------------------------------------------

void ReplayWindow::reset() {
    initialized_ = false;
    highest_ = 0;
    bitmap_.fill(0);
}

bool ReplayWindow::accept(std::uint64_t seq) {
    if (seq == 0) return false;
    if (!initialized_) {
        initialized_ = true;
        highest_ = seq;
        bitmap_.fill(0);
        bitmap_[0] = 1ull;
        return true;
    }
    if (seq > highest_) {
        const std::uint64_t shift = seq - highest_;
        if (shift >= kWindowBits) {
            bitmap_.fill(0);
        } else {
            const std::size_t wordShift = static_cast<std::size_t>(shift / 64);
            const unsigned bitShift = static_cast<unsigned>(shift % 64);
            for (std::size_t i = bitmap_.size(); i-- > 0;) {
                std::uint64_t v = 0;
                if (i >= wordShift) {
                    v = bitmap_[i - wordShift] << bitShift;
                    if (bitShift != 0 && i > wordShift) v |= bitmap_[i - wordShift - 1] >> (64 - bitShift);
                }
                bitmap_[i] = v;
            }
        }
        highest_ = seq;
        bitmap_[0] |= 1ull;
        return true;
    }
    const std::uint64_t diff = highest_ - seq;
    if (diff >= kWindowBits) return false;
    const std::size_t word = static_cast<std::size_t>(diff / 64);
    const std::uint64_t mask = 1ull << static_cast<unsigned>(diff % 64);
    if ((bitmap_[word] & mask) != 0) return false;
    bitmap_[word] |= mask;
    return true;
}

// ---- PairwiseCipher -------------------------------------------------------------------------

sdk::Result<std::array<std::byte, PairwiseCipher::kHandshakeBytes>> PairwiseCipher::beginHandshake(
    bool isHost, const RoomId& roomId, const Key32& roomPsk) {
    isHost_ = isHost;
    roomId_ = roomId;
    roomPsk_ = roomPsk;
    ready_ = false;
    sendSeq_ = 1;
    replay_.reset();

    if (auto st = fillRandomBytes(localSecret_); !st) return st.error();
    crypto_x25519_public_key(localPublic_.data(), localSecret_.data());

    std::array<std::byte, kHandshakeBytes> msg{};
    std::memcpy(msg.data(), localPublic_.data(), 32);
    std::uint8_t tag[32]{};
    computeHandshakeTag(roomPsk_, isHost_, roomId_, localPublic_, tag);
    std::memcpy(msg.data() + 32, tag, 32);
    handshakeBegun_ = true;
    return msg;
}

sdk::Status PairwiseCipher::completeHandshake(std::span<const std::byte> peerHandshake) {
    if (!handshakeBegun_) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "beginHandshake not called");
    if (peerHandshake.size() != kHandshakeBytes)
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "invalid handshake size");

    Key32 peerPub{};
    std::memcpy(peerPub.data(), peerHandshake.data(), 32);
    std::uint8_t expectedTag[32]{};
    computeHandshakeTag(roomPsk_, !isHost_, roomId_, peerPub, expectedTag);
    if (crypto_verify32(expectedTag, reinterpret_cast<const std::uint8_t*>(peerHandshake.data() + 32)) != 0) {
        ++droppedBad_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "handshake PSK authentication failed");
    }

    std::uint8_t shared[32]{};
    crypto_x25519(shared, localSecret_.data(), peerPub.data());
    // Reject all-zero low-order shared secrets.
    std::uint8_t zero[32]{};
    if (crypto_verify32(shared, zero) == 0) {
        ++droppedBad_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "degenerate X25519 shared secret");
    }

    // Bind transcript: roomId || hostPub || clientPub || roomPsk
    std::array<std::uint8_t, 16 + 32 + 32 + 32> transcript{};
    std::memcpy(transcript.data(), roomId_.data(), 16);
    const Key32& hostPub = isHost_ ? localPublic_ : peerPub;
    const Key32& clientPub = isHost_ ? peerPub : localPublic_;
    std::memcpy(transcript.data() + 16, hostPub.data(), 32);
    std::memcpy(transcript.data() + 48, clientPub.data(), 32);
    std::memcpy(transcript.data() + 80, roomPsk_.data(), 32);

    Key32 h2c{};
    Key32 c2h{};
    deriveDomain(shared, "wpiemu.v1.h2c", transcript, h2c);
    deriveDomain(shared, "wpiemu.v1.c2h", transcript, c2h);
    crypto_wipe(shared, sizeof(shared));
    crypto_wipe(localSecret_.data(), localSecret_.size());

    sendKey_ = isHost_ ? h2c : c2h;
    recvKey_ = isHost_ ? c2h : h2c;
    ready_ = true;
    return sdk::okStatus();
}

sdk::Status PairwiseCipher::seal(std::span<const std::byte> plaintext, std::vector<std::byte>& out) {
    if (!ready_) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "pairwise cipher not ready");
    const std::uint64_t seq = sendSeq_++;
    const std::uint8_t dir = isHost_ ? std::uint8_t{1} : std::uint8_t{2};

    std::array<std::uint8_t, 24> nonce{};
    std::array<std::uint8_t, 25> aad{};
    makeNonce(dir, roomId_, seq, nonce);
    makeAad(dir, roomId_, seq, aad);

    const std::size_t start = out.size();
    out.resize(start + kOverheadBytes + plaintext.size());
    std::uint8_t* dst = reinterpret_cast<std::uint8_t*>(out.data() + start);
    writeBe64(dst, seq);

    crypto_aead_lock(dst + 24, dst + 8, sendKey_.data(), nonce.data(), aad.data(), aad.size(),
                     reinterpret_cast<const std::uint8_t*>(plaintext.data()), plaintext.size());
    return sdk::okStatus();
}

sdk::Status PairwiseCipher::open(std::span<const std::byte> record, std::vector<std::byte>& plaintextOut) {
    if (!ready_) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "pairwise cipher not ready");
    if (record.size() < kOverheadBytes) {
        ++droppedBad_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "encrypted record truncated");
    }

    const std::uint64_t seq = readBe64(record.data());
    const std::uint8_t dir = isHost_ ? std::uint8_t{2} : std::uint8_t{1};
    std::array<std::uint8_t, 24> nonce{};
    std::array<std::uint8_t, 25> aad{};
    makeNonce(dir, roomId_, seq, nonce);
    makeAad(dir, roomId_, seq, aad);

    const std::size_t ptLen = record.size() - kOverheadBytes;
    std::vector<std::byte> tmp(ptLen);
    const std::uint8_t* src = reinterpret_cast<const std::uint8_t*>(record.data());
    if (crypto_aead_unlock(reinterpret_cast<std::uint8_t*>(tmp.data()), src + 8, recvKey_.data(), nonce.data(),
                           aad.data(), aad.size(), src + 24, ptLen) != 0) {
        ++droppedBad_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "AEAD authentication failed");
    }
    if (!replay_.accept(seq)) {
        ++droppedReplays_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "replayed packet dropped");
    }
    plaintextOut = std::move(tmp);
    return sdk::okStatus();
}

// ---- BroadcastCipher ------------------------------------------------------------------------

sdk::Status BroadcastCipher::initHost(const RoomId& roomId) {
    roomId_ = roomId;
    isHost_ = true;
    ready_ = false;
    sendSeq_ = 1;
    if (auto st = fillRandomBytes(broadcastKey_); !st) return st.error();
    std::array<std::uint8_t, 32> seed{};
    if (auto st = fillRandomBytes(seed); !st) return st.error();
    crypto_eddsa_key_pair(signSecretKey_.data(), signPublicKey_.data(), seed.data());
    crypto_wipe(seed.data(), seed.size());
    ready_ = true;
    return sdk::okStatus();
}

void BroadcastCipher::initClient(const RoomId& roomId, const Key32& broadcastKey, const Key32& hostSignPublicKey) {
    roomId_ = roomId;
    isHost_ = false;
    broadcastKey_ = broadcastKey;
    signPublicKey_ = hostSignPublicKey;
    replay_.reset();
    ready_ = true;
}

sdk::Status BroadcastCipher::seal(std::span<const std::byte> plaintext, std::vector<std::byte>& out) {
    if (!canSeal()) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "broadcast cipher not initialized as host");
    const std::uint64_t seq = sendSeq_++;
    constexpr std::uint8_t kDirBroadcast = 3;

    std::array<std::uint8_t, 24> nonce{};
    std::array<std::uint8_t, 25> aad{};
    makeNonce(kDirBroadcast, roomId_, seq, nonce);
    makeAad(kDirBroadcast, roomId_, seq, aad);

    const std::size_t start = out.size();
    out.resize(start + kOverheadBytes + plaintext.size());
    std::uint8_t* dst = reinterpret_cast<std::uint8_t*>(out.data() + start);
    writeBe64(dst, seq);

    crypto_aead_lock(dst + kOverheadBytes, dst + 8, broadcastKey_.data(), nonce.data(), aad.data(), aad.size(),
                     reinterpret_cast<const std::uint8_t*>(plaintext.data()), plaintext.size());

    // Sign BLAKE2b(aad || tag || ciphertext) with host EdDSA private key so no room member can impersonate host.
    std::uint8_t digest[64]{};
    crypto_blake2b_ctx hctx;
    crypto_blake2b_init(&hctx, sizeof(digest));
    crypto_blake2b_update(&hctx, aad.data(), aad.size());
    crypto_blake2b_update(&hctx, dst + 8, 16);
    crypto_blake2b_update(&hctx, dst + kOverheadBytes, plaintext.size());
    crypto_blake2b_final(&hctx, digest);
    crypto_eddsa_sign(dst + 24, signSecretKey_.data(), digest, sizeof(digest));
    return sdk::okStatus();
}

sdk::Status BroadcastCipher::open(std::span<const std::byte> record, std::vector<std::byte>& plaintextOut) {
    if (!canOpen()) return sdk::makeError(sdk::ErrorCode::InvalidArgument, "broadcast cipher not initialized as client");
    if (record.size() < kOverheadBytes) {
        ++droppedBad_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "broadcast record truncated");
    }

    const std::uint64_t seq = readBe64(record.data());
    constexpr std::uint8_t kDirBroadcast = 3;
    std::array<std::uint8_t, 24> nonce{};
    std::array<std::uint8_t, 25> aad{};
    makeNonce(kDirBroadcast, roomId_, seq, nonce);
    makeAad(kDirBroadcast, roomId_, seq, aad);

    const std::size_t ptLen = record.size() - kOverheadBytes;
    const std::uint8_t* src = reinterpret_cast<const std::uint8_t*>(record.data());

    // Verify EdDSA host signature FIRST (prevents any room member holding broadcastKey from spoofing host!).
    std::uint8_t digest[64]{};
    crypto_blake2b_ctx hctx;
    crypto_blake2b_init(&hctx, sizeof(digest));
    crypto_blake2b_update(&hctx, aad.data(), aad.size());
    crypto_blake2b_update(&hctx, src + 8, 16);
    crypto_blake2b_update(&hctx, src + kOverheadBytes, ptLen);
    crypto_blake2b_final(&hctx, digest);
    if (crypto_eddsa_check(src + 24, signPublicKey_.data(), digest, sizeof(digest)) != 0) {
        ++droppedBad_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "broadcast host signature invalid");
    }

    std::vector<std::byte> tmp(ptLen);
    if (crypto_aead_unlock(reinterpret_cast<std::uint8_t*>(tmp.data()), src + 8, broadcastKey_.data(), nonce.data(),
                           aad.data(), aad.size(), src + kOverheadBytes, ptLen) != 0) {
        ++droppedBad_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "broadcast AEAD authentication failed");
    }
    if (!replay_.accept(seq)) {
        ++droppedReplays_;
        return sdk::makeError(sdk::ErrorCode::ProtocolError, "replayed broadcast dropped");
    }
    plaintextOut = std::move(tmp);
    return sdk::okStatus();
}

}  // namespace wpiemu::net
