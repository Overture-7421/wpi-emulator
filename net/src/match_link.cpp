#include "wpiemu/net/match_link.h"

#include "wpiemu/net/match_codec.h"

#include <cstring>
#include <thread>

namespace wpiemu::net {
namespace {

using namespace wpiemu::sdk;
using namespace wpiemu::sdk::net;

constexpr std::uint8_t kInnerClientHello = 1;
constexpr std::uint8_t kInnerHostHello = 2;
constexpr std::uint8_t kInnerPairwise = 3;
constexpr std::uint8_t kInnerBroadcast = 4;

std::uint16_t readBe16(const std::byte* p) {
    return static_cast<std::uint16_t>((static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(p[0])) << 8) |
                                      static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(p[1])));
}

std::vector<std::byte> makeChallengePayload(const std::array<std::uint8_t, 8>& nonce) {
    // Total datagram >= kMinChallengeRequestBytes (68 B -> payload >= 40 B)
    std::vector<std::byte> p(kMinChallengeRequestBytes - kRelayHeaderBytes, std::byte{0});
    std::memcpy(p.data(), nonce.data(), nonce.size());
    return p;
}

std::vector<std::byte> makeCreateRoomPayload(const std::array<std::uint8_t, 32>& cookie,
                                             const Token32& hostTok, const Token32& clientTok,
                                             std::uint8_t maxPeers) {
    std::vector<std::byte> p(32 + 32 + 32 + 1);
    std::memcpy(p.data(), cookie.data(), 32);
    std::memcpy(p.data() + 32, hostTok.data(), 32);
    std::memcpy(p.data() + 64, clientTok.data(), 32);
    p[96] = static_cast<std::byte>(maxPeers);
    return p;
}

std::vector<std::byte> makeJoinRoomPayload(const std::array<std::uint8_t, 32>& cookie, const Token32& clientTok) {
    std::vector<std::byte> p(32 + 32);
    std::memcpy(p.data(), cookie.data(), 32);
    std::memcpy(p.data() + 32, clientTok.data(), 32);
    return p;
}

std::vector<std::byte> makeInnerFrame(std::uint8_t kind, std::span<const std::byte> body) {
    std::vector<std::byte> out(1 + body.size());
    out[0] = static_cast<std::byte>(kind);
    if (!body.empty()) std::memcpy(out.data() + 1, body.data(), body.size());
    return out;
}

}  // namespace

// ---- probeRelay -----------------------------------------------------------------------------

RelayProbeResult probeRelay(const std::string& host, std::uint16_t port, std::chrono::milliseconds timeout) {
    RelayProbeResult res;
    auto addrRes = resolveUdpAddress(host, port);
    if (!addrRes) {
        res.error = addrRes.error().message;
        return res;
    }
    auto sockRes = openUdpSocket(addrRes.value().ipv6 ? "::" : "0.0.0.0", 0);
    if (!sockRes) {
        res.error = sockRes.error().message;
        return res;
    }
    auto& sock = *sockRes.value();

    std::array<std::uint8_t, 8> nonce{};
    (void)fillRandomBytes(nonce);
    std::vector<std::byte> payload(kMinProbePingBytes - kRelayHeaderBytes, std::byte{0});
    std::memcpy(payload.data(), nonce.data(), nonce.size());

    RelayHeader hdr;
    hdr.type = RelayPacketType::ProbePing;
    std::vector<std::byte> wire;
    (void)encodeRelayEnvelope(hdr, payload, wire);

    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + timeout;
    auto lastSend = start - std::chrono::seconds{1};

    NetAddress from;
    std::vector<std::byte> rx;
    while (std::chrono::steady_clock::now() < deadline) {
        const auto now = std::chrono::steady_clock::now();
        if (now - lastSend >= std::chrono::milliseconds{300}) {
            (void)sock.sendTo(addrRes.value(), wire);
            lastSend = now;
        }
        auto got = sock.tryReceive(from, rx);
        if (got && got.value()) {
            auto env = decodeRelayEnvelope(rx);
            if (env && env.value().header.type == RelayPacketType::ProbePong && env.value().payload.size() >= 13) {
                const auto p = env.value().payload;
                if (std::memcmp(p.data(), nonce.data(), 8) == 0) {
                    res.reachable = true;
                    res.rttMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                    res.activeRooms = readBe16(p.data() + 8);
                    res.activePeers = readBe16(p.data() + 10);
                    res.protocolVersion = std::to_integer<std::uint8_t>(p[12]);
                    return res;
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }
    res.error = "UDP probe timed out (UDP port may be blocked by firewall or relay unreachable)";
    return res;
}

// ---- HostNetLink ----------------------------------------------------------------------------

HostNetLink::HostNetLink(HostLinkConfig config, std::unique_ptr<IPacketSocket> socket, const IWallClock& clock)
    : config_(std::move(config)), socket_(std::move(socket)), clock_(clock) {
    roomId_ = config_.secret.roomId();
    hostJoinToken_ = config_.secret.hostJoinToken();
    clientJoinToken_ = config_.secret.clientJoinToken();
    roomPsk_ = config_.secret.roomPsk();
}

HostNetLink::~HostNetLink() { close(); }

Status HostNetLink::start() {
    if (!socket_ || !socket_->isOpen()) return makeError(ErrorCode::InvalidArgument, "host needs an open socket");
    if (auto st = broadcast_.initHost(roomId_); !st) return st;
    (void)fillRandomBytes(challengeNonce_);

    const auto now = clock_.now();
    lastRelaySend_ = now - std::chrono::seconds{10};
    lastKeepAlive_ = now;
    lastRelayRecv_ = now;

    if (!config_.useRelay) {
        state_ = LinkState::Ready;
        return okStatus();
    }

    auto addrRes = resolveUdpAddress(config_.relayHost, config_.relayPort);
    if (!addrRes) {
        state_ = LinkState::Failed;
        lastError_ = addrRes.error().message;
        return addrRes.error();
    }
    relayAddr_ = addrRes.value();
    state_ = LinkState::ConnectingRelay;
    stepRelayRegistration(now);
    return okStatus();
}

void HostNetLink::close() {
    if (state_ == LinkState::Closed) return;
    if (config_.useRelay && state_ == LinkState::Ready && socket_ && socket_->isOpen()) {
        RelayHeader hdr{RelayPacketType::LeaveRoom, 0, roomId_, kHostPeerId, 0};
        std::vector<std::byte> wire;
        if (encodeRelayEnvelope(hdr, {}, wire).ok()) (void)socket_->sendTo(relayAddr_, wire);
    }
    peers_.clear();
    directAddrToPeer_.clear();
    if (socket_) socket_->close();
    state_ = LinkState::Closed;
}

InviteLink HostNetLink::inviteLink(std::string advertiseHost) const {
    InviteLink link;
    link.useRelay = config_.useRelay;
    if (config_.useRelay) {
        link.host = config_.relayHost;
        link.port = config_.relayPort;
    } else {
        link.host = advertiseHost.empty() ? localAddress().ip : std::move(advertiseHost);
        link.port = localAddress().port;
    }
    link.secret = config_.secret;
    return link;
}

void HostNetLink::stepRelayRegistration(std::chrono::steady_clock::time_point now) {
    if (!config_.useRelay || state_ != LinkState::ConnectingRelay) return;
    if (now - lastRelaySend_ < std::chrono::milliseconds{250}) return;
    lastRelaySend_ = now;

    std::vector<std::byte> wire;
    if (!hasRelayCookie_) {
        RelayHeader hdr{RelayPacketType::ChallengeRequest, 0, RoomId{}, 0, 0};
        const auto payload = makeChallengePayload(challengeNonce_);
        if (encodeRelayEnvelope(hdr, payload, wire).ok()) (void)socket_->sendTo(relayAddr_, wire);
    } else {
        RelayHeader hdr{RelayPacketType::CreateRoom, 0, roomId_, 0, 0};
        const auto payload =
            makeCreateRoomPayload(relayCookie_, hostJoinToken_, clientJoinToken_, config_.maxPeers);
        if (encodeRelayEnvelope(hdr, payload, wire).ok()) (void)socket_->sendTo(relayAddr_, wire);
    }
}

void HostNetLink::sendRawToPeer(const PeerEntry& peer, std::span<const std::byte> inner) {
    if (!socket_ || !socket_->isOpen()) return;
    if (config_.useRelay) {
        RelayHeader hdr{RelayPacketType::ForwardUnicast, 0, roomId_, kHostPeerId, peer.peerId};
        std::vector<std::byte> wire;
        if (encodeRelayEnvelope(hdr, inner, wire).ok()) (void)socket_->sendTo(relayAddr_, wire);
    } else {
        (void)socket_->sendTo(peer.directAddr, inner);
    }
}

Status HostNetLink::sendToPeer(PeerId peerId, const MatchMessage& msg) {
    const auto it = peers_.find(peerId);
    if (it == peers_.end() || !it->second.handshakeComplete)
        return makeError(ErrorCode::Disconnected, "peer not connected");

    std::vector<std::byte> encoded;
    if (auto st = encodeMatchMessage(msg, encoded); !st) return st;

    const auto now = clock_.now();
    if (isReliableMatchMessage(msg)) return it->second.rudp.sendReliable(encoded, now);
    return it->second.rudp.sendUnreliable(encoded);
}

Status HostNetLink::broadcastSnapshot(const MatchMessage& msg) {
    if (state_ != LinkState::Ready) return makeError(ErrorCode::Disconnected, "host link not ready");
    std::vector<std::byte> encoded;
    if (auto st = encodeMatchMessage(msg, encoded); !st) return st;

    std::vector<std::byte> sealed;
    if (auto st = broadcast_.seal(encoded, sealed); !st) return st;

    const auto inner = makeInnerFrame(kInnerBroadcast, sealed);
    if (inner.size() > kMaxRelayPayloadBytes)
        return makeError(ErrorCode::InvalidArgument, "broadcast snapshot exceeds MTU payload cap");

    if (config_.useRelay) {
        RelayHeader hdr{RelayPacketType::ForwardBroadcast, 0, roomId_, kHostPeerId, kBroadcastPeerId};
        std::vector<std::byte> wire;
        if (auto st = encodeRelayEnvelope(hdr, inner, wire); !st) return st;
        return socket_->sendTo(relayAddr_, wire);
    }
    for (const auto& [pid, peer] : peers_) {
        if (peer.handshakeComplete) (void)socket_->sendTo(peer.directAddr, inner);
    }
    return okStatus();
}

void HostNetLink::broadcastReliable(const MatchMessage& msg) {
    for (const auto& [pid, peer] : peers_) {
        if (peer.handshakeComplete) (void)sendToPeer(pid, msg);
    }
}

void HostNetLink::disconnectPeer(PeerId peerId, std::string /*reason*/) {
    const auto it = peers_.find(peerId);
    if (it == peers_.end()) return;
    if (!config_.useRelay) directAddrToPeer_.erase(it->second.directAddr);
    peers_.erase(it);
}

std::optional<LinkStats> HostNetLink::peerStats(PeerId peerId) const {
    const auto it = peers_.find(peerId);
    if (it == peers_.end()) return std::nullopt;
    return it->second.rudp.stats();
}

void HostNetLink::handleInnerPacket(PeerId peerId, const NetAddress& directFrom,
                                    std::span<const std::byte> inner, std::chrono::steady_clock::time_point now,
                                    std::vector<HostInboundEvent>& eventsOut) {
    if (inner.empty()) return;
    const std::uint8_t kind = std::to_integer<std::uint8_t>(inner[0]);
    const auto body = inner.subspan(1);

    if (kind == kInnerClientHello) {
        if (body.size() != PairwiseCipher::kHandshakeBytes) return;
        auto it = peers_.find(peerId);
        if (it == peers_.end()) {
            if (peers_.size() >= config_.maxPeers) return;
            PeerEntry entry;
            entry.peerId = peerId;
            entry.directAddr = directFrom;
            entry.rudp.reset(now);
            entry.lastSeen = now;
            auto hs = entry.cipher.beginHandshake(true, roomId_, roomPsk_);
            if (!hs) return;
            if (!entry.cipher.completeHandshake(body).ok()) return;
            entry.hostHello = hs.value();
            entry.hasHostHello = true;
            entry.handshakeComplete = true;
            if (!config_.useRelay) directAddrToPeer_[directFrom] = peerId;
            auto [inserted, _] = peers_.emplace(peerId, std::move(entry));
            sendRawToPeer(inserted->second, makeInnerFrame(kInnerHostHello, inserted->second.hostHello));
            eventsOut.push_back({HostInboundEvent::Kind::PeerConnected, peerId, {}, {}});
        } else if (it->second.hasHostHello) {
            // Retransmit host hello if client's first reply was lost in transit
            it->second.lastSeen = now;
            sendRawToPeer(it->second, makeInnerFrame(kInnerHostHello, it->second.hostHello));
        }
        return;
    }

    if (kind == kInnerPairwise) {
        auto it = peers_.find(peerId);
        if (it == peers_.end() || !it->second.handshakeComplete) return;
        std::vector<std::byte> plain;
        if (!it->second.cipher.open(body, plain).ok()) return;
        it->second.lastSeen = now;
        if (!it->second.rudp.onIncoming(plain, now).ok()) return;

        std::vector<std::byte> msgBytes;
        bool wasReliable = false;
        while (it->second.rudp.popReceived(msgBytes, wasReliable)) {
            auto decoded = decodeMatchMessage(msgBytes);
            if (decoded) {
                eventsOut.push_back({HostInboundEvent::Kind::Message, peerId, std::move(decoded).value(), {}});
            }
        }
    }
}

void HostNetLink::handleRelayPacket(const RelayPacketView& pkt, std::chrono::steady_clock::time_point now,
                                    std::vector<HostInboundEvent>& eventsOut) {
    switch (pkt.header.type) {
        case RelayPacketType::ChallengeResponse:
            if (pkt.payload.size() == 40 && std::memcmp(pkt.payload.data(), challengeNonce_.data(), 8) == 0) {
                std::memcpy(relayCookie_.data(), pkt.payload.data() + 8, 32);
                hasRelayCookie_ = true;
                lastRelaySend_ = now - std::chrono::seconds{1};
                stepRelayRegistration(now);
            }
            break;
        case RelayPacketType::CreateRoomAck:
            if (pkt.payload.size() >= 3) {
                const auto st = static_cast<RelayAckStatus>(std::to_integer<std::uint8_t>(pkt.payload[0]));
                if (st == RelayAckStatus::Ok) {
                    state_ = LinkState::Ready;
                    lastKeepAlive_ = now;
                    lastRelayRecv_ = now;
                } else if (st == RelayAckStatus::BadCookie) {
                    hasRelayCookie_ = false;
                } else {
                    state_ = LinkState::Failed;
                    lastError_ = "relay rejected CreateRoom (status " + std::to_string(static_cast<int>(st)) + ")";
                }
            }
            break;
        case RelayPacketType::ForwardUnicast:
            lastRelayRecv_ = now;
            if (pkt.header.roomId == roomId_ && pkt.header.senderPeerId >= 2) {
                handleInnerPacket(pkt.header.senderPeerId, NetAddress{}, pkt.payload, now, eventsOut);
            }
            break;
        case RelayPacketType::KeepAlive:
            if (pkt.header.roomId == roomId_) lastRelayRecv_ = now;
            break;
        case RelayPacketType::PeerDisconnected:
            if (pkt.header.roomId == roomId_ && pkt.payload.size() >= 3) {
                const PeerId deadId = readBe16(pkt.payload.data());
                if (deadId == kHostPeerId) {
                    // Relay no longer has our room (e.g. relay container restarted): re-register automatically!
                    hasRelayCookie_ = false;
                    state_ = LinkState::ConnectingRelay;
                    lastRelaySend_ = now - std::chrono::seconds{1};
                    stepRelayRegistration(now);
                } else if (peers_.erase(deadId) > 0) {
                    lastRelayRecv_ = now;
                    eventsOut.push_back({HostInboundEvent::Kind::PeerDisconnected, deadId, {}, "relay peer disconnected"});
                }
            }
            break;
        default:
            break;
    }
}

void HostNetLink::flushPeers(std::chrono::steady_clock::time_point now, std::vector<HostInboundEvent>& eventsOut) {
    std::vector<std::vector<std::byte>> outPackets;
    std::vector<PeerId> timedOut;

    for (auto& [pid, peer] : peers_) {
        if (now - peer.lastSeen > config_.peerTimeout) {
            timedOut.push_back(pid);
            continue;
        }
        outPackets.clear();
        peer.rudp.collectOutgoing(now, outPackets);
        for (const auto& pkt : outPackets) {
            std::vector<std::byte> sealed;
            if (peer.cipher.seal(pkt, sealed).ok()) {
                sendRawToPeer(peer, makeInnerFrame(kInnerPairwise, sealed));
            }
        }
    }

    for (PeerId pid : timedOut) {
        disconnectPeer(pid, "timeout");
        eventsOut.push_back({HostInboundEvent::Kind::PeerDisconnected, pid, {}, "peer timed out"});
    }
}

void HostNetLink::poll(std::vector<HostInboundEvent>& eventsOut) {
    if (!socket_ || !socket_->isOpen() || state_ == LinkState::Closed) return;
    const auto now = clock_.now();

    if (config_.useRelay) {
        if (state_ == LinkState::ConnectingRelay) stepRelayRegistration(now);
        if (state_ == LinkState::Ready) {
            if (now - lastRelayRecv_ > config_.relayKeepAliveTimeout) {
                // Relay stopped echoing KeepAlive (e.g. relay restarted or NAT rebinding dropped endpoint): re-create room!
                hasRelayCookie_ = false;
                state_ = LinkState::ConnectingRelay;
                lastRelaySend_ = now - std::chrono::seconds{1};
                stepRelayRegistration(now);
            } else if (now - lastKeepAlive_ >= std::chrono::seconds{3}) {
                lastKeepAlive_ = now;
                RelayHeader hdr{RelayPacketType::KeepAlive, 0, roomId_, kHostPeerId, 0};
                std::array<std::byte, 8> ts{};
                std::vector<std::byte> wire;
                if (encodeRelayEnvelope(hdr, ts, wire).ok()) (void)socket_->sendTo(relayAddr_, wire);
            }
        }
    }

    NetAddress from;
    std::vector<std::byte> rx;
    for (int budget = 0; budget < 512; ++budget) {
        auto got = socket_->tryReceive(from, rx);
        if (!got || !got.value()) break;

        if (config_.useRelay) {
            if (from != relayAddr_) continue;
            auto env = decodeRelayEnvelope(rx);
            if (env) handleRelayPacket(env.value(), now, eventsOut);
        } else {
            PeerId pid = kInvalidPeerId;
            if (const auto it = directAddrToPeer_.find(from); it != directAddrToPeer_.end()) {
                pid = it->second;
            } else {
                pid = nextDirectPeerId_++;
            }
            handleInnerPacket(pid, from, rx, now, eventsOut);
        }
    }

    flushPeers(now, eventsOut);
}

// ---- ClientNetLink --------------------------------------------------------------------------

ClientNetLink::ClientNetLink(ClientLinkConfig config, std::unique_ptr<IPacketSocket> socket, const IWallClock& clock)
    : config_(std::move(config)), socket_(std::move(socket)), clock_(clock) {
    roomId_ = config_.invite.secret.roomId();
    clientJoinToken_ = config_.invite.secret.clientJoinToken();
    roomPsk_ = config_.invite.secret.roomPsk();
}

ClientNetLink::~ClientNetLink() { close(); }

Status ClientNetLink::start() {
    if (!socket_ || !socket_->isOpen()) return makeError(ErrorCode::InvalidArgument, "client needs an open socket");
    auto addrRes = resolveUdpAddress(config_.invite.host, config_.invite.port);
    if (!addrRes) {
        state_ = LinkState::Failed;
        lastError_ = addrRes.error().message;
        return addrRes.error();
    }
    remoteAddr_ = addrRes.value();

    auto hs = cipher_.beginHandshake(false, roomId_, roomPsk_);
    if (!hs) return hs.error();
    clientHello_ = hs.value();
    (void)fillRandomBytes(challengeNonce_);

    const auto now = clock_.now();
    startedAt_ = now;
    lastStepSend_ = now - std::chrono::seconds{10};
    lastKeepAlive_ = now;
    lastRecv_ = now;
    rudp_.reset(now);

    relayJoined_ = !config_.invite.useRelay;
    state_ = LinkState::ConnectingRelay;
    stepHandshake(now);
    return okStatus();
}

void ClientNetLink::close() {
    if (state_ == LinkState::Closed) return;
    if (config_.invite.useRelay && relayJoined_ && socket_ && socket_->isOpen()) {
        RelayHeader hdr{RelayPacketType::LeaveRoom, 0, roomId_, localPeerId_, 0};
        std::vector<std::byte> wire;
        if (encodeRelayEnvelope(hdr, {}, wire).ok()) (void)socket_->sendTo(remoteAddr_, wire);
    }
    if (socket_) socket_->close();
    state_ = LinkState::Closed;
}

void ClientNetLink::enableBroadcastReceive(const Key32& broadcastKey, const Key32& hostSignPublicKey) {
    broadcast_.initClient(roomId_, broadcastKey, hostSignPublicKey);
}

void ClientNetLink::sendInnerToHost(std::span<const std::byte> inner) {
    if (!socket_ || !socket_->isOpen()) return;
    if (config_.invite.useRelay) {
        RelayHeader hdr{RelayPacketType::ForwardUnicast, 0, roomId_, localPeerId_, hostPeerId_};
        std::vector<std::byte> wire;
        if (encodeRelayEnvelope(hdr, inner, wire).ok()) (void)socket_->sendTo(remoteAddr_, wire);
    } else {
        (void)socket_->sendTo(remoteAddr_, inner);
    }
}

Status ClientNetLink::sendToHost(const MatchMessage& msg) {
    if (!e2eReady_ || state_ != LinkState::Ready)
        return makeError(ErrorCode::Disconnected, "client link not connected to host");

    std::vector<std::byte> encoded;
    if (auto st = encodeMatchMessage(msg, encoded); !st) return st;

    const auto now = clock_.now();
    if (isReliableMatchMessage(msg)) return rudp_.sendReliable(encoded, now);
    return rudp_.sendUnreliable(encoded);
}

void ClientNetLink::stepHandshake(std::chrono::steady_clock::time_point now) {
    if (state_ != LinkState::ConnectingRelay) return;
    if (now - lastStepSend_ < std::chrono::milliseconds{200}) return;
    lastStepSend_ = now;

    if (config_.invite.useRelay && !relayJoined_) {
        std::vector<std::byte> wire;
        if (!hasRelayCookie_) {
            RelayHeader hdr{RelayPacketType::ChallengeRequest, 0, RoomId{}, 0, 0};
            const auto payload = makeChallengePayload(challengeNonce_);
            if (encodeRelayEnvelope(hdr, payload, wire).ok()) (void)socket_->sendTo(remoteAddr_, wire);
        } else {
            RelayHeader hdr{RelayPacketType::JoinRoom, 0, roomId_, 0, 0};
            const auto payload = makeJoinRoomPayload(relayCookie_, clientJoinToken_);
            if (encodeRelayEnvelope(hdr, payload, wire).ok()) (void)socket_->sendTo(remoteAddr_, wire);
        }
        return;
    }

    if (!e2eReady_) {
        sendInnerToHost(makeInnerFrame(kInnerClientHello, clientHello_));
    }
}

void ClientNetLink::handleInnerPacket(std::span<const std::byte> inner, std::chrono::steady_clock::time_point now,
                                      std::vector<ClientInboundEvent>& eventsOut) {
    if (inner.empty()) return;
    const std::uint8_t kind = std::to_integer<std::uint8_t>(inner[0]);
    const auto body = inner.subspan(1);

    if (kind == kInnerHostHello) {
        if (!e2eReady_ && cipher_.completeHandshake(body).ok()) {
            e2eReady_ = true;
            state_ = LinkState::Ready;
            lastRecv_ = now;
            eventsOut.push_back({ClientInboundEvent::Kind::Connected, {}, {}});
        }
        return;
    }

    if (kind == kInnerPairwise) {
        if (!e2eReady_) return;
        std::vector<std::byte> plain;
        if (!cipher_.open(body, plain).ok()) return;
        lastRecv_ = now;
        if (!rudp_.onIncoming(plain, now).ok()) return;

        std::vector<std::byte> msgBytes;
        bool wasReliable = false;
        while (rudp_.popReceived(msgBytes, wasReliable)) {
            auto decoded = decodeMatchMessage(msgBytes);
            if (decoded) eventsOut.push_back({ClientInboundEvent::Kind::Message, std::move(decoded).value(), {}});
        }
        return;
    }

    if (kind == kInnerBroadcast) {
        if (!broadcast_.canOpen()) return;
        std::vector<std::byte> plain;
        if (!broadcast_.open(body, plain).ok()) return;
        lastRecv_ = now;
        auto decoded = decodeMatchMessage(plain);
        if (decoded) eventsOut.push_back({ClientInboundEvent::Kind::Message, std::move(decoded).value(), {}});
    }
}

void ClientNetLink::poll(std::vector<ClientInboundEvent>& eventsOut) {
    if (!socket_ || !socket_->isOpen() || state_ == LinkState::Closed || state_ == LinkState::Failed) return;
    const auto now = clock_.now();

    if (state_ == LinkState::ConnectingRelay) {
        if (now - startedAt_ > config_.connectTimeout) {
            state_ = LinkState::Failed;
            lastError_ = "connection timed out";
            eventsOut.push_back({ClientInboundEvent::Kind::Disconnected, {}, lastError_});
            return;
        }
        stepHandshake(now);
    }

    if (config_.invite.useRelay && relayJoined_ && now - lastKeepAlive_ >= std::chrono::seconds{3}) {
        lastKeepAlive_ = now;
        RelayHeader hdr{RelayPacketType::KeepAlive, 0, roomId_, localPeerId_, 0};
        std::array<std::byte, 8> ts{};
        std::vector<std::byte> wire;
        if (encodeRelayEnvelope(hdr, ts, wire).ok()) (void)socket_->sendTo(remoteAddr_, wire);
    }

    NetAddress from;
    std::vector<std::byte> rx;
    for (int budget = 0; budget < 512; ++budget) {
        auto got = socket_->tryReceive(from, rx);
        if (!got || !got.value()) break;
        if (from != remoteAddr_) continue;

        if (config_.invite.useRelay) {
            auto env = decodeRelayEnvelope(rx);
            if (!env) continue;
            const auto& pkt = env.value();
            switch (pkt.header.type) {
                case RelayPacketType::ChallengeResponse:
                    if (pkt.payload.size() == 40 &&
                        std::memcmp(pkt.payload.data(), challengeNonce_.data(), 8) == 0) {
                        std::memcpy(relayCookie_.data(), pkt.payload.data() + 8, 32);
                        hasRelayCookie_ = true;
                        lastStepSend_ = now - std::chrono::seconds{1};
                        stepHandshake(now);
                    }
                    break;
                case RelayPacketType::JoinRoomAck:
                    if (pkt.payload.size() >= 5) {
                        const auto st = static_cast<RelayAckStatus>(std::to_integer<std::uint8_t>(pkt.payload[0]));
                        if (st == RelayAckStatus::Ok) {
                            localPeerId_ = readBe16(pkt.payload.data() + 1);
                            hostPeerId_ = readBe16(pkt.payload.data() + 3);
                            relayJoined_ = true;
                            lastRecv_ = now;
                            lastStepSend_ = now - std::chrono::seconds{1};
                            stepHandshake(now);
                        } else if (st == RelayAckStatus::BadCookie) {
                            hasRelayCookie_ = false;
                        } else {
                            state_ = LinkState::Failed;
                            lastError_ = "relay rejected JoinRoom (status " + std::to_string(static_cast<int>(st)) + ")";
                            eventsOut.push_back({ClientInboundEvent::Kind::Disconnected, {}, lastError_});
                        }
                    }
                    break;
                case RelayPacketType::ForwardUnicast:
                case RelayPacketType::ForwardBroadcast:
                    if (pkt.header.roomId == roomId_) handleInnerPacket(pkt.payload, now, eventsOut);
                    break;
                case RelayPacketType::PeerDisconnected:
                    if (pkt.header.roomId == roomId_ && pkt.payload.size() >= 3) {
                        const PeerId deadId = readBe16(pkt.payload.data());
                        if (deadId == hostPeerId_) {
                            state_ = LinkState::Failed;
                            lastError_ = "host closed the room";
                            eventsOut.push_back({ClientInboundEvent::Kind::Disconnected, {}, lastError_});
                        }
                    }
                    break;
                case RelayPacketType::KeepAlive:
                    lastRecv_ = now;
                    break;
                default:
                    break;
            }
        } else {
            handleInnerPacket(rx, now, eventsOut);
        }
    }

    if (state_ == LinkState::Ready) {
        if (now - lastRecv_ > config_.idleTimeout) {
            state_ = LinkState::Failed;
            lastError_ = "host connection timed out";
            eventsOut.push_back({ClientInboundEvent::Kind::Disconnected, {}, lastError_});
            return;
        }
        std::vector<std::vector<std::byte>> outPackets;
        rudp_.collectOutgoing(now, outPackets);
        for (const auto& pkt : outPackets) {
            std::vector<std::byte> sealed;
            if (cipher_.seal(pkt, sealed).ok()) {
                sendInnerToHost(makeInnerFrame(kInnerPairwise, sealed));
            }
        }
    }
}

}  // namespace wpiemu::net
