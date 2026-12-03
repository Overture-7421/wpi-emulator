#pragma once

// Unified multiplayer link layer (relay-and-direct-link):
// Supports BOTH Direct UDP (host listens on IP:port) and Relayed UDP (host creates a room on
// the Azure .NET relay) behind the same HostNetLink / ClientNetLink interfaces.
// Every game byte is end-to-end encrypted (X25519+PSK -> XChaCha20-Poly1305 for unicast,
// XChaCha20-Poly1305 + EdDSA host signature for O(1) broadcast snapshots).

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "wpiemu/net/crypto.h"
#include "wpiemu/net/packet_socket.h"
#include "wpiemu/net/relay_envelope.h"
#include "wpiemu/net/rudp_channel.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/core/result.h"
#include "wpiemu/sdk/net/match_messages.h"

namespace wpiemu::net {

struct RelayProbeResult {
    bool reachable = false;
    double rttMs = 0.0;
    std::uint16_t activeRooms = 0;
    std::uint16_t activePeers = 0;
    std::uint8_t protocolVersion = 0;
    std::string error;
};

// Sends a padded ProbePing to a relay and waits up to `timeout` for ProbePong (UDP reachability check).
RelayProbeResult probeRelay(const std::string& host, std::uint16_t port,
                            std::chrono::milliseconds timeout = std::chrono::milliseconds{2000});

struct HostLinkConfig {
    bool useRelay = false;
    std::string relayHost;
    std::uint16_t relayPort = 7777;
    std::string bindIp = "0.0.0.0";
    std::uint16_t bindPort = 0;  // 0 = ephemeral
    InviteSecret secret;
    std::uint8_t maxPeers = static_cast<std::uint8_t>(sdk::net::kMaxPeersPerRoom);
    std::chrono::milliseconds peerTimeout{15000};
    std::chrono::milliseconds relayKeepAliveTimeout{9000};
};

struct HostInboundEvent {
    enum class Kind { PeerConnected, PeerDisconnected, Message };
    Kind kind = Kind::Message;
    sdk::net::PeerId peerId = sdk::net::kInvalidPeerId;
    sdk::net::MatchMessage message;
    std::string reason;
};

enum class LinkState { Idle, ConnectingRelay, Ready, Failed, Closed };

class HostNetLink {
public:
    HostNetLink(HostLinkConfig config, std::unique_ptr<IPacketSocket> socket, const sdk::IWallClock& clock);
    ~HostNetLink();

    sdk::Status start();
    void poll(std::vector<HostInboundEvent>& eventsOut);
    void close();

    sdk::Status sendToPeer(sdk::net::PeerId peerId, const sdk::net::MatchMessage& msg);
    // Sends a signed, encrypted broadcast message to all authenticated peers (O(1) via relay ForwardBroadcast).
    sdk::Status broadcastSnapshot(const sdk::net::MatchMessage& msg);
    // Sends a reliable control message to all authenticated peers over each peer's pairwise channel.
    void broadcastReliable(const sdk::net::MatchMessage& msg);
    void disconnectPeer(sdk::net::PeerId peerId, std::string reason = "disconnected");

    LinkState state() const { return state_; }
    const std::string& lastError() const { return lastError_; }
    NetAddress localAddress() const { return socket_ ? socket_->localAddress() : NetAddress{}; }
    const Key32& broadcastKey() const { return broadcast_.broadcastKey(); }
    const Key32& hostSignPublicKey() const { return broadcast_.hostSignPublicKey(); }
    std::optional<LinkStats> peerStats(sdk::net::PeerId peerId) const;
    InviteLink inviteLink(std::string advertiseHost = {}) const;

private:
    struct PeerEntry {
        sdk::net::PeerId peerId = sdk::net::kInvalidPeerId;
        NetAddress directAddr;  // direct mode only
        PairwiseCipher cipher;
        RudpPeer rudp;
        bool handshakeComplete = false;
        std::chrono::steady_clock::time_point lastSeen;
        std::array<std::byte, PairwiseCipher::kHandshakeBytes> hostHello{};
        bool hasHostHello = false;
    };

    void stepRelayRegistration(std::chrono::steady_clock::time_point now);
    void handleRelayPacket(const RelayPacketView& pkt, std::chrono::steady_clock::time_point now,
                           std::vector<HostInboundEvent>& eventsOut);
    void handleInnerPacket(sdk::net::PeerId peerId, const NetAddress& directFrom,
                           std::span<const std::byte> inner, std::chrono::steady_clock::time_point now,
                           std::vector<HostInboundEvent>& eventsOut);
    void sendRawToPeer(const PeerEntry& peer, std::span<const std::byte> inner);
    void flushPeers(std::chrono::steady_clock::time_point now, std::vector<HostInboundEvent>& eventsOut);

    HostLinkConfig config_;
    std::unique_ptr<IPacketSocket> socket_;
    const sdk::IWallClock& clock_;
    RoomId roomId_{};
    Token32 hostJoinToken_{};
    Token32 clientJoinToken_{};
    Key32 roomPsk_{};
    BroadcastCipher broadcast_;

    LinkState state_ = LinkState::Idle;
    std::string lastError_;

    // Relay registration state
    NetAddress relayAddr_;
    std::array<std::uint8_t, 8> challengeNonce_{};
    std::array<std::uint8_t, 32> relayCookie_{};
    bool hasRelayCookie_ = false;
    std::chrono::steady_clock::time_point lastRelaySend_{};
    std::chrono::steady_clock::time_point lastKeepAlive_{};
    std::chrono::steady_clock::time_point lastRelayRecv_{};

    sdk::net::PeerId nextDirectPeerId_ = 2;
    std::map<NetAddress, sdk::net::PeerId> directAddrToPeer_;
    std::map<sdk::net::PeerId, PeerEntry> peers_;
};

struct ClientLinkConfig {
    InviteLink invite;
    std::chrono::milliseconds connectTimeout{10000};
    std::chrono::milliseconds idleTimeout{15000};
};

struct ClientInboundEvent {
    enum class Kind { Connected, Disconnected, Message };
    Kind kind = Kind::Message;
    sdk::net::MatchMessage message;
    std::string reason;
};

class ClientNetLink {
public:
    ClientNetLink(ClientLinkConfig config, std::unique_ptr<IPacketSocket> socket, const sdk::IWallClock& clock);
    ~ClientNetLink();

    sdk::Status start();
    void poll(std::vector<ClientInboundEvent>& eventsOut);
    void close();

    sdk::Status sendToHost(const sdk::net::MatchMessage& msg);
    // Called once JoinAccept delivers the room broadcast key + EdDSA host public key.
    void enableBroadcastReceive(const Key32& broadcastKey, const Key32& hostSignPublicKey);

    LinkState state() const { return state_; }
    const std::string& lastError() const { return lastError_; }
    sdk::net::PeerId localPeerId() const { return localPeerId_; }
    const LinkStats& stats() const { return rudp_.stats(); }
    std::uint64_t droppedBroadcasts() const { return broadcast_.droppedBadRecords() + broadcast_.droppedReplays(); }

private:
    void stepHandshake(std::chrono::steady_clock::time_point now);
    void handleInnerPacket(std::span<const std::byte> inner, std::chrono::steady_clock::time_point now,
                           std::vector<ClientInboundEvent>& eventsOut);
    void sendInnerToHost(std::span<const std::byte> inner);

    ClientLinkConfig config_;
    std::unique_ptr<IPacketSocket> socket_;
    const sdk::IWallClock& clock_;
    RoomId roomId_{};
    Token32 clientJoinToken_{};
    Key32 roomPsk_{};

    NetAddress remoteAddr_;
    LinkState state_ = LinkState::Idle;
    std::string lastError_;

    // Relay join state
    std::array<std::uint8_t, 8> challengeNonce_{};
    std::array<std::uint8_t, 32> relayCookie_{};
    bool hasRelayCookie_ = false;
    bool relayJoined_ = false;
    sdk::net::PeerId localPeerId_ = sdk::net::kInvalidPeerId;
    sdk::net::PeerId hostPeerId_ = sdk::net::kHostPeerId;

    // E2E + RUDP state
    PairwiseCipher cipher_;
    BroadcastCipher broadcast_;
    RudpPeer rudp_;
    std::array<std::byte, PairwiseCipher::kHandshakeBytes> clientHello_{};
    bool e2eReady_ = false;
    std::chrono::steady_clock::time_point startedAt_{};
    std::chrono::steady_clock::time_point lastStepSend_{};
    std::chrono::steady_clock::time_point lastKeepAlive_{};
    std::chrono::steady_clock::time_point lastRecv_{};
};

}  // namespace wpiemu::net
