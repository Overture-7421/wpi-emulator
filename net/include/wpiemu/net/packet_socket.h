#pragma once

// Cross-platform non-blocking UDP socket abstraction (Windows Winsock2 / Linux POSIX)
// plus a deterministic in-memory ImpairedPacketHub driven by sdk::IWallClock for tests.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/core/interface.h"
#include "wpiemu/sdk/core/result.h"

namespace wpiemu::net {

struct NetAddress {
    std::string ip;          // canonical IPv4 or IPv6 literal ("127.0.0.1", "::1")
    std::uint16_t port = 0;
    bool ipv6 = false;

    bool valid() const { return !ip.empty() && port != 0; }
    std::string toString() const { return ipv6 ? ("[" + ip + "]:" + std::to_string(port)) : (ip + ":" + std::to_string(port)); }
    bool operator==(const NetAddress&) const = default;
    auto operator<=>(const NetAddress&) const = default;
};

// Resolves a hostname or IP literal + port via OS DNS (prefers IPv4, supports IPv6).
sdk::Result<NetAddress> resolveUdpAddress(std::string_view host, std::uint16_t port);

class IPacketSocket {
    WPIEMU_INTERFACE(IPacketSocket)
public:
    virtual NetAddress localAddress() const = 0;
    virtual sdk::Status sendTo(const NetAddress& dest, std::span<const std::byte> datagram) = 0;
    // Non-blocking receive: returns true if a datagram was read, false if none available.
    virtual sdk::Result<bool> tryReceive(NetAddress& from, std::vector<std::byte>& out) = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;
};

// Real OS UDP socket (non-blocking). Bind port 0 for an ephemeral port.
sdk::Result<std::unique_ptr<IPacketSocket>> openUdpSocket(std::string_view bindIp = "0.0.0.0",
                                                          std::uint16_t port = 0);

// Impairment profile for deterministic in-memory network tests.
struct NetworkImpairment {
    std::chrono::milliseconds oneWayLatency{0};
    std::chrono::milliseconds jitter{0};
    double lossRate = 0.0;        // 0.0..1.0
    double duplicateRate = 0.0;   // 0.0..1.0
    std::uint64_t seed = 1;
};

// Deterministic virtual UDP switch with seeded latency, jitter, packet loss, reordering, and duplication.
class ImpairedPacketHub {
public:
    explicit ImpairedPacketHub(const sdk::IWallClock& clock, NetworkImpairment impairment = {});

    std::unique_ptr<IPacketSocket> bind(std::string ip, std::uint16_t port);
    void setImpairment(NetworkImpairment impairment);
    void flush();  // moves due packets into peer inboxes at clock_.now()

    std::uint64_t totalSent() const;
    std::uint64_t totalDropped() const;

private:
    friend class VirtualSocket;
    struct InFlight {
        std::chrono::steady_clock::time_point deliverAt;
        NetAddress from;
        NetAddress to;
        std::vector<std::byte> bytes;
    };
    struct EndpointInbox {
        std::deque<std::pair<NetAddress, std::vector<std::byte>>> ready;
    };

    void enqueue(const NetAddress& from, const NetAddress& to, std::span<const std::byte> data);
    void unregister(const NetAddress& addr);
    bool popReady(const NetAddress& addr, NetAddress& from, std::vector<std::byte>& out);

    const sdk::IWallClock& clock_;
    mutable std::mutex mutex_;
    NetworkImpairment impairment_;
    std::mt19937_64 rng_;
    std::map<NetAddress, std::shared_ptr<EndpointInbox>> endpoints_;
    std::vector<InFlight> inFlight_;
    std::uint64_t totalSent_ = 0;
    std::uint64_t totalDropped_ = 0;
};

}  // namespace wpiemu::net
