#include "wpiemu/net/packet_socket.h"

#include "wpiemu/net/relay_envelope.h"

#include <algorithm>
#include <cstring>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace wpiemu::net {
namespace {

#if defined(_WIN32)
struct WsaInit {
    bool ok = false;
    WsaInit() {
        WSADATA d{};
        ok = WSAStartup(MAKEWORD(2, 2), &d) == 0;
    }
    ~WsaInit() {
        if (ok) WSACleanup();
    }
};

bool ensureSocketsInit() {
    static WsaInit init;
    return init.ok;
}

using SocketHandle = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
void closeHandle(SocketHandle s) {
    if (s != kInvalidSocket) closesocket(s);
}
bool isWouldBlock() {
    const int e = WSAGetLastError();
    return e == WSAEWOULDBLOCK || e == WSAECONNRESET;
}
#else
bool ensureSocketsInit() { return true; }
using SocketHandle = int;
constexpr SocketHandle kInvalidSocket = -1;
void closeHandle(SocketHandle s) {
    if (s != kInvalidSocket) ::close(s);
}
bool isWouldBlock() { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR; }
#endif

bool toSockAddr(const NetAddress& addr, sockaddr_storage& ss, int& len) {
    std::memset(&ss, 0, sizeof(ss));
    if (addr.ipv6) {
        auto* sin6 = reinterpret_cast<sockaddr_in6*>(&ss);
        sin6->sin6_family = AF_INET6;
        sin6->sin6_port = htons(addr.port);
        if (inet_pton(AF_INET6, addr.ip.c_str(), &sin6->sin6_addr) != 1) return false;
        len = static_cast<int>(sizeof(sockaddr_in6));
        return true;
    }
    auto* sin = reinterpret_cast<sockaddr_in*>(&ss);
    sin->sin_family = AF_INET;
    sin->sin_port = htons(addr.port);
    if (inet_pton(AF_INET, addr.ip.c_str(), &sin->sin_addr) != 1) return false;
    len = static_cast<int>(sizeof(sockaddr_in));
    return true;
}

NetAddress fromSockAddr(const sockaddr_storage& ss) {
    NetAddress out;
    char buf[INET6_ADDRSTRLEN]{};
    if (ss.ss_family == AF_INET6) {
        const auto* sin6 = reinterpret_cast<const sockaddr_in6*>(&ss);
        if (inet_ntop(AF_INET6, &sin6->sin6_addr, buf, sizeof(buf)) != nullptr) out.ip = buf;
        out.port = ntohs(sin6->sin6_port);
        out.ipv6 = true;
    } else if (ss.ss_family == AF_INET) {
        const auto* sin = reinterpret_cast<const sockaddr_in*>(&ss);
        if (inet_ntop(AF_INET, &sin->sin_addr, buf, sizeof(buf)) != nullptr) out.ip = buf;
        out.port = ntohs(sin->sin_port);
        out.ipv6 = false;
    }
    return out;
}

class UdpSocket final : public IPacketSocket {
public:
    UdpSocket(SocketHandle sock, NetAddress local) : sock_(sock), local_(std::move(local)) {}
    ~UdpSocket() override { close(); }

    NetAddress localAddress() const override { return local_; }
    bool isOpen() const override { return sock_ != kInvalidSocket; }

    void close() override {
        if (sock_ != kInvalidSocket) {
            closeHandle(sock_);
            sock_ = kInvalidSocket;
        }
    }

    sdk::Status sendTo(const NetAddress& dest, std::span<const std::byte> datagram) override {
        if (sock_ == kInvalidSocket) return sdk::makeError(sdk::ErrorCode::Disconnected, "socket closed");
        if (datagram.size() > kMaxUdpDatagramBytes)
            return sdk::makeError(sdk::ErrorCode::InvalidArgument, "datagram exceeds MTU cap");
        sockaddr_storage ss{};
        int len = 0;
        if (!toSockAddr(dest, ss, len))
            return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invalid destination address");
        const auto sent = ::sendto(sock_, reinterpret_cast<const char*>(datagram.data()),
                                   static_cast<int>(datagram.size()), 0, reinterpret_cast<const sockaddr*>(&ss), len);
        if (sent < 0) return sdk::makeError(sdk::ErrorCode::IoError, "UDP sendto failed");
        return sdk::okStatus();
    }

    sdk::Result<bool> tryReceive(NetAddress& from, std::vector<std::byte>& out) override {
        if (sock_ == kInvalidSocket) return sdk::makeError(sdk::ErrorCode::Disconnected, "socket closed");
        std::byte buf[kMaxUdpDatagramBytes + 64];
        sockaddr_storage ss{};
        socklen_t slen = sizeof(ss);
        const auto n =
            ::recvfrom(sock_, reinterpret_cast<char*>(buf), static_cast<int>(sizeof(buf)), 0,
                       reinterpret_cast<sockaddr*>(&ss), &slen);
        if (n < 0) {
            if (isWouldBlock()) return false;
            return sdk::makeError(sdk::ErrorCode::IoError, "UDP recvfrom failed");
        }
        if (static_cast<std::size_t>(n) > kMaxUdpDatagramBytes) return false;  // drop oversized datagram
        from = fromSockAddr(ss);
        out.assign(buf, buf + n);
        return true;
    }

private:
    SocketHandle sock_ = kInvalidSocket;
    NetAddress local_;
};

}  // namespace

sdk::Result<NetAddress> resolveUdpAddress(std::string_view host, std::uint16_t port) {
    if (!ensureSocketsInit()) return sdk::makeError(sdk::ErrorCode::Internal, "socket initialization failed");
    if (host.empty() || port == 0)
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "host and port must be non-empty");

    const std::string hostStr(host);
    const std::string portStr = std::to_string(port);
    addrinfo hints{};
    hints.ai_socktype = SOCK_DGRAM;
    hints.ai_family = AF_UNSPEC;
    addrinfo* res = nullptr;
    if (getaddrinfo(hostStr.c_str(), portStr.c_str(), &hints, &res) != 0 || res == nullptr)
        return sdk::makeError(sdk::ErrorCode::NotFound, "could not resolve UDP host: " + hostStr);

    NetAddress chosen;
    for (addrinfo* cur = res; cur != nullptr; cur = cur->ai_next) {
        if (cur->ai_family == AF_INET) {
            sockaddr_storage ss{};
            std::memcpy(&ss, cur->ai_addr, cur->ai_addrlen);
            chosen = fromSockAddr(ss);
            break;
        }
    }
    if (!chosen.valid()) {
        for (addrinfo* cur = res; cur != nullptr; cur = cur->ai_next) {
            if (cur->ai_family == AF_INET6) {
                sockaddr_storage ss{};
                std::memcpy(&ss, cur->ai_addr, cur->ai_addrlen);
                chosen = fromSockAddr(ss);
                break;
            }
        }
    }
    freeaddrinfo(res);
    if (!chosen.valid()) return sdk::makeError(sdk::ErrorCode::NotFound, "no IPv4/IPv6 address for " + hostStr);
    return chosen;
}

sdk::Result<std::unique_ptr<IPacketSocket>> openUdpSocket(std::string_view bindIp, std::uint16_t port) {
    if (!ensureSocketsInit()) return sdk::makeError(sdk::ErrorCode::Internal, "socket initialization failed");

    const bool ipv6 = bindIp.find(':') != std::string_view::npos;
    const SocketHandle s = ::socket(ipv6 ? AF_INET6 : AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == kInvalidSocket) return sdk::makeError(sdk::ErrorCode::IoError, "failed to create UDP socket");

#if defined(_WIN32)
    u_long nonBlocking = 1;
    ioctlsocket(s, FIONBIO, &nonBlocking);
    // Prevent Windows WSAECONNRESET on unreachable ICMP responses to UDP peers.
    BOOL newBehavior = FALSE;
    DWORD bytesReturned = 0;
    constexpr DWORD kSioUdpConnReset = 0x9800000Cu;
    WSAIoctl(s, kSioUdpConnReset, &newBehavior, sizeof(newBehavior), nullptr, 0, &bytesReturned, nullptr, nullptr);
#else
    const int flags = fcntl(s, F_GETFL, 0);
    if (flags >= 0) fcntl(s, F_SETFL, flags | O_NONBLOCK);
#endif

    // Raise OS UDP send/receive buffers (best effort) to prevent burst drops on Windows defaults.
    constexpr int kSockBufBytes = 1024 * 1024;
    (void)::setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&kSockBufBytes), sizeof(kSockBufBytes));
    (void)::setsockopt(s, SOL_SOCKET, SO_SNDBUF, reinterpret_cast<const char*>(&kSockBufBytes), sizeof(kSockBufBytes));

    NetAddress req;
    req.ip = std::string(bindIp);
    req.port = port;
    req.ipv6 = ipv6;
    sockaddr_storage ss{};
    int slen = 0;
    if (!toSockAddr(req, ss, slen)) {
        closeHandle(s);
        return sdk::makeError(sdk::ErrorCode::InvalidArgument, "invalid bind IP address");
    }
    if (::bind(s, reinterpret_cast<const sockaddr*>(&ss), slen) != 0) {
        closeHandle(s);
        return sdk::makeError(sdk::ErrorCode::IoError, "failed to bind UDP socket");
    }

    sockaddr_storage actual{};
    socklen_t actualLen = sizeof(actual);
    if (::getsockname(s, reinterpret_cast<sockaddr*>(&actual), &actualLen) != 0) {
        closeHandle(s);
        return sdk::makeError(sdk::ErrorCode::IoError, "getsockname failed");
    }
    return std::unique_ptr<IPacketSocket>(std::make_unique<UdpSocket>(s, fromSockAddr(actual)));
}

// ---- ImpairedPacketHub ----------------------------------------------------------------------

class VirtualSocket final : public IPacketSocket {
public:
    VirtualSocket(ImpairedPacketHub& hub, NetAddress addr) : hub_(hub), addr_(std::move(addr)) {}
    ~VirtualSocket() override { close(); }

    NetAddress localAddress() const override { return addr_; }
    bool isOpen() const override { return open_; }

    void close() override {
        if (open_) {
            open_ = false;
            hub_.unregister(addr_);
        }
    }

    sdk::Status sendTo(const NetAddress& dest, std::span<const std::byte> datagram) override {
        if (!open_) return sdk::makeError(sdk::ErrorCode::Disconnected, "virtual socket closed");
        if (datagram.size() > kMaxUdpDatagramBytes)
            return sdk::makeError(sdk::ErrorCode::InvalidArgument, "datagram exceeds MTU cap");
        hub_.enqueue(addr_, dest, datagram);
        return sdk::okStatus();
    }

    sdk::Result<bool> tryReceive(NetAddress& from, std::vector<std::byte>& out) override {
        if (!open_) return sdk::makeError(sdk::ErrorCode::Disconnected, "virtual socket closed");
        hub_.flush();
        return hub_.popReady(addr_, from, out);
    }

private:
    ImpairedPacketHub& hub_;
    NetAddress addr_;
    bool open_ = true;
};

ImpairedPacketHub::ImpairedPacketHub(const sdk::IWallClock& clock, NetworkImpairment impairment)
    : clock_(clock), impairment_(impairment), rng_(impairment.seed) {}

std::unique_ptr<IPacketSocket> ImpairedPacketHub::bind(std::string ip, std::uint16_t port) {
    std::lock_guard lock(mutex_);
    NetAddress addr{std::move(ip), port, false};
    endpoints_[addr] = std::make_shared<EndpointInbox>();
    return std::make_unique<VirtualSocket>(*this, addr);
}

void ImpairedPacketHub::setImpairment(NetworkImpairment impairment) {
    std::lock_guard lock(mutex_);
    impairment_ = impairment;
    rng_.seed(impairment.seed);
}

void ImpairedPacketHub::enqueue(const NetAddress& from, const NetAddress& to, std::span<const std::byte> data) {
    std::lock_guard lock(mutex_);
    ++totalSent_;
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    if (impairment_.lossRate > 0.0 && u01(rng_) < impairment_.lossRate) {
        ++totalDropped_;
        return;
    }

    const auto now = clock_.now();
    auto computeDeliverAt = [&]() {
        auto delay = impairment_.oneWayLatency;
        if (impairment_.jitter.count() > 0) {
            std::uniform_int_distribution<long long> jd(-impairment_.jitter.count(), impairment_.jitter.count());
            const long long ms = std::max(0LL, delay.count() + jd(rng_));
            delay = std::chrono::milliseconds{ms};
        }
        return now + delay;
    };

    std::vector<std::byte> copy(data.begin(), data.end());
    inFlight_.push_back({computeDeliverAt(), from, to, copy});
    if (impairment_.duplicateRate > 0.0 && u01(rng_) < impairment_.duplicateRate) {
        inFlight_.push_back({computeDeliverAt(), from, to, std::move(copy)});
    }
}

void ImpairedPacketHub::flush() {
    std::lock_guard lock(mutex_);
    const auto now = clock_.now();
    std::size_t keep = 0;
    for (std::size_t i = 0; i < inFlight_.size(); ++i) {
        if (inFlight_[i].deliverAt <= now) {
            if (const auto it = endpoints_.find(inFlight_[i].to); it != endpoints_.end()) {
                it->second->ready.emplace_back(inFlight_[i].from, std::move(inFlight_[i].bytes));
            }
        } else {
            if (keep != i) inFlight_[keep] = std::move(inFlight_[i]);
            ++keep;
        }
    }
    inFlight_.resize(keep);
}

void ImpairedPacketHub::unregister(const NetAddress& addr) {
    std::lock_guard lock(mutex_);
    endpoints_.erase(addr);
}

bool ImpairedPacketHub::popReady(const NetAddress& addr, NetAddress& from, std::vector<std::byte>& out) {
    std::lock_guard lock(mutex_);
    const auto it = endpoints_.find(addr);
    if (it == endpoints_.end() || it->second->ready.empty()) return false;
    from = it->second->ready.front().first;
    out = std::move(it->second->ready.front().second);
    it->second->ready.pop_front();
    return true;
}

std::uint64_t ImpairedPacketHub::totalSent() const {
    std::lock_guard lock(mutex_);
    return totalSent_;
}

std::uint64_t ImpairedPacketHub::totalDropped() const {
    std::lock_guard lock(mutex_);
    return totalDropped_;
}

}  // namespace wpiemu::net
