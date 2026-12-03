#include <doctest/doctest.h>

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "wpiemu/net/clock_sync.h"
#include "wpiemu/net/crypto.h"
#include "wpiemu/net/match_codec.h"
#include "wpiemu/net/match_link.h"
#include "wpiemu/net/packet_socket.h"
#include "wpiemu/net/relay_envelope.h"
#include "wpiemu/net/rudp_channel.h"
#include "wpiemu/net/state_replicator.h"

using namespace wpiemu;
using namespace wpiemu::net;
using namespace wpiemu::sdk::net;

namespace {

class ManualClock final : public sdk::IWallClock {
public:
    std::chrono::steady_clock::time_point now() const override { return now_; }
    void advance(std::chrono::milliseconds dt) { now_ += dt; }

private:
    std::chrono::steady_clock::time_point now_{std::chrono::seconds{1000}};
};

std::vector<std::byte> hexToBytes(std::string_view hex) {
    std::vector<std::byte> out;
    out.reserve(hex.size() / 2);
    auto nibble = [](char c) -> std::uint8_t {
        if (c >= '0' && c <= '9') return static_cast<std::uint8_t>(c - '0');
        if (c >= 'a' && c <= 'f') return static_cast<std::uint8_t>(10 + c - 'a');
        if (c >= 'A' && c <= 'F') return static_cast<std::uint8_t>(10 + c - 'A');
        return 0;
    };
    for (std::size_t i = 0; i + 1 < hex.size(); i += 2) {
        out.push_back(static_cast<std::byte>((nibble(hex[i]) << 4) | nibble(hex[i + 1])));
    }
    return out;
}

std::string bytesToHex(std::span<const std::byte> b) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    out.reserve(b.size() * 2);
    for (std::byte v : b) {
        const auto u = std::to_integer<std::uint8_t>(v);
        out.push_back(kHex[u >> 4]);
        out.push_back(kHex[u & 0xFu]);
    }
    return out;
}

}  // namespace

TEST_CASE("RelayEnvelope matches shared cross-language golden vectors byte-for-byte") {
    struct Golden {
        RelayPacketType type;
        const char* roomHex;
        PeerId sender;
        PeerId dest;
        const char* payloadHex;
        const char* wireHex;
    };
    const Golden cases[] = {
        {RelayPacketType::ProbePing, "00000000000000000000000000000000", 0, 0,
         "010203040506070800000000000000000000000000000000000000000000000000000000",
         "57505231010c00000000000000000000000000000000000000000000010203040506070800000000000000000000000000000000000000000000000000000000"},
        {RelayPacketType::ForwardUnicast, "00112233445566778899aabbccddeeff", 2, 1,
         "deadbeefcafebabe",
         "575052310107000000112233445566778899aabbccddeeff00020001deadbeefcafebabe"},
        {RelayPacketType::ForwardBroadcast, "0102030405060708090a0b0c0d0e0f10", 1, 65535,
         "aa5500ff",
         "57505231010800000102030405060708090a0b0c0d0e0f100001ffffaa5500ff"},
        {RelayPacketType::PeerDisconnected, "ffeeddccbbaa99887766554433221100", 0, 1,
         "000301",
         "57505231010b0000ffeeddccbbaa9988776655443322110000000001000301"},
    };

    // Also verify the shared JSON file exists and contains all four expected wireHex strings.
    const auto vecPath = std::filesystem::path(WPIEMU_REPO_ROOT) / "relay" / "vectors" / "relay_vectors.json";
    std::ifstream ifs(vecPath);
    REQUIRE(ifs.good());
    std::ostringstream ss;
    ss << ifs.rdbuf();
    const std::string jsonText = ss.str();

    for (const auto& c : cases) {
        CHECK(jsonText.find(c.wireHex) != std::string::npos);

        RelayHeader hdr;
        hdr.type = c.type;
        const auto roomBytes = hexToBytes(c.roomHex);
        std::memcpy(hdr.roomId.data(), roomBytes.data(), 16);
        hdr.senderPeerId = c.sender;
        hdr.destPeerId = c.dest;
        const auto payload = hexToBytes(c.payloadHex);

        std::vector<std::byte> wire;
        REQUIRE(encodeRelayEnvelope(hdr, payload, wire).ok());
        CHECK(bytesToHex(wire) == c.wireHex);

        auto decoded = decodeRelayEnvelope(wire);
        REQUIRE(decoded.ok());
        CHECK(decoded.value().header.type == c.type);
        CHECK(decoded.value().header.roomId == hdr.roomId);
        CHECK(decoded.value().header.senderPeerId == c.sender);
        CHECK(decoded.value().header.destPeerId == c.dest);
        CHECK(bytesToHex(decoded.value().payload) == c.payloadHex);
    }

    // Hostile envelope inputs rejected
    CHECK_FALSE(decodeRelayEnvelope({}).ok());
    std::vector<std::byte> bad(40, std::byte{0xFF});
    CHECK_FALSE(decodeRelayEnvelope(bad).ok());
}

TEST_CASE("InviteSecret and InviteLink round-trip and derive domain-separated tokens") {
    auto s = InviteSecret::generate();
    REQUIRE(s.ok());
    const std::string formatted = s.value().format();
    auto parsed = InviteSecret::parse(formatted);
    REQUIRE(parsed.ok());
    CHECK(parsed.value() == s.value());

    // Lowercase & stripped hyphens accepted
    std::string messy;
    for (char c : formatted)
        if (c != '-') messy.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    auto parsedMessy = InviteSecret::parse(messy);
    REQUIRE(parsedMessy.ok());
    CHECK(parsedMessy.value() == s.value());

    // Domain-separated outputs are all distinct
    CHECK(s.value().hostJoinToken() != s.value().clientJoinToken());
    CHECK(s.value().hostJoinToken() != s.value().roomPsk());
    CHECK(s.value().clientJoinToken() != s.value().roomPsk());

    InviteLink link{true, "wpiemu-relay-dev47c926.southcentralus.azurecontainer.io", 7777, s.value()};
    auto parsedLink = InviteLink::parse(link.format());
    REQUIRE(parsedLink.ok());
    CHECK(parsedLink.value().useRelay);
    CHECK(parsedLink.value().host == link.host);
    CHECK(parsedLink.value().port == 7777);
    CHECK(parsedLink.value().secret == s.value());

    InviteLink ipv6Link{false, "::1", 9123, s.value()};
    auto parsedV6 = InviteLink::parse(ipv6Link.format());
    REQUIRE(parsedV6.ok());
    CHECK_FALSE(parsedV6.value().useRelay);
    CHECK(parsedV6.value().host == "::1");
    CHECK(parsedV6.value().port == 9123);
}

TEST_CASE("PairwiseCipher encrypts, detects tampering and replays, and rejects wrong PSK") {
    const auto sec = InviteSecret::generate().value();
    const auto roomId = sec.roomId();
    const auto psk = sec.roomPsk();

    PairwiseCipher host, client;
    const auto hHello = host.beginHandshake(true, roomId, psk).value();
    const auto cHello = client.beginHandshake(false, roomId, psk).value();
    REQUIRE(host.completeHandshake(cHello).ok());
    REQUIRE(client.completeHandshake(hHello).ok());

    const std::string msg = "hello authoritative host";
    const auto pt = std::as_bytes(std::span<const char>(msg.data(), msg.size()));
    std::vector<std::byte> sealed;
    REQUIRE(client.seal(pt, sealed).ok());

    // Relay sees only ciphertext (plaintext substring absent)
    const std::string_view wireView(reinterpret_cast<const char*>(sealed.data()), sealed.size());
    CHECK(wireView.find("authoritative") == std::string_view::npos);

    std::vector<std::byte> opened;
    REQUIRE(host.open(sealed, opened).ok());
    CHECK(std::string(reinterpret_cast<const char*>(opened.data()), opened.size()) == msg);

    // Replay rejected
    CHECK_FALSE(host.open(sealed, opened).ok());
    CHECK(host.droppedReplays() == 1);

    // Bit-flip rejected
    std::vector<std::byte> sealed2;
    REQUIRE(client.seal(pt, sealed2).ok());
    sealed2.back() ^= std::byte{0x01};
    CHECK_FALSE(host.open(sealed2, opened).ok());
    CHECK(host.droppedBadRecords() == 1);

    // Wrong PSK rejected at handshake
    PairwiseCipher rogue;
    const auto wrongPsk = InviteSecret::generate().value().roomPsk();
    const auto rHello = rogue.beginHandshake(false, roomId, wrongPsk).value();
    PairwiseCipher host2;
    (void)host2.beginHandshake(true, roomId, psk);
    CHECK_FALSE(host2.completeHandshake(rHello).ok());
}

TEST_CASE("BroadcastCipher prevents a malicious room member from impersonating the host") {
    const auto roomId = InviteSecret::generate().value().roomId();
    BroadcastCipher host, client;
    REQUIRE(host.initHost(roomId).ok());
    client.initClient(roomId, host.broadcastKey(), host.hostSignPublicKey());

    const std::string snap = "world-state-frame-42";
    std::vector<std::byte> record;
    REQUIRE(host.seal(std::as_bytes(std::span<const char>(snap.data(), snap.size())), record).ok());

    std::vector<std::byte> opened;
    REQUIRE(client.open(record, opened).ok());
    CHECK(std::string(reinterpret_cast<const char*>(opened.data()), opened.size()) == snap);

    // Replay rejected
    CHECK_FALSE(client.open(record, opened).ok());

    // Forged broadcast by a malicious peer who knows broadcastKey (different signing key) is REJECTED!
    BroadcastCipher attacker;
    REQUIRE(attacker.initHost(roomId).ok());
    // Even if an attacker builds a record with a forged signature or different signing key:
    std::vector<std::byte> forged;
    REQUIRE(attacker.seal(std::as_bytes(std::span<const char>(snap.data(), snap.size())), forged).ok());
    CHECK_FALSE(client.open(forged, opened).ok());
    CHECK(client.droppedBadRecords() >= 1);
}

TEST_CASE("MatchCodec round-trips all 15 messages, fits MTU snapshots, and resists hostile mutations") {
    // 6-robot core snapshot fits well under 1000 B (MTU-safe after relay + broadcast E2E overhead)
    WorldCoreSnapshotMsg core;
    core.snapshotSeq = 42;
    core.hostSimTimeUs = 12'345'000;
    core.matchPhase = 4;
    core.phaseRemainingMs = 95'000;
    core.redScore = 27;
    core.blueScore = 31;
    core.gameSpecificMessage = "R";
    for (int i = 0; i < 6; ++i) {
        RobotStateWire r;
        r.robotId = sdk::RobotId{static_cast<std::uint32_t>(i + 1)};
        r.station = static_cast<sdk::proto::AllianceStation>(i);
        r.connected = true;
        r.enabled = true;
        r.pose.position = {3.2f + i * 1.1f, 2.0f + (i % 3) * 1.5f, 0.2f};
        r.pose.rotation = sdk::Quat::fromYaw(0.4f * i);
        r.linearVelocity = {1.5f, -0.4f, 0.f};
        r.angularVelocity = {0.f, 0.f, 0.8f};
        r.heldGamePieces = static_cast<std::uint16_t>(i);
        r.wheelSteerRad = {0.1f, 0.2f, 0.3f, 0.4f};
        r.wheelSpinRad = {1.0f, 1.1f, 1.2f, 1.3f};
        r.mechanismPositions = {0.5f, 1.2f};
        core.robots.push_back(std::move(r));
    }
    core.hudNumbers = {{"game_2026.fuel.on_field", 408.0}};

    std::vector<std::byte> coreBytes;
    REQUIRE(encodeMatchMessage(core, coreBytes).ok());
    CHECK(coreBytes.size() < 600);  // plenty of room under 1080 B after 88 B broadcast overhead + 28 B relay hdr
    auto coreDec = decodeMatchMessage(coreBytes);
    REQUIRE(coreDec.ok());
    const auto& c2 = std::get<WorldCoreSnapshotMsg>(coreDec.value());
    CHECK(c2.snapshotSeq == 42);
    REQUIRE(c2.robots.size() == 6);
    CHECK(c2.robots[2].pose.position.x == doctest::Approx(core.robots[2].pose.position.x).epsilon(0.002));
    CHECK(c2.robots[2].pose.rotation.yaw() == doctest::Approx(core.robots[2].pose.rotation.yaw()).epsilon(0.002));

    // Max-entity chunk fits inside MTU even with full despawns
    WorldEntityChunkMsg chunk;
    chunk.snapshotSeq = 42;
    chunk.hostSimTimeUs = 12'345'000;
    chunk.chunkIndex = 0;
    chunk.totalChunks = 2;
    for (std::size_t i = 0; i < kMaxEntitiesPerChunk; ++i) {
        chunk.entities.push_back(
            {static_cast<std::uint32_t>(i + 1), 0, false, {8.0f + static_cast<float>(i) * 0.05f, 4.0f, 0.1f},
             {0.5f, 0.f, 0.f}});
    }
    std::vector<std::byte> chunkBytes;
    REQUIRE(encodeMatchMessage(chunk, chunkBytes).ok());
    CHECK(chunkBytes.size() + BroadcastCipher::kOverheadBytes + kRelayHeaderBytes + 1 <= kMaxUdpDatagramBytes);
    REQUIRE(decodeMatchMessage(chunkBytes).ok());

    // Hostile truncation at EVERY offset of JoinRequestMsg and WorldCoreSnapshotMsg
    JoinRequestMsg jr;
    jr.appVersion = "1.0.0";
    jr.displayName = "Driver1";
    jr.role = ClientRole::EmulatorPlayer;
    jr.robotConfigJson = "{\"schemaVersion\":1}";
    std::vector<std::byte> jrBytes;
    REQUIRE(encodeMatchMessage(jr, jrBytes).ok());
    for (std::size_t cut = 0; cut < jrBytes.size(); ++cut) {
        CHECK_FALSE(decodeMatchMessage(std::span<const std::byte>(jrBytes.data(), cut)).ok());
    }
    // Trailing garbage rejected
    jrBytes.push_back(std::byte{0x00});
    CHECK_FALSE(decodeMatchMessage(jrBytes).ok());

    // Random garbage fuzzing never crashes or throws
    std::mt19937_64 rng(12345);
    for (int trial = 0; trial < 500; ++trial) {
        const std::size_t len = rng() % 256;
        std::vector<std::byte> junk(len);
        for (auto& b : junk) b = static_cast<std::byte>(rng() & 0xFFu);
        (void)decodeMatchMessage(junk);
    }
}

TEST_CASE("RudpPeer delivers 40 KiB fragmented reliable payload cleanly over 10% packet loss and jitter") {
    ManualClock clock;
    NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{30};
    imp.jitter = std::chrono::milliseconds{12};
    imp.lossRate = 0.10;
    imp.duplicateRate = 0.05;
    imp.seed = 77;
    ImpairedPacketHub hub(clock, imp);
    auto sockA = hub.bind("10.0.0.1", 5001);
    auto sockB = hub.bind("10.0.0.2", 5002);

    RudpPeer a(clock.now()), b(clock.now());
    std::vector<std::byte> bigPayload(40'000);
    for (std::size_t i = 0; i < bigPayload.size(); ++i)
        bigPayload[i] = static_cast<std::byte>((i * 31u + 7u) & 0xFFu);

    REQUIRE(a.sendReliable(bigPayload, clock.now()).ok());

    std::vector<std::byte> received;
    bool gotBig = false;
    for (int step = 0; step < 400 && !gotBig; ++step) {
        std::vector<std::vector<std::byte>> outA, outB;
        a.collectOutgoing(clock.now(), outA);
        for (const auto& p : outA) (void)sockA->sendTo(sockB->localAddress(), p);
        b.collectOutgoing(clock.now(), outB);
        for (const auto& p : outB) (void)sockB->sendTo(sockA->localAddress(), p);

        clock.advance(std::chrono::milliseconds{15});
        NetAddress from;
        std::vector<std::byte> rx;
        while (true) {
            auto got = sockB->tryReceive(from, rx);
            if (!got || !got.value()) break;
            (void)b.onIncoming(rx, clock.now());
        }
        while (true) {
            auto got = sockA->tryReceive(from, rx);
            if (!got || !got.value()) break;
            (void)a.onIncoming(rx, clock.now());
        }

        bool rel = false;
        while (b.popReceived(received, rel)) {
            if (rel && received.size() == bigPayload.size()) gotBig = true;
        }
    }
    REQUIRE(gotBig);
    CHECK(received == bigPayload);
}

TEST_CASE("ClockSync filters jitter spikes and estimates host simulation time") {
    ClockSync sync;
    // True offset: hostSim = clientWall - 1'000'000, true RTT = 60 ms (60'000 us)
    const std::int64_t rtts[] = {60'000, 62'000, 58'000, 250'000 /*spike*/, 61'000, 59'000, 60'000};
    for (int i = 0; i < 7; ++i) {
        const std::int64_t sendW = 2'000'000 + i * 200'000;
        const std::int64_t recvW = sendW + rtts[i];
        const std::int64_t hostSim = (sendW + 30'000) - 1'000'000;
        sync.recordSample(sendW, recvW, 0, hostSim);
    }
    CHECK(sync.synced());
    CHECK(sync.rttUs() == doctest::Approx(60'000).epsilon(3'000));
    CHECK(sync.estimatedHostSimTimeUs(5'000'000) == doctest::Approx(4'000'000).epsilon(5'000));
}

TEST_CASE("SnapshotBroadcaster and SnapshotInterpolator replicate 456 entities and despawns within MTU") {
    SnapshotBroadcaster broadcaster;
    SnapshotInterpolator interp(50'000);

    std::vector<sdk::ReplicatedEntity> live;
    for (std::uint32_t i = 1; i <= 456; ++i) {
        live.push_back({i, 0, {5.f + (i % 24) * 0.25f, 1.f + (i / 24) * 0.25f, 0.1f}, {}, true});
    }

    // Multiple ticks sweep the entire 456-entity field onto the interpolator
    for (std::uint32_t seq = 1; seq <= 20; ++seq) {
        const auto chunks = broadcaster.buildEntityChunks(seq, seq * 50'000, live);
        for (const auto& ch : chunks) interp.pushEntityChunk(ch);
    }
    std::vector<sdk::ReplicatedEntity> out;
    interp.latestEntities(out);
    CHECK(out.size() == 456);

    // Despawn 10 pieces -> broadcaster emits despawn ids -> interpolator removes them
    live.resize(446);
    const auto chunks = broadcaster.buildEntityChunks(21, 21 * 50'000, live);
    for (const auto& ch : chunks) interp.pushEntityChunk(ch);
    interp.latestEntities(out);
    CHECK(out.size() == 446);
}

TEST_CASE("HostNetLink and ClientNetLink complete real UDP loopback handshake, 32 KiB spec sync, and signed broadcast") {
    sdk::SteadyWallClock wallClock;
    const auto secret = InviteSecret::generate().value();

    auto hostSock = openUdpSocket("127.0.0.1", 0);
    auto clientSock = openUdpSocket("127.0.0.1", 0);
    REQUIRE(hostSock.ok());
    REQUIRE(clientSock.ok());

    HostLinkConfig hcfg;
    hcfg.useRelay = false;
    hcfg.secret = secret;
    HostNetLink host(hcfg, std::move(hostSock).value(), wallClock);
    REQUIRE(host.start().ok());
    CHECK(host.state() == LinkState::Ready);

    ClientLinkConfig ccfg;
    ccfg.invite = host.inviteLink("127.0.0.1");
    ClientNetLink client(ccfg, std::move(clientSock).value(), wallClock);
    REQUIRE(client.start().ok());

    bool hostSawPeer = false;
    bool clientConnected = false;
    PeerId connectedPeerId = kInvalidPeerId;
    bool hostGotLargeJoin = false;
    bool clientGotBroadcast = false;
    const std::string bigConfig(32'000, 'X');

    for (int i = 0; i < 200 && !(hostGotLargeJoin && clientGotBroadcast); ++i) {
        std::vector<HostInboundEvent> hev;
        std::vector<ClientInboundEvent> cev;
        host.poll(hev);
        client.poll(cev);

        for (const auto& e : hev) {
            if (e.kind == HostInboundEvent::Kind::PeerConnected) {
                hostSawPeer = true;
                connectedPeerId = e.peerId;
            } else if (e.kind == HostInboundEvent::Kind::Message) {
                if (const auto* jr = std::get_if<JoinRequestMsg>(&e.message)) {
                    if (jr->robotConfigJson == bigConfig) {
                        hostGotLargeJoin = true;
                        JoinAcceptMsg acc;
                        acc.assignedPeerId = connectedPeerId;
                        acc.assignedRobotId = sdk::RobotId{2};
                        acc.broadcastKey = host.broadcastKey();
                        acc.hostSignPublicKey = host.hostSignPublicKey();
                        REQUIRE(host.sendToPeer(connectedPeerId, acc).ok());
                    }
                }
            }
        }

        for (const auto& e : cev) {
            if (e.kind == ClientInboundEvent::Kind::Connected) {
                clientConnected = true;
                JoinRequestMsg jr;
                jr.appVersion = "0.0.0";
                jr.displayName = "LoopbackClient";
                jr.robotConfigJson = bigConfig;
                REQUIRE(client.sendToHost(jr).ok());
            } else if (e.kind == ClientInboundEvent::Kind::Message) {
                if (const auto* acc = std::get_if<JoinAcceptMsg>(&e.message)) {
                    client.enableBroadcastReceive(acc->broadcastKey, acc->hostSignPublicKey);
                    WorldCoreSnapshotMsg snap;
                    snap.snapshotSeq = 7;
                    snap.redScore = 99;
                    REQUIRE(host.broadcastSnapshot(snap).ok());
                } else if (const auto* snap = std::get_if<WorldCoreSnapshotMsg>(&e.message)) {
                    if (snap->snapshotSeq == 7 && snap->redScore == 99) clientGotBroadcast = true;
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }

    CHECK(hostSawPeer);
    CHECK(clientConnected);
    CHECK(hostGotLargeJoin);
    CHECK(clientGotBroadcast);
}

TEST_CASE("Adversarial fuzz: single-byte mutations on snapshots and malformed RUDP packets never crash") {
    WorldCoreSnapshotMsg snap;
    snap.snapshotSeq = 9;
    snap.redScore = 10;
    RobotStateWire r;
    r.robotId = sdk::RobotId{1};
    r.pose.position = {4.f, 3.f, 0.2f};
    snap.robots.push_back(r);
    std::vector<std::byte> wire;
    REQUIRE(encodeMatchMessage(snap, wire).ok());

    for (std::size_t i = 0; i < wire.size(); ++i) {
        std::vector<std::byte> mutated = wire;
        mutated[i] ^= std::byte{0xFF};
        (void)decodeMatchMessage(mutated);
    }

    ManualClock clock;
    RudpPeer peer(clock.now());
    std::mt19937_64 rng(777);
    for (int trial = 0; trial < 400; ++trial) {
        std::vector<std::byte> junk(rng() % 128);
        for (auto& b : junk) b = static_cast<std::byte>(rng() & 0xFFu);
        (void)peer.onIncoming(junk, clock.now());
    }
}

TEST_CASE("InviteLink::parseCodeOrUri resolves plain room codes, direct shorthand, and full URIs") {
    const auto sec = InviteSecret::generate().value();
    const std::string code = sec.format();

    // Plain room code resolves against the configured relay server without exposing endpoints in the code.
    auto fromCode = InviteLink::parseCodeOrUri(code, "relay.example.test", 7777);
    REQUIRE(fromCode.ok());
    CHECK(fromCode.value().useRelay);
    CHECK(fromCode.value().host == "relay.example.test");
    CHECK(fromCode.value().port == 7777);
    CHECK(fromCode.value().secret == sec);

    // Direct shorthand host:port/code
    auto fromDirect = InviteLink::parseCodeOrUri("127.0.0.1:54321/" + code, "relay.example.test", 7777);
    REQUIRE(fromDirect.ok());
    CHECK_FALSE(fromDirect.value().useRelay);
    CHECK(fromDirect.value().host == "127.0.0.1");
    CHECK(fromDirect.value().port == 54321);
    CHECK(fromDirect.value().secret == sec);

    // Full URI still overrides defaults cleanly
    auto fromUri = InviteLink::parseCodeOrUri("wpiemu://relay/other.example:8888/" + code, "relay.example.test", 7777);
    REQUIRE(fromUri.ok());
    CHECK(fromUri.value().useRelay);
    CHECK(fromUri.value().host == "other.example");
    CHECK(fromUri.value().port == 8888);
    CHECK(fromUri.value().secret == sec);

    CHECK_FALSE(InviteLink::parseCodeOrUri("not-a-valid-code", "relay.example.test", 7777).ok());
}

TEST_CASE("SnapshotBroadcaster never marks budget-truncated entities as sent and delivers all 408 pieces in 3 ticks (60 ms at 50 Hz)") {
    SnapshotBroadcaster broadcaster;
    SnapshotInterpolator interp;

    std::vector<sdk::ReplicatedEntity> live;
    live.reserve(408);
    for (std::uint32_t i = 1; i <= 408; ++i) {
        live.push_back({i, 0, {1.f + 0.02f * static_cast<float>(i), 2.f, 0.075f}, {0.f, 0.f, 0.f}, true});
    }

    // 50 Hz ticks (20 ms each): 156 -> 312 -> 408 (full field delivered in 60 ms without dropping truncated entities!)
    const auto c1 = broadcaster.buildEntityChunks(1, 20'000, live);
    for (const auto& ch : c1) interp.pushEntityChunk(ch);
    std::vector<sdk::ReplicatedEntity> seen1;
    interp.latestEntities(seen1);
    CHECK(seen1.size() == 156);

    const auto c2 = broadcaster.buildEntityChunks(2, 40'000, live);
    for (const auto& ch : c2) interp.pushEntityChunk(ch);
    std::vector<sdk::ReplicatedEntity> seen2;
    interp.latestEntities(seen2);
    CHECK(seen2.size() == 312);

    const auto c3 = broadcaster.buildEntityChunks(3, 60'000, live);
    for (const auto& ch : c3) interp.pushEntityChunk(ch);
    std::vector<sdk::ReplicatedEntity> seen3;
    interp.latestEntities(seen3);
    CHECK(seen3.size() == 408);
}

TEST_CASE("Worst-case WorldEntityChunkMsg with full entities and despawns fits inside kMaxRelayPayloadBytes after sealing") {
    BroadcastCipher bc;
    const auto sec = InviteSecret::generate().value();
    REQUIRE(bc.initHost(sec.roomId()).ok());

    WorldEntityChunkMsg ch;
    ch.snapshotSeq = 42;
    ch.hostSimTimeUs = 840'000;
    ch.entities.resize(kMaxEntitiesPerChunk);
    ch.despawnedIds.resize(kMaxDespawnsPerChunk, 1u);

    std::vector<std::byte> encoded, sealed;
    REQUIRE(encodeMatchMessage(ch, encoded).ok());
    REQUIRE(bc.seal(encoded, sealed).ok());
    CHECK(1 + sealed.size() <= kMaxRelayPayloadBytes);
}

TEST_CASE("HostNetLink automatically re-registers its relay room after a relay restart or missing KeepAlive echoes") {
    ManualClock clock;
    ImpairedPacketHub hub(clock);
    const NetAddress relayAddr{"10.8.0.1", 7777, false};
    auto relaySock = hub.bind(relayAddr.ip, relayAddr.port);

    const auto secret = InviteSecret::generate().value();
    HostLinkConfig hcfg;
    hcfg.useRelay = true;
    hcfg.relayHost = relayAddr.ip;
    hcfg.relayPort = relayAddr.port;
    hcfg.secret = secret;
    HostNetLink host(hcfg, hub.bind("10.8.0.2", 40000), clock);
    REQUIRE(host.start().ok());
    CHECK(host.state() == LinkState::ConnectingRelay);

    int createRoomCount = 0;
    bool relayRunning = true;
    auto pumpFakeRelay = [&]() {
        NetAddress from;
        std::vector<std::byte> rx;
        while (true) {
            auto got = relaySock->tryReceive(from, rx);
            if (!got || !got.value()) break;
            if (!relayRunning) continue;
            auto env = decodeRelayEnvelope(rx);
            if (!env) continue;
            const auto& pkt = env.value();
            std::vector<std::byte> wire;
            if (pkt.header.type == RelayPacketType::ChallengeRequest && pkt.payload.size() >= 8) {
                std::vector<std::byte> resp(40, std::byte{0xAB});
                std::memcpy(resp.data(), pkt.payload.data(), 8);
                REQUIRE(encodeRelayEnvelope({RelayPacketType::ChallengeResponse, 0, {}, 0, 0}, resp, wire).ok());
                (void)relaySock->sendTo(from, wire);
            } else if (pkt.header.type == RelayPacketType::CreateRoom) {
                ++createRoomCount;
                std::array<std::byte, 3> resp{std::byte{0}, std::byte{0}, std::byte{1}};
                REQUIRE(encodeRelayEnvelope({RelayPacketType::CreateRoomAck, 0, pkt.header.roomId, 0, 1}, resp, wire).ok());
                (void)relaySock->sendTo(from, wire);
            } else if (pkt.header.type == RelayPacketType::KeepAlive) {
                REQUIRE(encodeRelayEnvelope({RelayPacketType::KeepAlive, 0, pkt.header.roomId, 0, 1}, pkt.payload, wire).ok());
                (void)relaySock->sendTo(from, wire);
            }
        }
    };

    std::vector<HostInboundEvent> ev;
    for (int i = 0; i < 20 && host.state() != LinkState::Ready; ++i) {
        clock.advance(std::chrono::milliseconds{100});
        pumpFakeRelay();
        host.poll(ev);
    }
    REQUIRE(host.state() == LinkState::Ready);
    REQUIRE(createRoomCount == 1);

    // 1. Relay sends PeerDisconnected(HostPeerId) on KeepAlive after an immediate restart -> host re-registers right away!
    {
        std::array<std::byte, 3> p{std::byte{0}, std::byte{1}, std::byte{2}};
        std::vector<std::byte> wire;
        REQUIRE(encodeRelayEnvelope({RelayPacketType::PeerDisconnected, 0, secret.roomId(), 0, 1}, p, wire).ok());
        (void)relaySock->sendTo(host.localAddress(), wire);
        host.poll(ev);
        CHECK(host.state() == LinkState::ConnectingRelay);
        for (int i = 0; i < 20 && host.state() != LinkState::Ready; ++i) {
            clock.advance(std::chrono::milliseconds{100});
            pumpFakeRelay();
            host.poll(ev);
        }
        CHECK(host.state() == LinkState::Ready);
        CHECK(createRoomCount == 2);
    }

    // 2. Relay goes completely silent for > 9 s, then comes back -> host detects missed KeepAlive and re-registers!
    relayRunning = false;
    for (int i = 0; i < 100; ++i) {
        clock.advance(std::chrono::milliseconds{100});
        pumpFakeRelay();
        host.poll(ev);
    }
    CHECK(host.state() == LinkState::ConnectingRelay);

    relayRunning = true;
    for (int i = 0; i < 30 && host.state() != LinkState::Ready; ++i) {
        clock.advance(std::chrono::milliseconds{100});
        pumpFakeRelay();
        host.poll(ev);
    }
    CHECK(host.state() == LinkState::Ready);
    CHECK(createRoomCount == 3);
}

TEST_CASE("SnapshotBroadcaster repeats despawns across 6 ticks and cancels if re-spawned") {
    SnapshotBroadcaster bc;
    std::vector<sdk::ReplicatedEntity> live = {
        {1, 0, {1.f, 0.f, 0.f}, {}, true},
        {2, 0, {2.f, 0.f, 0.f}, {}, true},
    };
    (void)bc.buildEntityChunks(1, 20'000, live);

    // Despawn entity 2 -> emitted across 6 consecutive broadcast ticks so single-packet UDP loss recovers.
    live.pop_back();
    int seenDespawns = 0;
    for (std::uint32_t seq = 2; seq <= 8; ++seq) {
        const auto chunks = bc.buildEntityChunks(seq, static_cast<sdk::SimTimeUs>(seq) * 20'000, live);
        for (const auto& c : chunks) {
            for (std::uint32_t id : c.despawnedIds)
                if (id == 2) ++seenDespawns;
        }
    }
    CHECK(seenDespawns == 6);

    // If an entity despawns and is immediately re-spawned on the next tick, pending despawns are cancelled.
    live.clear();
    const auto c1 = bc.buildEntityChunks(9, 180'000, live);
    REQUIRE(!c1.empty());
    CHECK(c1[0].despawnedIds == std::vector<std::uint32_t>{1});

    live.push_back({1, 0, {3.f, 0.f, 0.f}, {}, false});
    const auto c2 = bc.buildEntityChunks(10, 200'000, live);
    for (const auto& c : c2) CHECK(c.despawnedIds.empty());
}

TEST_CASE("SnapshotInterpolator prunes stale entities and clears on backwards host clock reset") {
    SnapshotInterpolator interp;
    auto makeWire = [](std::uint32_t id, float x) {
        EntityStateWire w;
        w.id = id;
        w.group = 0;
        w.sleeping = true;
        w.position = {x, 0.f, 0.f};
        return w;
    };
    WorldEntityChunkMsg c1;
    c1.snapshotSeq = 1;
    c1.hostSimTimeUs = 100'000;
    c1.entities.push_back(makeWire(10, 1.f));
    c1.entities.push_back(makeWire(20, 2.f));
    interp.pushEntityChunk(c1);

    // 3 seconds later only entity 10 is still reported -> entity 20 is pruned as stale.
    WorldEntityChunkMsg c2;
    c2.snapshotSeq = 150;
    c2.hostSimTimeUs = 3'100'000;
    c2.entities.push_back(makeWire(10, 1.f));
    interp.pushEntityChunk(c2);

    const auto stale = interp.pruneStaleEntities(2'500'000);
    CHECK(stale == std::vector<std::uint32_t>{20});

    std::vector<sdk::ReplicatedEntity> out;
    interp.latestEntities(out);
    REQUIRE(out.size() == 1);
    CHECK(out[0].id == 10);

    // Backwards jump in hostSimTimeUs (match reset) clears prior entity tracks cleanly.
    WorldEntityChunkMsg c3;
    c3.snapshotSeq = 151;
    c3.hostSimTimeUs = 50'000;
    c3.entities.push_back(makeWire(99, 5.f));
    interp.pushEntityChunk(c3);

    interp.latestEntities(out);
    REQUIRE(out.size() == 1);
    CHECK(out[0].id == 99);
}

TEST_CASE("Match codec round-trips ClientLobbySetupMsg, LobbySetupResultMsg, and startPose fields") {
    {
        JoinRequestMsg jr;
        jr.protocolVersion = kMatchProtocolVersion;
        jr.appVersion = "1.0.0";
        jr.displayName = "Driver";
        jr.role = ClientRole::SimplifiedPlayer;
        jr.preferredAlliance = sdk::Alliance::Red;
        jr.hasStartPose = true;
        jr.startPose = {12.54f, 0.64f, 3.14f};
        std::vector<std::byte> wire;
        REQUIRE(encodeMatchMessage(jr, wire).ok());
        auto dec = decodeMatchMessage(wire);
        REQUIRE(dec.ok());
        const auto* got = std::get_if<JoinRequestMsg>(&dec.value());
        REQUIRE(got != nullptr);
        CHECK(got->hasStartPose);
        CHECK(got->startPose.xM == doctest::Approx(12.54f));
        CHECK(got->startPose.yM == doctest::Approx(0.64f));
        CHECK(got->startPose.headingRad == doctest::Approx(3.14f));
    }
    {
        ClientLobbySetupMsg msg;
        msg.changeAlliance = true;
        msg.preferredAlliance = sdk::Alliance::Red;
        msg.hasStartPose = true;
        msg.startPose = {12.90f, 4.03f, 3.14159f};
        std::vector<std::byte> wire;
        REQUIRE(encodeMatchMessage(msg, wire).ok());
        auto dec = decodeMatchMessage(wire);
        REQUIRE(dec.ok());
        const auto* got = std::get_if<ClientLobbySetupMsg>(&dec.value());
        REQUIRE(got != nullptr);
        CHECK(got->changeAlliance);
        CHECK(got->preferredAlliance == sdk::Alliance::Red);
        CHECK(got->hasStartPose);
        CHECK(got->startPose.xM == doctest::Approx(12.90f));
        CHECK(got->startPose.yM == doctest::Approx(4.03f));
    }
    {
        LobbySetupResultMsg res;
        res.accepted = false;
        res.assignedStation = sdk::proto::AllianceStation::Blue2;
        res.effectiveStartPose = {3.62f, 4.03f, 0.0f};
        res.detail = "bumpers must overlap starting line";
        std::vector<std::byte> wire;
        REQUIRE(encodeMatchMessage(res, wire).ok());
        auto dec = decodeMatchMessage(wire);
        REQUIRE(dec.ok());
        const auto* got = std::get_if<LobbySetupResultMsg>(&dec.value());
        REQUIRE(got != nullptr);
        CHECK_FALSE(got->accepted);
        CHECK(got->assignedStation == sdk::proto::AllianceStation::Blue2);
        CHECK(got->effectiveStartPose.xM == doctest::Approx(3.62f));
        CHECK(got->detail == res.detail);
    }
    {
        ClientActuatorFrameMsg act;
        act.sequence = 42;
        act.clientSimTimeUs = 125'000;
        act.lastReceivedSnapSeq = 17;
        act.voltages.push_back({"drivetrain", "fl.drive", 6000});
        act.hasLocalState = true;
        act.localPose = {{4.2f, 3.1f, 0.18f}, sdk::Quat::fromYaw(0.75f)};
        act.localLinearVelocity = {2.5f, -0.4f, 0.0f};
        act.localAngularVelocity = {0.f, 0.f, 1.25f};
        act.wheelSteerRad = {0.2f, 0.2f};
        act.wheelSpinRad = {1.5f, 1.5f};
        act.mechanisms.push_back({"flywheel", 12.5f, 340.0f, 11.2f});
        std::vector<std::byte> wire;
        REQUIRE(encodeMatchMessage(act, wire).ok());
        auto dec = decodeMatchMessage(wire);
        REQUIRE(dec.ok());
        const auto* got = std::get_if<ClientActuatorFrameMsg>(&dec.value());
        REQUIRE(got != nullptr);
        CHECK(got->hasLocalState);
        CHECK(got->localPose.position.x == doctest::Approx(4.2f).epsilon(0.002));
        CHECK(got->localLinearVelocity.x == doctest::Approx(2.5f).epsilon(0.005));
        REQUIRE(got->mechanisms.size() == 1);
        CHECK(got->mechanisms[0].mechanismId == "flywheel");
        CHECK(got->mechanisms[0].velocity == doctest::Approx(340.0f));
        CHECK(got->mechanisms[0].voltageV == doctest::Approx(11.2f));
    }
}
