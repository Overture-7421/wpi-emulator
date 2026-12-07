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
    CHECK(formatted.size() == 5);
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

TEST_CASE("MatchCodec round-trips v2 messages, fits MTU snapshots, and resists hostile mutations") {
    // 6-robot core snapshot (with 8 wheels + 12 mechanisms worst case!) fits comfortably under MTU
    WorldCoreSnapshotMsg core;
    core.snapshotSeq = 42;
    core.hostNetTimeUs = 12'345'000;
    core.matchSimTimeUs = 5'000'000;
    core.matchPhase = sdk::MatchPhase::Teleop;
    core.phaseRemainingMs = 95'000;
    core.poseEpoch = 3;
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

    std::vector<std::byte> coreBytes;
    REQUIRE(encodeMatchMessage(core, coreBytes).ok());
    CHECK(coreBytes.size() + BroadcastCipher::kOverheadBytes + kRelayHeaderBytes + 1 <= kMaxUdpDatagramBytes);
    CHECK(coreBytes.size() < 550);
    auto coreDec = decodeMatchMessage(coreBytes);
    REQUIRE(coreDec.ok());
    const auto& c2 = std::get<WorldCoreSnapshotMsg>(coreDec.value());
    CHECK(c2.snapshotSeq == 42);
    CHECK(c2.hostNetTimeUs == 12'345'000);
    CHECK(c2.poseEpoch == 3);
    REQUIRE(c2.robots.size() == 6);
    CHECK(c2.robots[2].pose.position.x == doctest::Approx(core.robots[2].pose.position.x).epsilon(0.002));
    CHECK(c2.robots[2].pose.rotation.yaw() == doctest::Approx(core.robots[2].pose.rotation.yaw()).epsilon(0.002));

    // Separate WorldHudUpdateMsg round-trips numbers, bools, and strings cleanly within MTU
    WorldHudUpdateMsg hud;
    hud.hostNetTimeUs = 12'345'000;
    hud.liveEntityCount = 408;
    hud.entries = {
        HudEntryWire::number("game_2026.fuel.on_field", 408.0),
        HudEntryWire::number("game_2026.score.red", 27.0),
        HudEntryWire::boolean("game_2026.hub.red.active", true),
        HudEntryWire::boolean("game_2026.hub.blue.active", false),
        HudEntryWire::string("game_2026.hub.red.status", "Active 0:25"),
        HudEntryWire::string("game_2026.hub.blue.status", "Inactive"),
        HudEntryWire::string("game_2026.match.phase", "SHIFT 1"),
    };
    std::vector<std::byte> hudBytes;
    REQUIRE(encodeMatchMessage(hud, hudBytes).ok());
    CHECK(hudBytes.size() + BroadcastCipher::kOverheadBytes + kRelayHeaderBytes + 1 <= kMaxUdpDatagramBytes);
    auto hudDec = decodeMatchMessage(hudBytes);
    REQUIRE(hudDec.ok());
    const auto& h2 = std::get<WorldHudUpdateMsg>(hudDec.value());
    CHECK(h2.liveEntityCount == 408);
    REQUIRE(h2.entries.size() == 7);
    CHECK(h2.entries[2].kind == HudWireKind::Bool);
    CHECK(h2.entries[2].boolValue == true);
    CHECK(h2.entries[4].kind == HudWireKind::String);
    CHECK(h2.entries[4].stringValue == "Active 0:25");
    CHECK(h2.entries[5].stringValue == "Inactive");

    // Max-entity chunk (60 entities) fits cleanly inside MTU
    WorldEntityChunkMsg chunk;
    chunk.snapshotSeq = 42;
    chunk.hostNetTimeUs = 12'345'000;
    chunk.chunkIndex = 0;
    chunk.totalChunks = 2;
    for (std::size_t i = 0; i < kMaxEntitiesPerChunk; ++i) {
        chunk.entities.push_back(
            {static_cast<std::uint32_t>(i + 1), 0, false, {8.0f + static_cast<float>(i) * 0.05f, 4.0f, 0.1f},
             {0.5f, 0.f, 0.f}, false, {}});
    }
    std::vector<std::byte> chunkBytes;
    REQUIRE(encodeMatchMessage(chunk, chunkBytes).ok());
    CHECK(chunkBytes.size() + BroadcastCipher::kOverheadBytes + kRelayHeaderBytes + 1 <= kMaxUdpDatagramBytes);
    REQUIRE(decodeMatchMessage(chunkBytes).ok());

    // Reliable EntityLifecycleMsg, RobotTeleportMsg, RobotRemovedMsg, and JoinAcceptMsg entityGroups round-trip
    {
        EntityLifecycleMsg lc;
        lc.hostNetTimeUs = 500'000;
        lc.resetAll = true;
        lc.spawns.push_back({10u, 1u, {5.f, 3.f, 0.2f}, {1.f, 0.f, 2.f}, false, {}});
        lc.despawnedIds = {2u, 3u};
        std::vector<std::byte> bytes;
        REQUIRE(encodeMatchMessage(lc, bytes).ok());
        auto dec = decodeMatchMessage(bytes);
        REQUIRE(dec.ok());
        const auto& got = std::get<EntityLifecycleMsg>(dec.value());
        CHECK(got.resetAll);
        REQUIRE(got.spawns.size() == 1);
        CHECK(got.spawns[0].group == 1u);
        CHECK(got.despawnedIds == std::vector<std::uint32_t>{2u, 3u});
    }
    {
        RobotTeleportMsg tp{sdk::RobotId{4}, 9u, {{3.5f, 2.2f, 0.2f}, sdk::Quat::fromYaw(1.1f)}};
        std::vector<std::byte> bytes;
        REQUIRE(encodeMatchMessage(tp, bytes).ok());
        auto dec = decodeMatchMessage(bytes);
        REQUIRE(dec.ok());
        CHECK(std::get<RobotTeleportMsg>(dec.value()).poseEpoch == 9u);
    }
    {
        RobotRemovedMsg rem{sdk::RobotId{5}};
        std::vector<std::byte> bytes;
        REQUIRE(encodeMatchMessage(rem, bytes).ok());
        auto dec = decodeMatchMessage(bytes);
        REQUIRE(dec.ok());
        CHECK(std::get<RobotRemovedMsg>(dec.value()).robotId == sdk::RobotId{5});
    }
    {
        JoinAcceptMsg acc;
        acc.assignedPeerId = 3;
        acc.assignedRobotId = sdk::RobotId{2};
        acc.hostNetTimeUs = 9'000'000;
        acc.poseEpoch = 4;
        acc.entityGroups.push_back({0u, "coral", "box", 0.1f, {0.15f, 0.05f, 0.05f}, "#ffffff", 0.05f, false});
        std::vector<std::byte> bytes;
        REQUIRE(encodeMatchMessage(acc, bytes).ok());
        auto dec = decodeMatchMessage(bytes);
        REQUIRE(dec.ok());
        const auto& got = std::get<JoinAcceptMsg>(dec.value());
        CHECK(got.hostNetTimeUs == 9'000'000);
        REQUIRE(got.entityGroups.size() == 1);
        CHECK(got.entityGroups[0].name == "coral");
        CHECK(got.entityGroups[0].shape == "box");
    }

    // Reject out-of-range MatchPhase bytes across RosterUpdate, MatchControl, and WorldCoreSnapshot
    {
        RosterUpdateMsg ros;
        ros.matchPhase = sdk::MatchPhase::Teleop;
        std::vector<std::byte> bytes;
        REQUIRE(encodeMatchMessage(ros, bytes).ok());
        // Layout: [0]=type, [1..2]=hostPeerId, [3]=spectatorsEnabled, [4]=matchPhase
        bytes[4] = static_cast<std::byte>(sdk::kMaxMatchPhaseValue + 1);
        CHECK_FALSE(decodeMatchMessage(bytes).ok());
    }
    {
        MatchControlMsg mc;
        mc.matchPhase = sdk::MatchPhase::Countdown;
        mc.scheduledNextPhase = sdk::MatchPhase::Auto;
        std::vector<std::byte> bytes;
        REQUIRE(encodeMatchMessage(mc, bytes).ok());
        // Layout: [0]=type, [1]=matchPhase, [2..9]=hostNetTimeUs, [10..17]=matchSimTimeUs,
        //         [18..25]=scheduledTransitionNetTimeUs, [26]=scheduledNextPhase
        std::vector<std::byte> badPhase = bytes;
        badPhase[1] = static_cast<std::byte>(99);
        CHECK_FALSE(decodeMatchMessage(badPhase).ok());
        std::vector<std::byte> badNext = bytes;
        badNext[26] = static_cast<std::byte>(sdk::kMaxMatchPhaseValue + 1);
        CHECK_FALSE(decodeMatchMessage(badNext).ok());
    }
    {
        std::vector<std::byte> badCore = coreBytes;
        // Layout: [0]=type, [1..4]=snapshotSeq, [5..12]=hostNetTimeUs, [13..20]=matchSimTimeUs, [21]=matchPhase
        badCore[21] = static_cast<std::byte>(255);
        CHECK_FALSE(decodeMatchMessage(badCore).ok());
    }

    // Hostile truncation at EVERY offset of JoinRequestMsg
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

TEST_CASE("RudpPeer delivers 6 concurrent 25 KiB payloads (150+ fragments) cleanly over 10% packet loss and jitter") {
    ManualClock clock;
    NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{55};  // 110 ms RTT
    imp.jitter = std::chrono::milliseconds{15};
    imp.lossRate = 0.10;
    imp.duplicateRate = 0.05;
    imp.seed = 77;
    ImpairedPacketHub hub(clock, imp);
    auto sockA = hub.bind("10.0.0.1", 5001);
    auto sockB = hub.bind("10.0.0.2", 5002);

    RudpPeer a(clock.now()), b(clock.now());
    std::vector<std::vector<std::byte>> sentPayloads;
    for (int m = 0; m < 6; ++m) {
        std::vector<std::byte> payload(25'000);
        for (std::size_t i = 0; i < payload.size(); ++i)
            payload[i] = static_cast<std::byte>(((i * 31u + static_cast<std::size_t>(m) * 17u) + 7u) & 0xFFu);
        // Queuing 150 fragments in one tick must NEVER fail with window-full error!
        REQUIRE(a.sendReliable(payload, clock.now()).ok());
        sentPayloads.push_back(std::move(payload));
    }

    std::vector<std::vector<std::byte>> received;
    for (int step = 0; step < 800 && received.size() < sentPayloads.size(); ++step) {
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

        std::vector<std::byte> msg;
        bool rel = false;
        while (b.popReceived(msg, rel)) {
            if (rel) received.push_back(std::move(msg));
        }
    }
    REQUIRE(received.size() == sentPayloads.size());
    for (std::size_t i = 0; i < sentPayloads.size(); ++i) CHECK(received[i] == sentPayloads[i]);
}

TEST_CASE("ClockSync filters jitter spikes, tracks monotonic net time, and adapts interpolation delay") {
    ClockSync sync;
    // True offset: hostNet = clientWall - 1'000'000, true RTT = 110 ms (110'000 us)
    const std::int64_t rtts[] = {110'000, 114'000, 106'000, 320'000 /*spike*/, 112'000, 108'000, 110'000};
    for (int i = 0; i < 7; ++i) {
        const std::int64_t sendW = 2'000'000 + i * 200'000;
        const std::int64_t recvW = sendW + rtts[i];
        const std::int64_t hostNet = (sendW + 55'000) - 1'000'000;
        sync.recordSample(sendW, recvW, 0, hostNet);
    }
    CHECK(sync.synced());
    CHECK(sync.rttUs() == doctest::Approx(110'000).epsilon(5'000));
    CHECK(sync.estimatedHostNetTimeUs(5'000'000) == doctest::Approx(4'000'000).epsilon(5'000));
    // Interpolation delay adapts to jitter, NOT bloated by base 110 ms RTT!
    CHECK(sync.recommendedInterpDelayUs() >= 40'000);
    CHECK(sync.recommendedInterpDelayUs() <= 65'000);
}

TEST_CASE("SnapshotBroadcaster and SnapshotInterpolator deliver reliable lifecycles, guaranteed sweeps, and parabolic arcs") {
    SnapshotBroadcaster broadcaster;
    SnapshotInterpolator interp(45'000);

    std::vector<sdk::ReplicatedEntity> live;
    for (std::uint32_t i = 1; i <= 456; ++i) {
        live.push_back({i, 0, {5.f + (i % 24) * 0.25f, 1.f + (i / 24) * 0.25f, 0.1f}, {}, true, {}});
    }

    // Initial full lifecycle delivers all 456 entities reliably in one message.
    const auto initLc = broadcaster.buildFullLifecycle(1'000'000, live, /*syncTracking=*/true);
    interp.applyLifecycle(initLc);
    CHECK(interp.entityCount() == 456);

    // Even when 220 entities are actively moving (> 180 chunk budget), reserved sleep sweep still refreshes idle pieces!
    for (std::uint32_t i = 0; i < 220; ++i) {
        live[i].sleeping = false;
        live[i].position.x += 0.05f;
        live[i].velocity = {2.f, 0.f, 0.f};
    }
    const auto batch = broadcaster.buildEntityUpdates(1, 1'020'000, live);
    CHECK_FALSE(batch.lifecycle.has_value());
    std::size_t sweptIdleCount = 0;
    for (const auto& ch : batch.chunks) {
        for (const auto& e : ch.entities) {
            if (e.sleeping) ++sweptIdleCount;
        }
        interp.pushEntityChunk(ch);
    }
    CHECK(sweptIdleCount >= 20);  // guaranteed sleeping-sweep reservation never starved!

    // Despawn 10 pieces -> reliable lifecycle delta removes them cleanly on the first update.
    live.resize(446);
    const auto batch2 = broadcaster.buildEntityUpdates(2, 1'040'000, live);
    REQUIRE(batch2.lifecycle.has_value());
    CHECK(batch2.lifecycle->despawnedIds.size() == 10);
    interp.applyLifecycle(*batch2.lifecycle);
    CHECK(interp.entityCount() == 446);

    // Cubic Hermite interpolation of an airborne projectile matches exact gravity parabola mid-flight!
    EntityLifecycleMsg shotLc;
    shotLc.hostNetTimeUs = 2'000'000;
    shotLc.resetAll = true;
    // Launched at t=0 from z=0.5 m with vz=+4.0 m/s; at t=0.1s: z = 0.5 + 0.4 - 0.5*9.81*0.01 = 0.85095, vz = 3.019
    shotLc.spawns.push_back({1u, 0u, {2.0f, 3.0f, 0.5f}, {5.0f, 0.f, 4.0f}, false, {}});
    interp.applyLifecycle(shotLc);
    WorldEntityChunkMsg nextCh;
    nextCh.snapshotSeq = 10;
    nextCh.hostNetTimeUs = 2'100'000;
    nextCh.entities.push_back({1u, 0u, false, {2.5f, 3.0f, 0.85095f}, {5.0f, 0.f, 3.019f}, false, {}});
    interp.pushEntityChunk(nextCh);

    std::vector<sdk::ReplicatedEntity> sampled;
    interp.sampleEntities(2'050'000, sampled);
    REQUIRE(sampled.size() == 1);
    const float exactMidZ = 0.5f + 4.0f * 0.05f - 0.5f * 9.81f * 0.05f * 0.05f;
    CHECK(sampled[0].position.x == doctest::Approx(2.25f).epsilon(0.005));
    CHECK(sampled[0].position.z == doctest::Approx(exactMidZ).epsilon(0.005));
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

TEST_CASE("Worst-case WorldEntityChunkMsg with 60 entities fits inside kMaxRelayPayloadBytes after sealing") {
    BroadcastCipher bc;
    const auto sec = InviteSecret::generate().value();
    REQUIRE(bc.initHost(sec.roomId()).ok());

    WorldEntityChunkMsg ch;
    ch.snapshotSeq = 42;
    ch.hostNetTimeUs = 840'000;
    ch.entities.resize(kMaxEntitiesPerChunk);

    std::vector<std::byte> encoded, sealed;
    REQUIRE(encodeMatchMessage(ch, encoded).ok());
    REQUIRE(bc.seal(encoded, sealed).ok());
    CHECK(1 + sealed.size() <= kMaxRelayPayloadBytes);
}

TEST_CASE("Oriented entities round-trip through codec, slerp in interpolator, and stay within MTU budget") {
    BroadcastCipher bc;
    const auto sec = InviteSecret::generate().value();
    REQUIRE(bc.initHost(sec.roomId()).ok());

    wpiemu::sdk::ReplicatedEntityGroupDesc g;
    g.group = 1;
    g.name = "cubes";
    g.shape = "box";
    g.oriented = true;
    std::vector<wpiemu::sdk::ReplicatedEntityGroupDesc> groups{g};

    SnapshotBroadcaster broadcaster;
    broadcaster.setEntityGroupDescs(groups);
    SnapshotInterpolator interp;
    interp.setEntityGroupDescs(groups);

    std::vector<wpiemu::sdk::ReplicatedEntity> live;
    for (std::uint32_t i = 1; i <= 55; ++i) {
        live.push_back({i, 1, {static_cast<float>(i) * 0.2f, 2.f, 0.2f}, {0.f, 0.f, 0.f}, false,
                        wpiemu::sdk::Quat::fromAxisAngle({0.f, 1.f, 0.f}, 0.25f)});
    }
    const auto full = broadcaster.buildFullLifecycle(1'000'000, live, true);
    interp.applyLifecycle(full);

    for (auto& e : live) e.orientation = wpiemu::sdk::Quat::fromAxisAngle({0.f, 1.f, 0.f}, 0.75f);
    const auto batch = broadcaster.buildEntityUpdates(1, 1'100'000, live);
    REQUIRE(batch.chunks.size() >= 2);
    for (const auto& ch : batch.chunks) {
        std::vector<std::byte> encoded, sealed;
        REQUIRE(encodeMatchMessage(ch, encoded).ok());
        REQUIRE(bc.seal(encoded, sealed).ok());
        CHECK(1 + sealed.size() <= kMaxRelayPayloadBytes);
        auto dec = decodeMatchMessage(encoded);
        REQUIRE(dec.ok());
        interp.pushEntityChunk(std::get<WorldEntityChunkMsg>(dec.value()));
    }

    std::vector<wpiemu::sdk::ReplicatedEntity> sampled;
    interp.sampleEntities(1'050'000, sampled);
    REQUIRE(!sampled.empty());
    CHECK(sampled[0].orientation.toEuler().pitchRad == doctest::Approx(0.5f).epsilon(0.03f));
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

TEST_CASE("Match codec round-trips ClientLobbySetupMsg, LobbySetupResultMsg, OwnerRobotStateMsg, and startPose fields") {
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
        OwnerRobotStateMsg owner;
        owner.sequence = 42;
        owner.poseEpoch = 3;
        owner.clientNetTimeUs = 1'125'000;
        owner.pose = {{4.2f, 3.1f, 0.18f}, sdk::Quat::fromYaw(0.75f)};
        owner.linearVelocity = {2.5f, -0.4f, 0.0f};
        owner.angularVelocity = {0.f, 0.f, 1.25f};
        owner.wheelSteerRad = {0.2f, 0.2f};
        owner.wheelSpinRad = {1.5f, 1.5f};
        owner.mechanisms.push_back({"flywheel", 12.5f, 340.0f, 11.2f});
        std::vector<std::byte> wire;
        REQUIRE(encodeMatchMessage(owner, wire).ok());
        auto dec = decodeMatchMessage(wire);
        REQUIRE(dec.ok());
        const auto* got = std::get_if<OwnerRobotStateMsg>(&dec.value());
        REQUIRE(got != nullptr);
        CHECK(got->poseEpoch == 3);
        CHECK(got->clientNetTimeUs == 1'125'000);
        CHECK(got->pose.position.x == doctest::Approx(4.2f).epsilon(0.002));
        CHECK(got->linearVelocity.x == doctest::Approx(2.5f).epsilon(0.005));
        REQUIRE(got->mechanisms.size() == 1);
        CHECK(got->mechanisms[0].mechanismId == "flywheel");
        CHECK(got->mechanisms[0].velocity == doctest::Approx(340.0f));
        CHECK(got->mechanisms[0].voltageV == doctest::Approx(11.2f));
    }
}
