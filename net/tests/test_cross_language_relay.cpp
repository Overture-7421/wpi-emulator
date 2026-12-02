#include <doctest/doctest.h>

#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include "wpiemu/net/crypto.h"
#include "wpiemu/net/match_link.h"
#include "wpiemu/net/packet_socket.h"
#include "wpiemu/sdk/core/environment.h"

using namespace wpiemu;
using namespace wpiemu::net;
using namespace wpiemu::sdk::net;

TEST_CASE("Cross-language interop: C++ HostNetLink + 2 ClientNetLinks communicate through live .NET relay") {
    const auto portEnv = sdk::readEnvironment("WPIEMU_TEST_RELAY_PORT");
    if (!portEnv || portEnv->empty()) {
        MESSAGE("Skipping live .NET relay interop test (set WPIEMU_TEST_RELAY_PORT to enable)");
        return;
    }
    const auto relayPort = static_cast<std::uint16_t>(std::atoi(portEnv->c_str()));
    REQUIRE(relayPort > 0);

    // 1. C++ UDP probe hits live .NET relay
    const auto probe = probeRelay("127.0.0.1", relayPort, std::chrono::milliseconds{3000});
    REQUIRE_MESSAGE(probe.reachable, probe.error);
    CHECK(probe.protocolVersion == kRelayProtocolVersion);

    // 2. Host creates room through .NET relay; 2 clients join via InviteLink and exchange E2E traffic + broadcast
    sdk::SteadyWallClock clock;
    const auto secret = InviteSecret::generate().value();

    HostLinkConfig hcfg;
    hcfg.useRelay = true;
    hcfg.relayHost = "127.0.0.1";
    hcfg.relayPort = relayPort;
    hcfg.secret = secret;
    HostNetLink host(hcfg, openUdpSocket("127.0.0.1", 0).value(), clock);
    REQUIRE(host.start().ok());

    // Wait for relay CreateRoomAck
    for (int i = 0; i < 200 && host.state() != LinkState::Ready; ++i) {
        std::vector<HostInboundEvent> ev;
        host.poll(ev);
        std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }
    REQUIRE(host.state() == LinkState::Ready);

    const InviteLink invite = host.inviteLink();
    ClientLinkConfig ccfg;
    ccfg.invite = invite;
    ClientNetLink c1(ccfg, openUdpSocket("127.0.0.1", 0).value(), clock);
    ClientNetLink c2(ccfg, openUdpSocket("127.0.0.1", 0).value(), clock);
    REQUIRE(c1.start().ok());
    REQUIRE(c2.start().ok());

    const std::string bigSpec(24'000, 'R');
    int hostJoinedCount = 0;
    bool c1GotSnap = false;
    bool c2GotSnap = false;
    bool broadcastSent = false;

    for (int i = 0; i < 400 && !(c1GotSnap && c2GotSnap); ++i) {
        std::vector<HostInboundEvent> hev;
        std::vector<ClientInboundEvent> ev1, ev2;
        host.poll(hev);
        c1.poll(ev1);
        c2.poll(ev2);

        for (const auto& e : hev) {
            if (e.kind == HostInboundEvent::Kind::Message) {
                if (const auto* jr = std::get_if<JoinRequestMsg>(&e.message)) {
                    if (jr->robotConfigJson == bigSpec) {
                        ++hostJoinedCount;
                        JoinAcceptMsg acc;
                        acc.assignedPeerId = e.peerId;
                        acc.assignedRobotId = sdk::RobotId{static_cast<std::uint32_t>(hostJoinedCount + 1)};
                        acc.broadcastKey = host.broadcastKey();
                        acc.hostSignPublicKey = host.hostSignPublicKey();
                        REQUIRE(host.sendToPeer(e.peerId, acc).ok());
                    }
                }
            }
        }

        auto handleClient = [&](ClientNetLink& cl, const std::vector<ClientInboundEvent>& evs, bool& gotSnap) {
            for (const auto& e : evs) {
                if (e.kind == ClientInboundEvent::Kind::Connected) {
                    JoinRequestMsg jr;
                    jr.appVersion = "0.0.0";
                    jr.displayName = "InteropClient";
                    jr.robotConfigJson = bigSpec;
                    REQUIRE(cl.sendToHost(jr).ok());
                } else if (e.kind == ClientInboundEvent::Kind::Message) {
                    if (const auto* acc = std::get_if<JoinAcceptMsg>(&e.message)) {
                        cl.enableBroadcastReceive(acc->broadcastKey, acc->hostSignPublicKey);
                    } else if (const auto* snap = std::get_if<WorldCoreSnapshotMsg>(&e.message)) {
                        if (snap->snapshotSeq == 123 && snap->blueScore == 77) gotSnap = true;
                    }
                }
            }
        };
        handleClient(c1, ev1, c1GotSnap);
        handleClient(c2, ev2, c2GotSnap);

        if (hostJoinedCount == 2 && !broadcastSent && i > 20) {
            WorldCoreSnapshotMsg snap;
            snap.snapshotSeq = 123;
            snap.blueScore = 77;
            REQUIRE(host.broadcastSnapshot(snap).ok());
            broadcastSent = true;
        } else if (broadcastSent && (i % 15) == 0) {
            WorldCoreSnapshotMsg snap;
            snap.snapshotSeq = 123;
            snap.blueScore = 77;
            (void)host.broadcastSnapshot(snap);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds{5});
    }

    CHECK(hostJoinedCount == 2);
    CHECK(c1GotSnap);
    CHECK(c2GotSnap);
}
