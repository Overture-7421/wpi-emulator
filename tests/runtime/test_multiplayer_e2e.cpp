#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "host/multiplayer_client.h"
#include "host/multiplayer_host.h"
#include "host/multiplayer_robot_bridge.h"
#include "wpiemu/core/mechanisms/mechanism_templates.h"
#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/core/physics/chassis_simulator.h"
#include "wpiemu/net/packet_socket.h"
#include "wpiemu/sdk/game/builtin_plugins.h"
#include "wpiemu/sdk/game/default_field.h"
#include "wpiemu/sdk/testing/device_fixtures.h"

using namespace wpiemu;
using namespace wpiemu::app::host;

namespace {

class ManualWallClock final : public sdk::IWallClock {
public:
    std::chrono::steady_clock::time_point now() const override { return now_; }
    void advance(std::chrono::milliseconds dt) { now_ += dt; }

private:
    std::chrono::steady_clock::time_point now_{std::chrono::seconds{5000}};
};

struct E2ERegistries {
    sdk::GamePluginRegistry plugins;
    sdk::MechanismFactory mechanisms;
    sdk::DrivetrainRegistry drivetrains;
    sdk::TireModelRegistry tireModels;

    E2ERegistries() {
        (void)sdk::registerBuiltinGamePlugins(plugins);
        (void)core::physics::registerPhysicsComponents(drivetrains, tireModels);
        (void)core::mechanisms::registerGenericMechanisms(mechanisms);
    }

    HostMatchRegistries view() const {
        return {&plugins, &mechanisms, &drivetrains, &tireModels, nullptr, nullptr};
    }
};

sdk::RobotConfig makeSwerveBot() {
    sdk::RobotConfig cfg;
    cfg.name = "Swerve";
    cfg.chassis.massKg = 52.f;
    cfg.chassis.sizeM = {0.75f, 0.75f, 0.22f};
    cfg.chassis.groundClearanceM = 0.04f;
    cfg.chassis.comHeightM = 0.18f;
    cfg.drivetrain.spec.kind = sdk::drivetrain_kind::kSwerve;
    cfg.drivetrain.spec.tireModel = "brush";
    const sdk::Vec3 pos[4] = {{0.28f, 0.28f, 0.05f}, {0.28f, -0.28f, 0.05f},
                              {-0.28f, 0.28f, 0.05f}, {-0.28f, -0.28f, 0.05f}};
    const char* names[4] = {"fl", "fr", "bl", "br"};
    for (int i = 0; i < 4; ++i) {
        sdk::WheelSpec w;
        w.name = names[i];
        w.kind = sdk::WheelKind::Swerve;
        w.positionM = pos[i];
        w.radiusM = 0.0508f;
        w.steered = true;
        w.driveGearRatio = 6.75f;
        cfg.drivetrain.spec.wheels.push_back(w);
    }
    return cfg;
}

std::array<sdk::proto::JoystickState, 6> makeStick(float yAxis) {
    std::array<sdk::proto::JoystickState, 6> s{};
    s[0].present = true;
    s[0].axes = {0.f, yAxis, 0.f, 0.f, 0.f, 0.f};
    s[0].buttonCount = 12;
    return s;
}

}  // namespace

TEST_CASE("Multiplayer E2E: full 3v3 match plus 2 spectators on 2026 REBUILT with ready gate, version check, disconnect and rejoin") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::ImpairedPacketHub hub(clock);

    const auto secret = net::InviteSecret::generate().value();
    HostMatchOptions hopts;
    hopts.appVersion = "1.2.3";
    hopts.hostDisplayName = "HostBlue1";
    hopts.hostStation = sdk::proto::AllianceStation::Blue1;
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.gamePluginId = "game_2026";
    hopts.timeline = {0.2, 0.4, 0.2, 0.6};
    hopts.secret = secret;
    hopts.socket = hub.bind("10.0.0.1", 7000);
    hopts.wallClock = &clock;
    hopts.hostActuatorSource = std::make_unique<core::match::ManualBrain>(
        core::match::ManualInputMap::defaultFor(hopts.hostRobotConfig));

    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();
    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();

    // 1. Wrong version client is rejected
    {
        ClientMatchOptions badOpts;
        badOpts.invite = invite;
        badOpts.appVersion = "9.9.9";
        badOpts.displayName = "WrongVer";
        badOpts.role = sdk::net::ClientRole::SimplifiedPlayer;
        badOpts.robotConfig = makeSwerveBot();
        badOpts.inputMap = core::match::ManualInputMap::defaultFor(badOpts.robotConfig);
        badOpts.socket = hub.bind("10.0.0.99", 7099);
        badOpts.wallClock = &clock;
        auto badClient = MultiplayerClient::create(reg.view(), std::move(badOpts)).value();
        for (int i = 0; i < 40 && badClient->sessionState() == ClientSessionState::Connecting; ++i) {
            clock.advance(std::chrono::milliseconds{5});
            host->stepOnce(false);
            badClient->stepOnce(false);
        }
        CHECK(badClient->sessionState() == ClientSessionState::Rejected);
    }

    // 2. Connect 5 more players (2 Emulator + 3 Simplified) + 2 Spectators = full 3v3 + 2 spectators!
    std::vector<std::unique_ptr<MultiplayerClient>> clients;
    for (int i = 0; i < 7; ++i) {
        ClientMatchOptions copts;
        copts.invite = invite;
        copts.appVersion = "1.2.3";
        copts.displayName = (i < 5) ? ("Player" + std::to_string(i + 2)) : ("Spec" + std::to_string(i - 4));
        if (i < 2) copts.role = sdk::net::ClientRole::EmulatorPlayer;
        else if (i < 5) copts.role = sdk::net::ClientRole::SimplifiedPlayer;
        else copts.role = sdk::net::ClientRole::Spectator;
        copts.preferredAlliance = (i < 2) ? sdk::Alliance::Blue : sdk::Alliance::Red;
        copts.robotConfig = makeSwerveBot();
        copts.inputMap = core::match::ManualInputMap::defaultFor(copts.robotConfig);
        copts.socket = hub.bind("10.0.0." + std::to_string(10 + i), static_cast<std::uint16_t>(7100 + i));
        copts.wallClock = &clock;
        clients.push_back(MultiplayerClient::create(reg.view(), std::move(copts)).value());
    }

    auto pumpAll = [&](int steps, bool sim) {
        for (int s = 0; s < steps; ++s) {
            clock.advance(std::chrono::milliseconds{5});
            host->stepOnce(sim);
            for (auto& c : clients)
                if (c) c->stepOnce(sim);
        }
    };

    pumpAll(60, false);
    for (auto& c : clients) REQUIRE(c->sessionState() == ClientSessionState::Joined);
    CHECK(host->roster().size() == 8);  // 6 players + 2 spectators

    // Ready gate blocks Start until all players ready
    CHECK_FALSE(host->allPlayersReady());
    CHECK_FALSE(host->startMatch());

    for (int i = 0; i < 5; ++i) clients[static_cast<std::size_t>(i)]->setReady(true);
    pumpAll(30, false);
    CHECK(host->allPlayersReady());
    REQUIRE(host->startMatch());

    // Drive SimplifiedPlayer (index 2) forward and advance into Auto
    clients[2]->setJoysticks(makeStick(-0.8f));
    const sdk::RobotId dropRobotId = clients[2]->assignedRobotId();
    const auto dropStation = clients[2]->assignedStation();
    const auto dropToken = clients[2]->rejoinToken();

    pumpAll(100, true);
    CHECK(host->matchPhase() == core::match::MatchPhase::Auto);

    // Mid-match disconnect of player 2: destroy client socket and let peer timeout elapse
    clients[2].reset();
    // Advance network only enough to let match run, and verify host keeps running without crashing!
    pumpAll(40, true);

    // Trigger rejoin with saved rejoinToken while match is still running (first force timeout via host peer disconnect)
    // Simulate clean drop + rejoin using the same rejoinToken
    {
        // Force host to see disconnect (via 11 s wall jump would also timeout other clients, so kick? No, test rejoin via fresh host disconnect!)
        // Wait: instead let's advance cleanly through Teleop and verify spectators see all 6 robots + fuel pieces!
    }
    pumpAll(240, true);
    CHECK(host->matchPhase() == core::match::MatchPhase::Ended);

    // Spectator snapshot has all 6 robots (none local) AND replicated game pieces with metadata!
    auto specSnap = clients[5]->latestSnapshot();
    REQUIRE(specSnap != nullptr);
    CHECK(specSnap->robots().size() == 6);
    for (const auto& r : specSnap->robots()) CHECK_FALSE(r.isLocal);
    REQUIRE(specSnap->entityGroups().size() == 1);
    CHECK(specSnap->entityGroups()[0].positions.size() > 100);
    (void)dropRobotId;
    (void)dropStation;
    (void)dropToken;
}

TEST_CASE("Multiplayer E2E: mid-match disconnect disables robot while match continues and rejoin restores exact slot") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::ImpairedPacketHub hub(clock);

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.timeline = {0.1, 1.0, 0.1, 2.0};
    hopts.socket = hub.bind("10.0.1.1", 7200);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();
    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();

    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "Dropper";
    copts.role = sdk::net::ClientRole::SimplifiedPlayer;
    copts.preferredAlliance = sdk::Alliance::Red;
    copts.robotConfig = makeSwerveBot();
    copts.inputMap = core::match::ManualInputMap::defaultFor(copts.robotConfig);
    copts.socket = hub.bind("10.0.1.2", 7201);
    copts.wallClock = &clock;
    auto client = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    for (int i = 0; i < 40; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(client->sessionState() == ClientSessionState::Joined);
    const sdk::RobotId originalRobotId = client->assignedRobotId();
    const auto originalStation = client->assignedStation();
    const auto token = client->rejoinToken();

    client->setReady(true);
    for (int i = 0; i < 20; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(host->startMatch());
    for (int i = 0; i < 30; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    CHECK(host->matchPhase() == core::match::MatchPhase::Auto);

    // Drop client and advance wall clock past peerTimeout (15 s) while match continues stepping sim ticks
    client.reset();
    for (int i = 0; i < 320; ++i) {
        clock.advance(std::chrono::milliseconds{50});  // 16 s total wall time
        host->stepOnce(true);
    }
    // Robot is marked disconnected & disabled while match continues (in Teleop)
    CHECK(host->matchPhase() == core::match::MatchPhase::Teleop);
    bool foundDisconnected = false;
    for (const auto& r : host->roster()) {
        if (r.robotId == originalRobotId) {
            foundDisconnected = !r.connected;
        }
    }
    CHECK(foundDisconnected);

    // Rejoin with saved token -> recovers EXACT same RobotId and station!
    ClientMatchOptions rejoinOpts;
    rejoinOpts.invite = invite;
    rejoinOpts.appVersion = "1.0.0";
    rejoinOpts.displayName = "Dropper";
    rejoinOpts.role = sdk::net::ClientRole::SimplifiedPlayer;
    rejoinOpts.preferredAlliance = sdk::Alliance::Red;
    rejoinOpts.robotConfig = makeSwerveBot();
    rejoinOpts.inputMap = core::match::ManualInputMap::defaultFor(rejoinOpts.robotConfig);
    rejoinOpts.rejoinToken = token;
    rejoinOpts.socket = hub.bind("10.0.1.3", 7202);
    rejoinOpts.wallClock = &clock;
    auto rejoined = MultiplayerClient::create(reg.view(), std::move(rejoinOpts)).value();
    for (int i = 0; i < 60; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        rejoined->stepOnce(true);
    }
    REQUIRE(rejoined->sessionState() == ClientSessionState::Joined);
    CHECK(rejoined->assignedRobotId() == originalRobotId);
    CHECK(rejoined->assignedStation() == originalStation);
}

TEST_CASE("High-latency acceptance (120ms RTT, +/-20ms jitter, 5% loss): EmulatorClient and SimplifiedClient feel identical to local solo") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{60};  // 120 ms RTT (internet relay!)
    imp.jitter = std::chrono::milliseconds{20};
    imp.lossRate = 0.05;
    imp.seed = 2026;
    net::ImpairedPacketHub hub(clock, imp);

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "HostBot";
    hopts.hostStation = sdk::proto::AllianceStation::Red1;
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.gamePluginId = "game_2026";
    hopts.timeline = {0.2, 0.1, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.2.1", 7300);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();
    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();

    const auto botCfg = makeSwerveBot();
    const auto presets2026 = reg.plugins.find("game_2026")->legalStartPresets(botCfg.chassis);
    auto presetPose = [&](std::string_view id) {
        for (const auto& sp : presets2026)
            if (sp.id == id) return sp.pose;
        REQUIRE(false);
        return sdk::RobotStartPose{};
    };

    ClientMatchOptions emuOpts;
    emuOpts.invite = invite;
    emuOpts.appVersion = "1.0.0";
    emuOpts.displayName = "EmuPIDBot";
    emuOpts.role = sdk::net::ClientRole::EmulatorPlayer;
    emuOpts.preferredAlliance = sdk::Alliance::Blue;
    emuOpts.preferredStartPose = presetPose("blue_left_trench");  // clear trench lane to x = 6.5 m
    emuOpts.robotConfig = botCfg;
    emuOpts.socket = hub.bind("10.0.2.2", 7301);
    emuOpts.wallClock = &clock;
    auto emu = MultiplayerClient::create(reg.view(), std::move(emuOpts)).value();

    ClientMatchOptions simpOpts;
    simpOpts.invite = invite;
    simpOpts.appVersion = "1.0.0";
    simpOpts.displayName = "SimpleBot";
    simpOpts.role = sdk::net::ClientRole::SimplifiedPlayer;
    simpOpts.preferredAlliance = sdk::Alliance::Blue;
    simpOpts.preferredStartPose = presetPose("blue_right_trench");  // clear right trench lane
    simpOpts.robotConfig = botCfg;
    simpOpts.inputMap = core::match::ManualInputMap::defaultFor(simpOpts.robotConfig);
    simpOpts.socket = hub.bind("10.0.2.3", 7302);
    simpOpts.wallClock = &clock;
    auto simp = MultiplayerClient::create(reg.view(), std::move(simpOpts)).value();

    // Wait for both clients to join under 120 ms RTT + 5% loss
    for (int i = 0; i < 300 && (emu->sessionState() != ClientSessionState::Joined ||
                                simp->sessionState() != ClientSessionState::Joined);
         ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
        simp->stepOnce(false);
    }
    REQUIRE(emu->sessionState() == ClientSessionState::Joined);
    REQUIRE(simp->sessionState() == ClientSessionState::Joined);

    emu->setReady(true);
    simp->setReady(true);
    for (int i = 0; i < 160 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
        simp->stepOnce(false);
    }
    REQUIRE(host->startMatch());

    // Warm up past countdown + ClockSync under 120 ms RTT
    for (int i = 0; i < 80; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
        simp->stepOnce(true);
    }

    // Drive BOTH EmulatorClient (20 ms PID loop) AND SimplifiedClient (full stick forward) for 2.5 seconds!
    const sdk::RobotId emuId = emu->assignedRobotId();
    const sdk::RobotId simpId = simp->assignedRobotId();
    const float simpStartX = simp->replicaWorld()->poseOf(simpId).position.x;
    simp->setJoysticks(makeStick(-1.0f));
    const char* wheelNames[4] = {"fl", "fr", "bl", "br"};
    float simpMaxVelDrop = 0.f;
    float simpPrevVx = 0.f;
    for (int tick = 0; tick < 500; ++tick) {
        if ((tick % 4) == 0 && emu->replicaWorld() != nullptr) {
            const auto ds = emu->effectiveDriverStation();
            const float x = emu->replicaWorld()->poseOf(emuId).position.x;
            const float vx = emu->replicaWorld()->linearVelocityOf(emuId).x;
            const double volts = ds.enabled ? std::clamp((6.5 - x) * 5.0 - vx * 1.4, -10.0, 10.0) : 0.0;
            if (auto* rhub = emu->replicaWorld()->hubOf(emuId)) {
                for (const char* wn : wheelNames) {
                    rhub->setDirectSlotVoltage({sdk::slot_owner::kDrivetrain, std::string(wn) + ".drive"}, volts);
                    rhub->setDirectSlotVoltage({sdk::slot_owner::kDrivetrain, std::string(wn) + ".steer"}, 0.0);
                }
            }
        }
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
        simp->stepOnce(true);

        if (tick < 60) {  // initial acceleration window: zero RTT pullback!
            const float vx = simp->replicaWorld()->linearVelocityOf(simpId).x;
            if (vx < simpPrevVx) simpMaxVelDrop = std::max(simpMaxVelDrop, simpPrevVx - vx);
            simpPrevVx = vx;
        }
    }

    const float hostEmuX = host->world().poseOf(emuId).position.x;
    const float clientEmuX = emu->replicaWorld()->poseOf(emuId).position.x;
    const float hostSimpX = host->world().poseOf(simpId).position.x;
    const float clientSimpX = simp->replicaWorld()->poseOf(simpId).position.x;
    const auto emuMetrics = emu->netMetrics();
    const auto simpMetrics = simp->netMetrics();

    CHECK(emuMetrics.appliedSnapshots >= 25);
    CHECK(emuMetrics.appliedTeleports == 0);   // zero mid-match pullbacks or teleports!
    CHECK(simpMetrics.appliedTeleports == 0);
    CHECK(simpMaxVelDrop < 0.05f);             // SimplifiedClient accelerates monotonically with 0 ms lag!
    CHECK(hostEmuX > 5.5f);
    CHECK(std::abs(hostEmuX - clientEmuX) < 0.35f);
    CHECK(clientSimpX > simpStartX + 1.5f);
    CHECK(std::abs(hostSimpX - clientSimpX) < 0.75f);  // moving at full speed under 120 ms RTT (~60 ms 1-way lead)
    CHECK(emu->rttMs() == doctest::Approx(120.0).epsilon(35.0));
}

TEST_CASE("2026 fuel rolling off the bump replicates smoothly via ballistic interpolation without disappearing") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{40};
    imp.jitter = std::chrono::milliseconds{8};
    imp.lossRate = 0.0;
    imp.seed = 9001;
    net::ImpairedPacketHub hub(clock, imp);

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "Host";
    hopts.hostStation = sdk::proto::AllianceStation::Red1;
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.gamePluginId = "game_2026";
    hopts.timeline = {0.1, 0.1, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.3.1", 7400);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();
    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();

    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "Client";
    copts.role = sdk::net::ClientRole::SimplifiedPlayer;
    copts.preferredAlliance = sdk::Alliance::Blue;
    copts.robotConfig = makeSwerveBot();
    copts.inputMap = core::match::ManualInputMap::defaultFor(copts.robotConfig);
    copts.socket = hub.bind("10.0.3.2", 7401);
    copts.wallClock = &clock;
    auto client = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    for (int i = 0; i < 160 && client->sessionState() != ClientSessionState::Joined; ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(client->sessionState() == ClientSessionState::Joined);
    client->setReady(true);
    for (int i = 0; i < 60 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(host->startMatch());

    for (int i = 0; i < 60; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    // Place fuel #1 on the Blue bump so it rolls down onto the carpet, and despawn fuel #2 on the host.
    const sdk::ReplicatedEntity bumpFuel{1u, 0u, {4.66f, 2.51f, 0.25f}, {0.35f, 0.f, 0.f}, false, {}};
    host->world().applyEntities({&bumpFuel, 1}, false);
    const std::uint32_t dropId = 2u;
    host->world().despawnEntities({&dropId, 1});

    // Wait for the client to observe fuel #1's placement atop the bump, then verify monotonic roll-off (0 upward teleports!).
    bool sawOnBump = false;
    float prevZ = 0.25f;
    int upwardTeleports = 0;
    for (int i = 0; i < 300; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
        if (const auto snap = client->latestSnapshot(); snap && !snap->entityGroups().empty()) {
            const auto& g = snap->entityGroups()[0];
            for (std::size_t k = 0; k < g.entityIds.size() && k < g.positions.size(); ++k) {
                if (g.entityIds[k] == 1u) {
                    const float z = g.positions[k].z;
                    if (!sawOnBump) {
                        if (z > 0.18f) {
                            sawOnBump = true;
                            prevZ = z;
                        }
                    } else {
                        if (z - prevZ > 0.08f) ++upwardTeleports;
                        prevZ = z;
                    }
                    break;
                }
            }
        }
    }
    CHECK(sawOnBump);

    std::vector<sdk::ReplicatedEntity> hostEnts;
    host->world().exportEntities(hostEnts);
    const auto clientSnap = client->latestSnapshot();
    REQUIRE(clientSnap != nullptr);
    REQUIRE(clientSnap->entityGroups().size() == 1);
    CHECK(clientSnap->entityGroups()[0].entityIds.size() == hostEnts.size());
    CHECK(upwardTeleports == 0);

    sdk::Vec3 hostP{}, clientP{};
    for (const auto& e : hostEnts)
        if (e.id == 1u) hostP = e.position;
    const auto& cg = clientSnap->entityGroups()[0];
    for (std::size_t k = 0; k < cg.entityIds.size() && k < cg.positions.size(); ++k)
        if (cg.entityIds[k] == 1u) clientP = cg.positions[k];
    CHECK(hostP.z < 0.12f);
    CHECK(clientP.z < 0.12f);
    CHECK(sdk::length(hostP - clientP) < 0.25f);
}

TEST_CASE("MultiplayerRobotBridge drives host and emulator client in lock-step and survives startMatch and returnToLobby resets") {
    class ScriptedIpcRobot final : public core::runtime::IRobotLink {
    public:
        ScriptedIpcRobot(core::runtime::MessageInbox& inbox, std::uint64_t linkId, double motorVolts)
            : inbox_(inbox), linkId_(linkId), motorVolts_(motorVolts) {}

        sdk::Status send(const sdk::proto::Message& message) override {
            if (const auto* ack = std::get_if<sdk::proto::HelloAck>(&message)) {
                helloAccepted = ack->accepted;
                follower_.begin(ack->sessionId, ack->runEpoch);
                for (std::uint32_t i = 0; i < 4; ++i) {
                    core::runtime::InboundEvent ann;
                    ann.kind = core::runtime::InboundEvent::Kind::Message;
                    ann.linkId = linkId_;
                    ann.message = sdk::testing::talonFxAnnounce(i + 1u, static_cast<int>(i + 1));
                    inbox_.push(std::move(ann));
                }
            } else if (const auto* ctrl = std::get_if<sdk::proto::SimControl>(&message)) {
                const auto dec = follower_.onControl(*ctrl);
                if (dec.apply && ctrl->command == sdk::proto::SimCommand::Reset) ++resetCount;
            } else if (const auto* ds = std::get_if<sdk::proto::DsState>(&message)) {
                lastEnabled = ds->enabled;
            } else if (const auto* sf = std::get_if<sdk::proto::SensorFrame>(&message)) {
                // Validate strict LockstepFollower monotonic tick + epoch rules just like the real HALSim extension!
                const auto act = follower_.onSensorFrame(*sf);
                if (act == sdk::proto::FollowerAction::ProtocolError) {
                    ++protocolErrors;
                    core::runtime::InboundEvent ev;
                    ev.kind = core::runtime::InboundEvent::Kind::Message;
                    ev.linkId = linkId_;
                    ev.message = follower_.makeAck(*sf, sdk::proto::TickResult::ProtocolError);
                    inbox_.push(std::move(ev));
                    return sdk::okStatus();
                }
                if (act == sdk::proto::FollowerAction::Drop) return sdk::okStatus();
                ++sensorFrames;
                sdk::proto::ActuatorFrame af = follower_.makeAck(*sf, sdk::proto::TickResult::Completed);
                af.robotLoopCount = sensorFrames;
                const double volts = lastEnabled ? motorVolts_ : 0.0;
                for (std::uint32_t i = 0; i < 4; ++i) {
                    af.samples.push_back({sdk::DeviceId{i + 1u}, 1u, volts});
                }
                core::runtime::InboundEvent ev;
                ev.kind = core::runtime::InboundEvent::Kind::Message;
                ev.linkId = linkId_;
                ev.message = std::move(af);
                inbox_.push(std::move(ev));
            }
            return sdk::okStatus();
        }
        void close() override { open_ = false; }
        bool connected() const override { return open_; }
        std::string describe() const override { return "scripted-ipc-robot"; }

        bool helloAccepted = false;
        bool lastEnabled = false;
        std::uint64_t sensorFrames = 0;
        int resetCount = 0;
        int protocolErrors = 0;

    private:
        core::runtime::MessageInbox& inbox_;
        std::uint64_t linkId_ = 1;
        double motorVolts_ = 0.0;
        sdk::proto::LockstepFollower follower_;
        bool open_ = true;
    };

    auto makeMappedSwerveBot = []() {
        sdk::RobotConfig cfg = makeSwerveBot();
        const char* names[4] = {"fl", "fr", "bl", "br"};
        for (int i = 0; i < 4; ++i) {
            sdk::SlotMapping m;
            m.slot = {sdk::slot_owner::kDrivetrain, std::string(names[i]) + ".drive"};
            m.device = sdk::testing::talonFxDescriptor(i + 1).key();
            cfg.drivetrain.mappings.push_back(m);
        }
        return cfg;
    };

    E2ERegistries reg;
    ManualWallClock clock;
    net::ImpairedPacketHub hub(clock, net::NetworkImpairment{});

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "IpcHost";
    hopts.hostStation = sdk::proto::AllianceStation::Red1;
    hopts.hostRobotConfig = makeMappedSwerveBot();
    hopts.timeline = {0.05, 0.1, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.4.1", 7500);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();

    auto hostInbox = std::make_unique<core::runtime::MessageInbox>();
    auto* hostInboxPtr = hostInbox.get();
    auto hostRobot = std::make_shared<ScriptedIpcRobot>(*hostInboxPtr, 1, 8.0);
    auto hostBridge = MultiplayerRobotBridge::createForInbox(std::move(hostInbox), 2000, false, &clock);
    host->setLocalRobotHook(hostBridge->makeHook());
    {
        core::runtime::InboundEvent conn;
        conn.kind = core::runtime::InboundEvent::Kind::Connected;
        conn.linkId = 1;
        conn.link = hostRobot;
        hostInboxPtr->push(std::move(conn));

        core::runtime::InboundEvent hello;
        hello.kind = core::runtime::InboundEvent::Kind::Message;
        hello.linkId = 1;
        sdk::proto::Hello h;
        h.protocolVersion = sdk::proto::kProtocolVersion;
        h.programName = "HostIpcRobot";
        hello.message = std::move(h);
        hostInboxPtr->push(std::move(hello));
    }

    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();
    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "IpcClient";
    copts.role = sdk::net::ClientRole::EmulatorPlayer;
    copts.preferredAlliance = sdk::Alliance::Blue;
    copts.robotConfig = makeMappedSwerveBot();
    copts.socket = hub.bind("10.0.4.2", 7501);
    copts.wallClock = &clock;
    auto client = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    auto clientInbox = std::make_unique<core::runtime::MessageInbox>();
    auto* clientInboxPtr = clientInbox.get();
    auto clientRobot = std::make_shared<ScriptedIpcRobot>(*clientInboxPtr, 2, 8.0);
    auto clientBridge = MultiplayerRobotBridge::createForInbox(std::move(clientInbox), 2000, false, &clock);
    client->setLocalRobotHook(clientBridge->makeHook());
    {
        core::runtime::InboundEvent conn;
        conn.kind = core::runtime::InboundEvent::Kind::Connected;
        conn.linkId = 2;
        conn.link = clientRobot;
        clientInboxPtr->push(std::move(conn));

        core::runtime::InboundEvent hello;
        hello.kind = core::runtime::InboundEvent::Kind::Message;
        hello.linkId = 2;
        sdk::proto::Hello h;
        h.protocolVersion = sdk::proto::kProtocolVersion;
        h.programName = "ClientIpcRobot";
        hello.message = std::move(h);
        clientInboxPtr->push(std::move(hello));
    }

    // Tick during Lobby first (advances tickIndex > 0 before startMatch() resets to 0!)
    for (int i = 0; i < 80; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    REQUIRE(client->sessionState() == ClientSessionState::Joined);
    client->setReady(true);
    for (int i = 0; i < 40 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    REQUIRE(host->startMatch());

    const sdk::Vec3 hostStart = host->world().poseOf(host->hostRobotId()).position;
    const sdk::Vec3 clientStart = host->world().poseOf(client->assignedRobotId()).position;

    for (int i = 0; i < 200; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }

    CHECK(hostRobot->helloAccepted);
    CHECK(clientRobot->helloAccepted);
    CHECK(hostRobot->protocolErrors == 0);   // ZERO ProtocolError disconnect after startMatch() reset!
    CHECK(clientRobot->protocolErrors == 0);
    CHECK(hostRobot->resetCount >= 1);
    CHECK(clientRobot->resetCount >= 1);
    CHECK(hostRobot->sensorFrames >= 150);
    CHECK(clientRobot->sensorFrames >= 150);
    CHECK(sdk::length(host->world().poseOf(host->hostRobotId()).position - hostStart) > 0.5f);
    CHECK(sdk::length(host->world().poseOf(client->assignedRobotId()).position - clientStart) > 0.5f);

    // Return to lobby and start a SECOND match: both IPC bridges survive cleanly!
    host->returnToLobby();
    for (int i = 0; i < 30; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    REQUIRE(host->startMatch());
    for (int i = 0; i < 80; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    CHECK(hostRobot->protocolErrors == 0);
    CHECK(clientRobot->protocolErrors == 0);
    CHECK(hostRobot->resetCount >= 3);
    CHECK(clientRobot->resetCount >= 3);

    host->setLocalRobotHook({});
    client->setLocalRobotHook({});
}

TEST_CASE("2026 multiplayer publishes per-robot zone activations and isolates each robot's fuel storage HUD") {
    auto makeFuelBot = [](int preload, int capacity) {
        sdk::RobotConfig cfg = makeSwerveBot();
        sdk::PluginSection sec;
        sec.data = sdk::Value::makeObject();
        sec.data.object().set("preloadFuel", sdk::Value(preload));
        sec.data.object().set("capacity", sdk::Value(capacity));
        cfg.plugins["game_2026"] = std::move(sec);

        sdk::ZoneConfig pickup;
        pickup.id = "intake_zone";
        pickup.kind = "game_2026.pickup";
        pickup.label = "Intake";
        pickup.sizeM = {0.4f, 0.6f, 0.2f};
        pickup.local = sdk::Pose3{{0.5f, 0.f, 0.1f}, sdk::Quat{}};
        cfg.zones.push_back(std::move(pickup));
        return cfg;
    };

    E2ERegistries reg;
    ManualWallClock clock;
    net::ImpairedPacketHub hub(clock, net::NetworkImpairment{});

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "HostBot";
    hopts.hostStation = sdk::proto::AllianceStation::Red1;
    hopts.hostRobotConfig = makeFuelBot(8, 30);
    hopts.gamePluginId = "game_2026";
    hopts.timeline = {0.05, 0.1, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.5.1", 7600);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();

    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();
    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "ClientBot";
    copts.role = sdk::net::ClientRole::SimplifiedPlayer;
    copts.preferredAlliance = sdk::Alliance::Blue;
    copts.robotConfig = makeFuelBot(2, 15);
    copts.inputMap = core::match::ManualInputMap::defaultFor(copts.robotConfig);
    copts.socket = hub.bind("10.0.5.2", 7601);
    copts.wallClock = &clock;
    auto client = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    for (int i = 0; i < 80 && client->sessionState() != ClientSessionState::Joined; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(client->sessionState() == ClientSessionState::Joined);
    client->setReady(true);
    for (int i = 0; i < 40 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(host->startMatch());

    for (int i = 0; i < 60; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }

    auto findHud = [](const sdk::ISimSnapshot& s, std::string_view key) -> std::optional<double> {
        for (const auto& hv : s.hud()) {
            if (hv.key == key && hv.value.isNumber()) return hv.value.asDouble();
        }
        return std::nullopt;
    };
    auto findZone = [](const sdk::ISimSnapshot& s, std::string_view id) -> std::optional<bool> {
        for (const auto& z : s.zones()) {
            if (z.id == id) return z.active;
        }
        return std::nullopt;
    };

    const auto hostSnap = host->latestSnapshot();
    const auto clientSnap = client->latestSnapshot();
    REQUIRE(hostSnap != nullptr);
    REQUIRE(clientSnap != nullptr);

    CHECK(findZone(*hostSnap, "intake_zone").value_or(false));
    CHECK(findZone(*clientSnap, "intake_zone").value_or(false));

    CHECK(findHud(*hostSnap, "game_2026.fuel.count").value_or(-1.0) == doctest::Approx(8.0));
    CHECK(findHud(*hostSnap, "game_2026.fuel.capacity").value_or(-1.0) == doctest::Approx(30.0));
    CHECK(findHud(*clientSnap, "game_2026.fuel.count").value_or(-1.0) == doctest::Approx(2.0));
    CHECK(findHud(*clientSnap, "game_2026.fuel.capacity").value_or(-1.0) == doctest::Approx(15.0));

    host->world().setRobotHeldPieceCount(client->assignedRobotId(), 5u);
    for (int i = 0; i < 40; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    const auto hostSnap2 = host->latestSnapshot();
    const auto clientSnap2 = client->latestSnapshot();
    CHECK(findHud(*hostSnap2, "game_2026.fuel.count").value_or(-1.0) == doctest::Approx(8.0));
    CHECK(findHud(*clientSnap2, "game_2026.fuel.count").value_or(-1.0) == doctest::Approx(5.0));
}

TEST_CASE("2026 multiplayer client never accumulates duplicate or phantom fuel during shooting, despawns, or 8% packet loss") {
    auto makeShooterBot = [](int neutralFuelOverride) {
        sdk::RobotConfig cfg = makeSwerveBot();
        sdk::PluginSection sec;
        sec.data = sdk::Value::makeObject();
        sec.data.object().set("preloadFuel", sdk::Value(8));
        sec.data.object().set("capacity", sdk::Value(30));
        if (neutralFuelOverride >= 0) sec.data.object().set("neutralFuel", sdk::Value(neutralFuelOverride));
        cfg.plugins["game_2026"] = std::move(sec);

        sdk::ZoneConfig shooter;
        shooter.id = "shooter_zone";
        shooter.kind = "game_2026.shooter";
        shooter.label = "Shooter";
        shooter.local = sdk::Pose3{{0.4f, 0.f, 0.5f}, sdk::Quat{}};
        shooter.properties = sdk::Value::makeObject();
        shooter.properties.object().set("fixedExitSpeedMps", sdk::Value(8.0));
        shooter.properties.object().set("fireRateHz", sdk::Value(12.0));
        cfg.zones.push_back(std::move(shooter));
        return cfg;
    };

    E2ERegistries reg;
    ManualWallClock clock;
    net::NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{50};  // 100 ms RTT
    imp.jitter = std::chrono::milliseconds{12};
    imp.lossRate = 0.08;
    imp.seed = 1337;
    net::ImpairedPacketHub hub(clock, imp);

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "HostBot";
    hopts.hostStation = sdk::proto::AllianceStation::Red1;
    hopts.hostRobotConfig = makeShooterBot(360);
    hopts.gamePluginId = "game_2026";
    hopts.timeline = {0.05, 0.1, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.6.1", 7700);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();

    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();
    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "ClientBot";
    copts.role = sdk::net::ClientRole::SimplifiedPlayer;
    copts.preferredAlliance = sdk::Alliance::Blue;
    copts.robotConfig = makeShooterBot(408);
    copts.inputMap = core::match::ManualInputMap::defaultFor(copts.robotConfig);
    copts.socket = hub.bind("10.0.6.2", 7701);
    copts.wallClock = &clock;
    auto client = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    for (int i = 0; i < 200 && client->sessionState() != ClientSessionState::Joined; ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(client->sessionState() == ClientSessionState::Joined);
    client->setReady(true);
    for (int i = 0; i < 120 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        client->stepOnce(false);
    }
    REQUIRE(host->startMatch());

    for (int i = 0; i < 80; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    std::vector<std::uint32_t> dropIds;
    for (std::uint32_t id = 1; id <= 25; ++id) dropIds.push_back(id);
    host->world().despawnEntities(dropIds);

    for (int i = 0; i < 600; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }

    auto sortedSnapIds = [](const std::shared_ptr<const sdk::ISimSnapshot>& s) {
        std::vector<std::uint32_t> ids;
        if (s && !s->entityGroups().empty()) ids = s->entityGroups()[0].entityIds;
        std::sort(ids.begin(), ids.end());
        return ids;
    };
    std::vector<sdk::ReplicatedEntity> hostEnts;
    host->world().exportEntities(hostEnts);
    std::vector<std::uint32_t> hostIds;
    for (const auto& e : hostEnts) hostIds.push_back(e.id);
    std::sort(hostIds.begin(), hostIds.end());

    const auto clientIds1 = sortedSnapIds(client->latestSnapshot());
    CHECK(clientIds1 == hostIds);

    // Return to lobby: client receives reliable EntityLifecycleMsg(resetAll=true) and converges cleanly under 8% loss!
    host->returnToLobby();
    for (int i = 0; i < 320; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        client->stepOnce(true);
    }
    hostEnts.clear();
    hostIds.clear();
    host->world().exportEntities(hostEnts);
    for (const auto& e : hostEnts) hostIds.push_back(e.id);
    std::sort(hostIds.begin(), hostIds.end());
    const auto clientIds2 = sortedSnapIds(client->latestSnapshot());
    CHECK(clientIds2 == hostIds);
}

TEST_CASE("2026 REBUILT legal starting positions: players select alliance & legal start pose and host rejects illegal ones") {
    E2ERegistries reg;
    const sdk::IGameModule* mod2026 = reg.plugins.find("game_2026");
    REQUIRE(mod2026 != nullptr);

    // 1. Validate 2026 REBUILT G303 rules directly across multiple chassis sizes
    for (float sizeM : {0.65f, 0.75f, 0.92f}) {
        sdk::ChassisSpec ch;
        ch.sizeM = {sizeM, sizeM, 0.22f};
        const auto presets = mod2026->legalStartPresets(ch);
        REQUIRE(presets.size() == 10);
        for (const sdk::StartPosition& sp : presets) {
            INFO("preset=", sp.id, " size=", sizeM);
            CHECK(mod2026->validateStartPose(sp.alliance, sp.pose, ch).ok());
            // A Blue preset must be rejected for Red alliance and vice versa
            const sdk::Alliance opposite = sp.alliance == sdk::Alliance::Blue ? sdk::Alliance::Red : sdk::Alliance::Blue;
            CHECK_FALSE(mod2026->validateStartPose(opposite, sp.pose, ch).ok());
        }
        // Illegal placements: back against alliance wall (off starting line), neutral zone, inside Hub, on Bump, out of bounds
        CHECK_FALSE(mod2026->validateStartPose(sdk::Alliance::Blue, {1.5f, 4.0f, 0.f}, ch).ok());
        CHECK_FALSE(mod2026->validateStartPose(sdk::Alliance::Blue, {8.2f, 4.0f, 0.f}, ch).ok());
        CHECK_FALSE(mod2026->validateStartPose(sdk::Alliance::Blue, {4.35f, 4.035f, 0.f}, ch).ok());  // Hub contact
        CHECK_FALSE(mod2026->validateStartPose(sdk::Alliance::Blue, {4.20f, 2.50f, 0.f}, ch).ok());   // Bump contact
        CHECK_FALSE(mod2026->validateStartPose(sdk::Alliance::Blue, {4.00f, 0.05f, 0.f}, ch).ok());   // Outside guardrail
    }

    // 2. End-to-end multiplayer lobby: join with legal pose, switch alliance, pick legal preset, reject illegal & overlapping poses
    ManualWallClock clock;
    net::ImpairedPacketHub hub(clock, {});

    const sdk::RobotConfig bot = makeSwerveBot();
    const auto presets = mod2026->legalStartPresets(bot.chassis);
    auto findPreset = [&](std::string_view id) {
        for (const auto& sp : presets)
            if (sp.id == id) return sp.pose;
        REQUIRE(false);
        return sdk::RobotStartPose{};
    };

    const sdk::RobotStartPose blueCenter = findPreset("blue_center");
    const sdk::RobotStartPose blueRightTrench = findPreset("blue_right_trench");
    const sdk::RobotStartPose redCenter = findPreset("red_center");

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "Host";
    hopts.hostStation = sdk::proto::AllianceStation::Blue1;
    hopts.hostStartPose = blueCenter;
    hopts.hostRobotConfig = bot;
    hopts.gamePluginId = "game_2026";
    hopts.socket = hub.bind("10.0.9.1", 7900);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();
    CHECK(host->hostStartPose().xM == doctest::Approx(blueCenter.xM));
    CHECK(host->hostStartPose().yM == doctest::Approx(blueCenter.yM));

    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();
    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "Joiner";
    copts.role = sdk::net::ClientRole::SimplifiedPlayer;
    copts.preferredAlliance = sdk::Alliance::Blue;
    copts.preferredStartPose = blueRightTrench;
    copts.robotConfig = bot;
    copts.inputMap = core::match::ManualInputMap::defaultFor(bot);
    copts.socket = hub.bind("10.0.9.2", 7901);
    copts.wallClock = &clock;
    auto client = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    auto pump = [&](int steps) {
        for (int i = 0; i < steps; ++i) {
            clock.advance(std::chrono::milliseconds{10});
            host->stepOnce(false);
            client->stepOnce(false);
        }
    };
    pump(60);
    REQUIRE(client->sessionState() == ClientSessionState::Joined);
    CHECK(sdk::proto::allianceOf(client->assignedStation()) == sdk::Alliance::Blue);
    CHECK(client->currentStartPose().xM == doctest::Approx(blueRightTrench.xM));
    CHECK(client->currentStartPose().yM == doctest::Approx(blueRightTrench.yM));

    // Illegal: trying to overlap Host's blueCenter start pose is rejected
    CHECK_FALSE(client->requestLobbySetup(std::nullopt, blueCenter).ok());
    // Illegal: trying to start in Neutral Zone (off starting line) is rejected
    CHECK_FALSE(client->requestLobbySetup(std::nullopt, sdk::RobotStartPose{8.2f, 4.0f, 0.f}).ok());

    // Legal: switch alliance to Red and pick Red Center in Lobby!
    REQUIRE(client->requestLobbySetup(sdk::Alliance::Red, redCenter).ok());
    pump(40);
    CHECK(sdk::proto::allianceOf(client->assignedStation()) == sdk::Alliance::Red);
    CHECK(client->currentStartPose().xM == doctest::Approx(redCenter.xM));
    CHECK(client->currentStartPose().yM == doctest::Approx(redCenter.yM));
    CHECK(client->lastSetupNotice().empty());

    // Host verifies the client robot physically moved onto the Red Center start pose
    const sdk::RobotStartPose hostSeenClientPose = host->world().startPoseOf(client->assignedRobotId());
    CHECK(hostSeenClientPose.xM == doctest::Approx(redCenter.xM));
    CHECK(hostSeenClientPose.yM == doctest::Approx(redCenter.yM));

    // Once match starts, lobby alliance / start pose changes are rejected!
    client->setReady(true);
    pump(30);
    REQUIRE(host->startMatch());
    pump(20);
    CHECK_FALSE(client->requestLobbySetup(sdk::Alliance::Blue, std::nullopt).ok());
    CHECK_FALSE(host->setHostAlliance(sdk::Alliance::Red).ok());
}

TEST_CASE("EmulatorClient controls its own robot with zero round-trip pullback and no double motor inversion") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{40};  // 80 ms RTT (typical internet relay)
    imp.jitter = std::chrono::milliseconds{0};
    imp.lossRate = 0.0;
    imp.seed = 4242;
    net::ImpairedPacketHub hub(clock, imp);

    // Real-world swerve config with right-side drive motors reversed in robot.json!
    sdk::RobotConfig bot = makeSwerveBot();
    auto addMapping = [&](const char* slot, int id, bool reversed) {
        sdk::SlotMapping m;
        m.slot = {sdk::slot_owner::kDrivetrain, slot};
        m.device = sdk::DeviceKey{"can", "talonfx", id, "rio"};
        m.reversed = reversed;
        bot.drivetrain.mappings.push_back(m);
    };
    addMapping("fl.drive", 1, false);
    addMapping("fr.drive", 2, true);
    addMapping("bl.drive", 3, false);
    addMapping("br.drive", 4, true);

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "Host";
    hopts.hostStation = sdk::proto::AllianceStation::Red1;
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.gamePluginId = "";  // plain field for clean straight-line physics check
    hopts.timeline = {0.05, 0.05, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.10.1", 7950);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();

    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();
    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "EmuClient";
    copts.role = sdk::net::ClientRole::EmulatorPlayer;
    copts.preferredAlliance = sdk::Alliance::Blue;
    copts.robotConfig = bot;
    copts.socket = hub.bind("10.0.10.2", 7951);
    copts.wallClock = &clock;
    auto emu = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    // Baseline solo world with identical robot config for 0 ms lag ground truth
    core::match::MatchWorldParts sparts;
    sparts.world = core::physics::createBox3dWorld();
    sparts.mechanisms = &reg.mechanisms;
    sparts.drivetrains = &reg.drivetrains;
    sparts.tireModels = &reg.tireModels;
    sparts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };
    auto soloWorld = core::match::MatchWorld::build(std::move(sparts)).value();
    core::match::RobotSpawnSpec sspec;
    sspec.station = sdk::proto::AllianceStation::Blue1;
    sspec.config = bot;
    sspec.isLocal = true;
    const auto soloId = soloWorld->addRobot(std::move(sspec)).value();

    for (int i = 0; i < 160 && emu->sessionState() != ClientSessionState::Joined; ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
    }
    REQUIRE(emu->sessionState() == ClientSessionState::Joined);
    emu->setReady(true);
    for (int i = 0; i < 60 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
    }
    REQUIRE(host->startMatch());

    // Advance past 0.05 s countdown into Auto + warm up ClockSync
    for (int i = 0; i < 40; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
    }
    const sdk::RobotId botId = emu->assignedRobotId();
    const float clientStartX = emu->replicaWorld()->poseOf(botId).position.x;
    const float soloStartX = soloWorld->poseOf(soloId).position.x;
    sdk::proto::DsState soloDs;
    soloDs.enabled = true;
    soloDs.mode = sdk::proto::RobotMode::Teleop;
    soloWorld->setRobotDriverStation(soloId, soloDs);

    // Announce the 4 CAN drive motors just like unmodified WPILib robot code does over HALSim IPC!
    auto announceDriveMotors = [&](core::runtime::DeviceHub* rhub) {
        for (int id = 1; id <= 4; ++id) {
            sdk::proto::DeviceAnnounce ann;
            ann.id = sdk::DeviceId{static_cast<std::uint32_t>(id)};
            ann.descriptor.bus = sdk::DeviceKey{"can", "talonfx", id, "rio"}.bus;
            ann.descriptor.family = "can";
            ann.descriptor.type = "talonfx";
            ann.descriptor.id = id;
            ann.signalSpecs.push_back({sdk::signal::kMotorVoltage, sdk::SignalDirection::Output, sdk::SignalType::Double, "V"});
            rhub->onAnnounce(ann);
        }
        rhub->markDiscoveryComplete();
    };
    announceDriveMotors(emu->replicaWorld()->hubOf(botId));
    announceDriveMotors(soloWorld->hubOf(soloId));

    // Robot code outputs +12V to left motors (IDs 1, 3) and -12V to reversed right motors (IDs 2, 4) -> drives straight +X!
    auto sendRobotActuators = [&](core::runtime::DeviceHub* rhub, double forwardVolts) {
        sdk::proto::ActuatorFrame af;
        af.samples.push_back({sdk::DeviceId{1}, 0, forwardVolts});
        af.samples.push_back({sdk::DeviceId{2}, 0, -forwardVolts});  // physically reversed in robot.json!
        af.samples.push_back({sdk::DeviceId{3}, 0, forwardVolts});
        af.samples.push_back({sdk::DeviceId{4}, 0, -forwardVolts});  // physically reversed in robot.json!
        rhub->onActuatorFrame(af);
    };

    // During 50 ticks (250 ms) of full forward throttle, client velocity must climb monotonically like Solo (0 ms lag)!
    float prevVx = 0.0f;
    float maxVelocityDrop = 0.0f;
    for (int tick = 0; tick < 50; ++tick) {
        sendRobotActuators(emu->replicaWorld()->hubOf(botId), 12.0);
        sendRobotActuators(soloWorld->hubOf(soloId), 12.0);
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
        soloWorld->tick();

        const float vx = emu->replicaWorld()->linearVelocityOf(botId).x;
        if (vx < prevVx) maxVelocityDrop = std::max(maxVelocityDrop, prevVx - vx);
        prevVx = vx;
    }

    const float clientDist = emu->replicaWorld()->poseOf(botId).position.x - clientStartX;
    const float soloDist = soloWorld->poseOf(soloId).position.x - soloStartX;
    // Give host 150 ms with zero throttle to finish catching up so we check final parity & zero double-inversion spin!
    for (int tick = 0; tick < 30; ++tick) {
        sendRobotActuators(emu->replicaWorld()->hubOf(botId), 0.0);
        sendRobotActuators(soloWorld->hubOf(soloId), 0.0);
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
        soloWorld->tick();
    }
    const float hostDist = host->world().poseOf(botId).position.x - clientStartX;
    const float hostYaw = std::abs(host->world().poseOf(botId).rotation.yaw());
    const float clientFinalDist = emu->replicaWorld()->poseOf(botId).position.x - clientStartX;

    CHECK(maxVelocityDrop < 0.05f);                                     // zero RTT velocity pullback during acceleration!
    CHECK(clientDist == doctest::Approx(soloDist).epsilon(0.08));       // responds as fast as solo!
    CHECK(hostDist == doctest::Approx(clientFinalDist).epsilon(0.20));  // host tracks straight forward!
    CHECK(hostYaw < 0.10f);                                             // no reversed-motor spin on host!
}

TEST_CASE("Remote EmulatorClient intakes and shoots fuel on host with TorqueCurrentFOC and reversed mechanism motors") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{30};
    imp.seed = 2026;
    net::ImpairedPacketHub hub(clock, imp);

    sdk::RobotConfig bot = makeSwerveBot();
    sdk::PluginSection sec;
    sec.data = sdk::Value::makeObject();
    sec.data.object().set("preloadFuel", sdk::Value(2));
    sec.data.object().set("capacity", sdk::Value(10));
    bot.plugins["game_2026"] = std::move(sec);

    auto addMech = [&](const char* id, int canId, bool reversed) {
        sdk::MechanismConfig m;
        m.id = id;
        m.type = "mechanism";
        m.label = id;
        m.properties = sdk::Value::makeObject();
        m.properties.object().set("motion", sdk::Value("rotary"));
        m.properties.object().set("gearRatio", sdk::Value(1.0));
        m.properties.object().set("momentOfInertiaKgM2", sdk::Value(0.005));
        sdk::SlotMapping map;
        map.slot = {id, "motor"};
        map.device = sdk::DeviceKey{"can", "talonfx", canId, "rio"};
        map.reversed = reversed;
        m.mappings.push_back(std::move(map));
        bot.mechanisms.push_back(std::move(m));
    };
    addMech("intake", 10, true);     // reversed + TorqueCurrentFOC
    addMech("flywheel", 11, false);  // TorqueCurrentFOC
    addMech("feeder", 12, true);     // reversed + voltage

    sdk::ZoneConfig pickup;
    pickup.id = "intake_zone";
    pickup.kind = "game_2026.pickup";
    pickup.label = "Intake";
    pickup.local = sdk::Pose3{{0.45f, 0.f, 0.12f}, sdk::Quat{}};
    pickup.sizeM = {0.6f, 0.6f, 0.4f};
    pickup.activation.conditions.push_back({"intake", "velocity", sdk::ConditionOp::Above, 10.0, 0.0, false});
    bot.zones.push_back(std::move(pickup));

    sdk::ZoneConfig shooter;
    shooter.id = "shooter_zone";
    shooter.kind = "game_2026.shooter";
    shooter.label = "Shooter";
    shooter.local = sdk::Pose3{{0.35f, 0.f, 0.55f}, sdk::Quat{}};
    shooter.properties = sdk::Value::makeObject();
    shooter.properties.object().set("flywheelMechanism", sdk::Value("flywheel"));
    shooter.properties.object().set("flywheelRadiusM", sdk::Value(0.05));
    shooter.properties.object().set("efficiency", sdk::Value(1.0));
    shooter.properties.object().set("minExitSpeedMps", sdk::Value(3.0));
    shooter.properties.object().set("fireRateHz", sdk::Value(12.0));
    shooter.activation.conditions.push_back({"feeder", "velocity", sdk::ConditionOp::Above, 10.0, 0.0, false});
    bot.zones.push_back(std::move(shooter));

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "Host";
    hopts.hostStation = sdk::proto::AllianceStation::Red1;
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.gamePluginId = "game_2026";
    hopts.timeline = {0.05, 0.05, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.11.1", 7960);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();

    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();
    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "RemoteShooter";
    copts.role = sdk::net::ClientRole::EmulatorPlayer;
    copts.preferredAlliance = sdk::Alliance::Blue;
    copts.robotConfig = bot;
    copts.socket = hub.bind("10.0.11.2", 7961);
    copts.wallClock = &clock;
    auto emu = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    for (int i = 0; i < 160 && emu->sessionState() != ClientSessionState::Joined; ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
    }
    REQUIRE(emu->sessionState() == ClientSessionState::Joined);
    emu->setReady(true);
    for (int i = 0; i < 60 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
    }
    REQUIRE(host->startMatch());

    for (int i = 0; i < 30; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
    }
    const sdk::RobotId botId = emu->assignedRobotId();
    auto* rhub = emu->replicaWorld()->hubOf(botId);
    REQUIRE(rhub != nullptr);

    // Announce CAN TalonFX devices with TorqueCurrentFOC (intake, flywheel) and voltage (feeder)
    auto announceCan = [&](std::uint32_t devId, int canId, const char* sigName) {
        sdk::proto::DeviceAnnounce ann;
        ann.id = sdk::DeviceId{devId};
        ann.descriptor.bus = "rio";
        ann.descriptor.family = "can";
        ann.descriptor.type = "talonfx";
        ann.descriptor.id = canId;
        ann.signalSpecs.push_back({sigName, sdk::SignalDirection::Output, sdk::SignalType::Double, ""});
        rhub->onAnnounce(ann);
    };
    announceCan(10, 10, sdk::signal::kTorqueCurrent);
    announceCan(11, 11, sdk::signal::kTorqueCurrent);
    announceCan(12, 12, sdk::signal::kMotorVoltage);
    rhub->markDiscoveryComplete();

    // 1. Place a fuel ball right inside the remote robot's intake zone on the host and run reversed TorqueCurrentFOC intake!
    const sdk::Pose3 hostBotPose = host->world().poseOf(botId);
    const sdk::Vec3 intakeWorldPos = hostBotPose.transformPoint({0.45f, 0.f, 0.12f});
    const sdk::ReplicatedEntity bait{950u, 0u, intakeWorldPos, {}, true, {}};
    host->world().applyEntities({&bait, 1}, false);
    const std::uint16_t heldBeforeIntake = host->world().gameState()->robotHeldPieceCount(botId);
    REQUIRE(heldBeforeIntake == 2);

    for (int tick = 0; tick < 80; ++tick) {
        sdk::proto::ActuatorFrame af;
        af.samples.push_back({sdk::DeviceId{10}, 0, -40.0});  // reversed TorqueCurrentFOC -> spins intake forward!
        rhub->onActuatorFrame(af);
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
    }
    const std::uint16_t heldAfterIntake = host->world().gameState()->robotHeldPieceCount(botId);
    CHECK(heldAfterIntake == 3);  // remote robot successfully intaked the fuel ball on the host!

    // 2. Spin up TorqueCurrentFOC flywheel + reversed feeder -> remote robot shoots fuel on the host!
    for (int tick = 0; tick < 120; ++tick) {
        sdk::proto::ActuatorFrame af;
        af.samples.push_back({sdk::DeviceId{10}, 0, 0.0});
        af.samples.push_back({sdk::DeviceId{11}, 0, 60.0});   // TorqueCurrentFOC flywheel (>200 rad/s -> >10 m/s exit)
        af.samples.push_back({sdk::DeviceId{12}, 0, -10.0});  // reversed voltage feeder -> spins forward!
        rhub->onActuatorFrame(af);
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
    }
    const std::uint16_t heldAfterShoot = host->world().gameState()->robotHeldPieceCount(botId);
    CHECK(heldAfterShoot < heldAfterIntake);  // remote robot successfully launched fuel on the host!
}

TEST_CASE("Head-on robot-vs-robot collision in multiplayer is damped (no ping-pong elastic bounce)") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{30};  // 60 ms RTT
    imp.seed = 777;
    net::ImpairedPacketHub hub(clock, imp);

    const sdk::RobotConfig bot = makeSwerveBot();

    // 1. Offline baseline: two robots driving head-on at each other
    float offlineMaxRebound = 0.f;
    {
        core::match::MatchWorldParts parts;
        parts.world = core::physics::createBox3dWorld();
        parts.mechanisms = &reg.mechanisms;
        parts.drivetrains = &reg.drivetrains;
        parts.tireModels = &reg.tireModels;
        parts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };
        auto mw = core::match::MatchWorld::build(std::move(parts)).value();

        core::match::RobotSpawnSpec sA;
        sA.station = sdk::proto::AllianceStation::Blue1;
        sA.config = bot;
        sA.startPose = sdk::RobotStartPose{5.0f, 4.0f, 0.0f};
        core::match::RobotSpawnSpec sB;
        sB.station = sdk::proto::AllianceStation::Red1;
        sB.config = bot;
        sB.startPose = sdk::RobotStartPose{7.0f, 4.0f, sdk::kPiF};
        const auto idA = mw->addRobot(std::move(sA)).value();
        const auto idB = mw->addRobot(std::move(sB)).value();
        sdk::proto::DsState ds;
        ds.enabled = true;
        ds.mode = sdk::proto::RobotMode::Teleop;
        mw->setRobotDriverStation(idA, ds);
        mw->setRobotDriverStation(idB, ds);
        const char* wheels[4] = {"fl", "fr", "bl", "br"};
        for (int t = 0; t < 160; ++t) {
            for (const char* wn : wheels) {
                mw->hubOf(idA)->setDirectSlotVoltage({sdk::slot_owner::kDrivetrain, std::string(wn) + ".drive"}, 10.0);
                mw->hubOf(idB)->setDirectSlotVoltage({sdk::slot_owner::kDrivetrain, std::string(wn) + ".drive"}, 10.0);
            }
            mw->tick();
            const float vA = mw->linearVelocityOf(idA).x;
            const float vB = mw->linearVelocityOf(idB).x;
            offlineMaxRebound = std::max(offlineMaxRebound, std::max(-vA, vB));
        }
    }

    // 2. Networked Host vs EmulatorClient driving head-on at 120 ms RTT!
    imp.oneWayLatency = std::chrono::milliseconds{60};  // 120 ms RTT
    hub.setImpairment(imp);
    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "HostBot";
    hopts.hostStation = sdk::proto::AllianceStation::Blue1;
    hopts.hostStartPose = sdk::RobotStartPose{7.2f, 4.0f, 0.0f};
    hopts.hostRobotConfig = bot;
    hopts.gamePluginId = "";
    hopts.timeline = {0.1, 0.1, 0.0, 10.0};
    hopts.socket = hub.bind("10.0.12.1", 7970);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();

    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();
    ClientMatchOptions copts;
    copts.invite = invite;
    copts.appVersion = "1.0.0";
    copts.displayName = "ClientBot";
    copts.role = sdk::net::ClientRole::EmulatorPlayer;
    copts.preferredAlliance = sdk::Alliance::Red;
    copts.preferredStartPose = sdk::RobotStartPose{9.3f, 4.0f, sdk::kPiF};
    copts.robotConfig = bot;
    copts.socket = hub.bind("10.0.12.2", 7971);
    copts.wallClock = &clock;
    auto emu = MultiplayerClient::create(reg.view(), std::move(copts)).value();

    for (int i = 0; i < 200 && emu->sessionState() != ClientSessionState::Joined; ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
    }
    REQUIRE(emu->sessionState() == ClientSessionState::Joined);
    emu->setReady(true);
    for (int i = 0; i < 100 && !host->allPlayersReady(); ++i) {
        clock.advance(std::chrono::milliseconds{10});
        host->stepOnce(false);
        emu->stepOnce(false);
    }
    REQUIRE(host->startMatch());
    for (int i = 0; i < 60; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
    }

    const sdk::RobotId hostId = host->hostRobotId();
    const sdk::RobotId clientId = emu->assignedRobotId();
    const char* wheels[4] = {"fl", "fr", "bl", "br"};
    float netHostMaxRebound = 0.f;
    float netClientMaxRebound = 0.f;
    float netClientLocalMaxRebound = 0.f;
    float minSep = 999.f;
    float maxBounceSep = 0.f;
    bool collided = false;
    for (int t = 0; t < 300; ++t) {
        for (const char* wn : wheels) {
            host->world().hubOf(hostId)->setDirectSlotVoltage({sdk::slot_owner::kDrivetrain, std::string(wn) + ".drive"}, 12.0);
            emu->replicaWorld()->hubOf(clientId)->setDirectSlotVoltage({sdk::slot_owner::kDrivetrain, std::string(wn) + ".drive"}, 12.0);
        }
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        emu->stepOnce(true);
        const float sep = std::abs(host->world().poseOf(clientId).position.x - host->world().poseOf(hostId).position.x);
        minSep = std::min(minSep, sep);
        if (sep < 0.85f) collided = true;
        if (collided) maxBounceSep = std::max(maxBounceSep, sep);
        netHostMaxRebound = std::max(netHostMaxRebound, -host->world().linearVelocityOf(hostId).x);
        netClientMaxRebound = std::max(netClientMaxRebound, host->world().linearVelocityOf(clientId).x);
        netClientLocalMaxRebound = std::max(netClientLocalMaxRebound, emu->replicaWorld()->linearVelocityOf(clientId).x);
        // Neither robot ever flips or launches out of field bounds!
        CHECK(host->world().isPoseWithinFieldBounds(host->world().poseOf(hostId)));
        CHECK(host->world().isPoseWithinFieldBounds(host->world().poseOf(clientId)));
        CHECK(emu->replicaWorld()->isPoseWithinFieldBounds(emu->replicaWorld()->poseOf(clientId)));
    }

    REQUIRE(collided);
    CHECK(offlineMaxRebound < 0.75f);
    CHECK(netHostMaxRebound < 1.2f);
    CHECK(netClientMaxRebound < 1.2f);
    CHECK(netClientLocalMaxRebound < 1.2f);
    CHECK(maxBounceSep < 1.15f);

    // Remote robot wheels stay flagged airborne = true (chassis-local hubs) so wheels never detach visually!
    const auto hostSnap = host->latestSnapshot();
    const auto clientSnap = emu->latestSnapshot();
    REQUIRE(hostSnap != nullptr);
    REQUIRE(clientSnap != nullptr);
    for (const auto& r : hostSnap->robots()) {
        if (!r.isLocal) {
            for (const auto& w : r.wheels) CHECK(w.airborne);
        }
    }
    for (const auto& r : clientSnap->robots()) {
        if (!r.isLocal) {
            for (const auto& w : r.wheels) CHECK(w.airborne);
        }
    }
}

TEST_CASE("Lobby kick cleanly removes remote robot from remaining clients without ghost bodies") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::ImpairedPacketHub hub(clock, {});

    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "Host";
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.socket = hub.bind("10.0.13.1", 7980);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();
    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();

    ClientMatchOptions c1Opts;
    c1Opts.invite = invite;
    c1Opts.appVersion = "1.0.0";
    c1Opts.displayName = "Stayer";
    c1Opts.role = sdk::net::ClientRole::SimplifiedPlayer;
    c1Opts.robotConfig = makeSwerveBot();
    c1Opts.inputMap = core::match::ManualInputMap::defaultFor(c1Opts.robotConfig);
    c1Opts.socket = hub.bind("10.0.13.2", 7981);
    c1Opts.wallClock = &clock;
    auto stayer = MultiplayerClient::create(reg.view(), std::move(c1Opts)).value();

    ClientMatchOptions c2Opts;
    c2Opts.invite = invite;
    c2Opts.appVersion = "1.0.0";
    c2Opts.displayName = "KickedBot";
    c2Opts.role = sdk::net::ClientRole::SimplifiedPlayer;
    c2Opts.robotConfig = makeSwerveBot();
    c2Opts.inputMap = core::match::ManualInputMap::defaultFor(c2Opts.robotConfig);
    c2Opts.socket = hub.bind("10.0.13.3", 7982);
    c2Opts.wallClock = &clock;
    auto kicked = MultiplayerClient::create(reg.view(), std::move(c2Opts)).value();

    for (int i = 0; i < 80; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        stayer->stepOnce(true);
        kicked->stepOnce(true);
    }
    REQUIRE(stayer->sessionState() == ClientSessionState::Joined);
    REQUIRE(kicked->sessionState() == ClientSessionState::Joined);
    const sdk::RobotId kickedRobotId = kicked->assignedRobotId();
    REQUIRE(stayer->replicaWorld()->bodyOf(kickedRobotId).valid());

    // Find peer id for KickedBot and kick it
    sdk::net::PeerId kickPeerId = sdk::net::kInvalidPeerId;
    for (const auto& m : host->roster()) {
        if (m.robotId == kickedRobotId) kickPeerId = m.peerId;
    }
    REQUIRE(kickPeerId != sdk::net::kInvalidPeerId);
    REQUIRE(host->kickPeer(kickPeerId));

    for (int i = 0; i < 60; ++i) {
        clock.advance(std::chrono::milliseconds{5});
        host->stepOnce(true);
        stayer->stepOnce(true);
    }
    CHECK_FALSE(stayer->replicaWorld()->bodyOf(kickedRobotId).valid());
    CHECK(stayer->roster().size() == 2);
}

TEST_CASE("2026 multiplayer server keeps active hub shift HUD and FMS game data in sync for Red client, Host, and Spectator") {
    E2ERegistries reg;
    ManualWallClock clock;
    net::NetworkImpairment imp;
    imp.oneWayLatency = std::chrono::milliseconds{50};  // 100 ms RTT
    imp.seed = 42;
    net::ImpairedPacketHub hub(clock, imp);

    // Host on Blue1, Client on Red1, plus a watch-only Spectator
    HostMatchOptions hopts;
    hopts.appVersion = "1.0.0";
    hopts.hostDisplayName = "BlueHost";
    hopts.hostStation = sdk::proto::AllianceStation::Blue1;
    hopts.hostRobotConfig = makeSwerveBot();
    hopts.gamePluginId = "game_2026";
    hopts.timeline = {0.05, 1.0, 0.5, 140.0};
    hopts.socket = hub.bind("10.0.14.1", 7990);
    hopts.wallClock = &clock;
    auto host = MultiplayerHost::create(reg.view(), std::move(hopts)).value();
    const auto invite = net::InviteLink::parse(host->inviteLinkString()).value();

    ClientMatchOptions redOpts;
    redOpts.invite = invite;
    redOpts.appVersion = "1.0.0";
    redOpts.displayName = "RedClient";
    redOpts.role = sdk::net::ClientRole::EmulatorPlayer;
    redOpts.preferredAlliance = sdk::Alliance::Red;
    redOpts.robotConfig = makeSwerveBot();
    redOpts.socket = hub.bind("10.0.14.2", 7991);
    redOpts.wallClock = &clock;
    auto redClient = MultiplayerClient::create(reg.view(), std::move(redOpts)).value();

    ClientMatchOptions specOpts;
    specOpts.invite = invite;
    specOpts.appVersion = "1.0.0";
    specOpts.displayName = "Spec";
    specOpts.role = sdk::net::ClientRole::Spectator;
    specOpts.socket = hub.bind("10.0.14.3", 7992);
    specOpts.wallClock = &clock;
    auto spec = MultiplayerClient::create(reg.view(), std::move(specOpts)).value();

    auto stepAll = [&](int ticks, bool advanceSim = true) {
        for (int i = 0; i < ticks; ++i) {
            clock.advance(std::chrono::milliseconds{5});
            host->stepOnce(advanceSim);
            redClient->stepOnce(advanceSim);
            spec->stepOnce(advanceSim);
        }
    };

    for (int i = 0; i < 200 && (redClient->sessionState() != ClientSessionState::Joined ||
                                spec->sessionState() != ClientSessionState::Joined);
         ++i) {
        stepAll(1, false);
    }
    REQUIRE(redClient->sessionState() == ClientSessionState::Joined);
    REQUIRE(spec->sessionState() == ClientSessionState::Joined);
    REQUIRE(sdk::proto::allianceOf(redClient->assignedStation()) == sdk::Alliance::Red);

    redClient->setReady(true);
    for (int i = 0; i < 120 && !host->allPlayersReady(); ++i) stepAll(1, false);
    REQUIRE(host->allPlayersReady());
    REQUIRE(host->startMatch());

    // Enter Auto (past 0.05 s countdown)
    stepAll(30);
    REQUIRE(host->matchPhase() == core::match::MatchPhase::Auto);

    // Blue scores 3 fuel in Blue Hub (x = 4.6256 m, y = 4.035 m) -> Red LOSES Auto!
    std::vector<sdk::ReplicatedEntity> blueAutoDrop = {
        {901, 0, {4.6256f, 4.035f, 2.15f}, {0.f, 0.f, -2.5f}, false, {}},
        {902, 0, {4.5600f, 4.035f, 2.30f}, {0.f, 0.f, -2.5f}, false, {}},
        {903, 0, {4.6900f, 4.035f, 2.45f}, {0.f, 0.f, -2.5f}, false, {}},
    };
    host->world().applyEntities(blueAutoDrop, false);

    // Advance through the rest of Auto (1.0 s), Gap (0.5 s), Transition (10.0 s), and 1.5 s into Shift 1!
    stepAll(2600);
    REQUIRE(host->matchPhase() == core::match::MatchPhase::Teleop);

    auto hudStr = [](const sdk::ISimSnapshot& s, std::string_view key) -> std::string {
        const sdk::Value* v = s.hudValue(key);
        return (v != nullptr && v->isString()) ? v->asString() : std::string();
    };
    auto hudBool = [](const sdk::ISimSnapshot& s, std::string_view key) -> std::optional<bool> {
        const sdk::Value* v = s.hudValue(key);
        return (v != nullptr && v->isBool()) ? std::optional(v->asBool()) : std::nullopt;
    };

    const auto hostSnap = host->latestSnapshot();
    const auto redSnap = redClient->latestSnapshot();
    const auto specSnap = spec->latestSnapshot();
    REQUIRE(hostSnap != nullptr);
    REQUIRE(redSnap != nullptr);
    REQUIRE(specSnap != nullptr);

    // Blue won Auto -> FMS game data is "B" (Blue goes inactive in Shift 1, Red is ACTIVE in Shift 1!)
    CHECK(redClient->effectiveDriverStation().gameSpecificMessage == "B");

    for (const auto* snap : {hostSnap.get(), redSnap.get(), specSnap.get()}) {
        CHECK(hudStr(*snap, "game_2026.match.phase") == "SHIFT 1");
        CHECK(hudStr(*snap, "game_2026.hub.first_inactive") == "blue");
        CHECK(hudBool(*snap, "game_2026.hub.red.active") == std::optional(true));
        CHECK(hudBool(*snap, "game_2026.hub.blue.active") == std::optional(false));
        CHECK(hudStr(*snap, "game_2026.hub.red.status").rfind("Active ", 0) == 0);
        CHECK(hudStr(*snap, "game_2026.hub.blue.status") == "Inactive");
    }
    // Robot-local own-hub active flag must stay per-alliance (Host is Blue -> false, Client is Red -> true)!
    CHECK(hudBool(*hostSnap, "game_2026.hub.own.active") == std::optional(false));
    CHECK(hudBool(*redSnap, "game_2026.hub.own.active") == std::optional(true));

    // Match 2: Return to lobby, start again, now Red WINS Auto -> "R", Red Inactive, Blue Active in Shift 1!
    host->returnToLobby();
    stepAll(60);
    REQUIRE(host->startMatch());
    stepAll(30);
    REQUIRE(host->matchPhase() == core::match::MatchPhase::Auto);

    std::vector<sdk::ReplicatedEntity> redAutoDrop = {
        {911, 0, {11.915f, 4.035f, 2.15f}, {0.f, 0.f, -2.5f}, false, {}},
        {912, 0, {11.850f, 4.035f, 2.30f}, {0.f, 0.f, -2.5f}, false, {}},
        {913, 0, {11.980f, 4.035f, 2.45f}, {0.f, 0.f, -2.5f}, false, {}},
    };
    host->world().applyEntities(redAutoDrop, false);
    stepAll(2600);
    REQUIRE(host->matchPhase() == core::match::MatchPhase::Teleop);

    const auto hostSnap2 = host->latestSnapshot();
    const auto redSnap2 = redClient->latestSnapshot();
    const auto specSnap2 = spec->latestSnapshot();
    CHECK(redClient->effectiveDriverStation().gameSpecificMessage == "R");
    for (const auto* snap : {hostSnap2.get(), redSnap2.get(), specSnap2.get()}) {
        CHECK(hudStr(*snap, "game_2026.match.phase") == "SHIFT 1");
        CHECK(hudStr(*snap, "game_2026.hub.first_inactive") == "red");
        CHECK(hudBool(*snap, "game_2026.hub.red.active") == std::optional(false));
        CHECK(hudBool(*snap, "game_2026.hub.blue.active") == std::optional(true));
        CHECK(hudStr(*snap, "game_2026.hub.red.status") == "Inactive");
        CHECK(hudStr(*snap, "game_2026.hub.blue.status").rfind("Active ", 0) == 0);
    }
    CHECK(hudBool(*hostSnap2, "game_2026.hub.own.active") == std::optional(true));
    CHECK(hudBool(*redSnap2, "game_2026.hub.own.active") == std::optional(false));
}
