#include <doctest/doctest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "wpiemu/core/match/actuator_source.h"
#include "wpiemu/core/match/manual_brain.h"
#include "wpiemu/core/match/match_controller.h"
#include "wpiemu/core/match/match_world.h"
#include "wpiemu/core/mechanisms/mechanism_templates.h"
#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/core/physics/chassis_simulator.h"
#include "wpiemu/sdk/game/builtin_plugins.h"
#include "wpiemu/sdk/game/default_field.h"

using namespace wpiemu;

namespace {

struct TestRegistries {
    sdk::GamePluginRegistry plugins;
    sdk::MechanismFactory mechanisms;
    sdk::DrivetrainRegistry drivetrains;
    sdk::TireModelRegistry tireModels;

    TestRegistries() {
        (void)sdk::registerBuiltinGamePlugins(plugins);
        (void)core::physics::registerPhysicsComponents(drivetrains, tireModels);
        (void)core::mechanisms::registerGenericMechanisms(mechanisms);
    }
};

struct RecordingSoundSink final : sdk::ISoundCueSink {
    std::vector<std::string> cues;
    void post(sdk::SoundCue cue) override { cues.push_back(std::move(cue.id)); }
};

sdk::RobotConfig makeSwerveRobot(bool withRollerAndZones = false) {
    sdk::RobotConfig cfg;
    cfg.name = "SwerveBot";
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
    if (withRollerAndZones) {
        sdk::MechanismConfig roller;
        roller.id = "intake";
        roller.type = "mechanism";
        cfg.mechanisms.push_back(roller);

        sdk::ZoneConfig pickup;
        pickup.id = "pickup_zone";
        pickup.kind = "game_2026.pickup";
        pickup.sizeM = {0.6f, 0.8f, 0.5f};
        pickup.local.position = {0.4f, 0.f, 0.15f};
        sdk::ZoneCondition cond;
        cond.mechanismId = "intake";
        cond.value = sdk::value_name::kVelocity;
        cond.op = sdk::ConditionOp::Above;
        cond.threshold = 1.0;
        cond.absolute = true;
        pickup.activation.conditions.push_back(cond);
        cfg.zones.push_back(pickup);

        sdk::ZoneConfig shooter;
        shooter.id = "shooter_zone";
        shooter.kind = "game_2026.shooter";
        shooter.sizeM = {0.2f, 0.2f, 0.2f};
        shooter.local.position = {0.3f, 0.f, 0.5f};
        shooter.properties["fixedExitSpeedMps"] = 9.0;
        shooter.properties["fireRateHz"] = 20.0;
        sdk::ZoneCondition scond;
        scond.mechanismId = "intake";
        scond.value = sdk::value_name::kVelocity;
        scond.op = sdk::ConditionOp::Below;
        scond.threshold = -1.0;
        scond.absolute = false;
        shooter.activation.conditions.push_back(scond);
        cfg.zones.push_back(shooter);
    }
    return cfg;
}

std::array<sdk::proto::JoystickState, 6> makeStick(float yAxis, std::uint32_t buttons = 0) {
    std::array<sdk::proto::JoystickState, 6> s{};
    s[0].present = true;
    s[0].axes = {0.f, yAxis, 0.f, 0.f, 0.f, 0.f};
    s[0].buttons = buttons;
    s[0].buttonCount = 12;
    return s;
}

}  // namespace

TEST_CASE("MatchController runs full Practice timeline with sound cues and disconnect disable") {
    RecordingSoundSink sounds;
    core::match::MatchTimelineConfig cfg;
    cfg.countdownSeconds = 1.0;
    cfg.autoSeconds = 2.0;
    cfg.gapSeconds = 1.0;
    cfg.teleopSeconds = 3.0;

    core::match::MatchController ctrl(cfg, &sounds);
    CHECK(ctrl.phase() == core::match::MatchPhase::Lobby);
    CHECK_FALSE(ctrl.active());

    sdk::SimTimeUs now = 0;
    ctrl.startMatch(now);
    CHECK(ctrl.phase() == core::match::MatchPhase::Countdown);
    CHECK_FALSE(ctrl.dsForRobot(sdk::proto::AllianceStation::Blue1, true).enabled);

    // Step through 1.0 s countdown -> Auto
    now += sdk::secondsToUs(1.0);
    ctrl.step(sdk::secondsToUs(1.0), now);
    CHECK(ctrl.phase() == core::match::MatchPhase::Auto);
    CHECK(ctrl.dsForRobot(sdk::proto::AllianceStation::Blue1, true).enabled);
    CHECK(ctrl.dsForRobot(sdk::proto::AllianceStation::Blue1, true).mode == sdk::proto::RobotMode::Autonomous);
    // Disconnected robot stays disabled while match continues
    CHECK_FALSE(ctrl.dsForRobot(sdk::proto::AllianceStation::Red1, false).enabled);

    // Step through 2.0 s auto -> Gap
    now += sdk::secondsToUs(2.0);
    ctrl.step(sdk::secondsToUs(2.0), now);
    CHECK(ctrl.phase() == core::match::MatchPhase::Gap);
    CHECK_FALSE(ctrl.dsForRobot(sdk::proto::AllianceStation::Blue1, true).enabled);

    // Step through 1.0 s gap -> Teleop
    now += sdk::secondsToUs(1.0);
    ctrl.step(sdk::secondsToUs(1.0), now);
    CHECK(ctrl.phase() == core::match::MatchPhase::Teleop);
    CHECK(ctrl.dsForRobot(sdk::proto::AllianceStation::Blue1, true).enabled);
    CHECK(ctrl.dsForRobot(sdk::proto::AllianceStation::Blue1, true).mode == sdk::proto::RobotMode::Teleop);

    // Step through 3.0 s teleop -> Ended
    now += sdk::secondsToUs(3.0);
    ctrl.step(sdk::secondsToUs(3.0), now);
    CHECK(ctrl.phase() == core::match::MatchPhase::Ended);
    CHECK_FALSE(ctrl.active());
    REQUIRE(sounds.cues.size() == 4);
    CHECK(sounds.cues[0] == sdk::sound_cue::kMatchStart);
    CHECK(sounds.cues[1] == sdk::sound_cue::kAutoEnd);
    CHECK(sounds.cues[2] == sdk::sound_cue::kTeleopStart);
    CHECK(sounds.cues[3] == sdk::sound_cue::kMatchEnd);

    // Abort sounds foghorn
    sounds.cues.clear();
    ctrl.returnToLobby();
    ctrl.startMatch(now);
    ctrl.abortMatch(now);
    CHECK(ctrl.phase() == core::match::MatchPhase::Ended);
    CHECK(ctrl.eStopped());
    REQUIRE(sounds.cues.size() == 1);
    CHECK(sounds.cues[0] == sdk::sound_cue::kMatchStopped);

    // Untimed free-play Auto / Teleop / Test modes: stay enabled indefinitely (matchTimeS == -1) until Disable or E-Stop.
    sounds.cues.clear();
    ctrl.returnToLobby();
    ctrl.startFreeMode(sdk::proto::RobotMode::Autonomous, now);
    CHECK(ctrl.phase() == core::match::MatchPhase::FreeAuto);
    CHECK(ctrl.active());
    ctrl.step(sdk::secondsToUs(60.0), now + sdk::secondsToUs(60.0));  // never expires
    CHECK(ctrl.phase() == core::match::MatchPhase::FreeAuto);
    const auto freeAutoDs = ctrl.dsForRobot(sdk::proto::AllianceStation::Blue1, true);
    CHECK(freeAutoDs.enabled);
    CHECK(freeAutoDs.mode == sdk::proto::RobotMode::Autonomous);
    CHECK(freeAutoDs.matchTimeS == doctest::Approx(-1.0));
    CHECK(sounds.cues.empty());

    ctrl.disableFreeMode();
    CHECK(ctrl.phase() == core::match::MatchPhase::Lobby);
    CHECK_FALSE(ctrl.active());
    CHECK(sounds.cues.empty());

    ctrl.startFreeMode(sdk::proto::RobotMode::Teleop, now);
    CHECK(ctrl.phase() == core::match::MatchPhase::FreeTeleop);
    CHECK(ctrl.dsForRobot(sdk::proto::AllianceStation::Red1, true).mode == sdk::proto::RobotMode::Teleop);
    CHECK(ctrl.dsForRobot(sdk::proto::AllianceStation::Red1, true).enabled);
    ctrl.abortMatch(now);
    CHECK(ctrl.phase() == core::match::MatchPhase::Ended);
    REQUIRE(sounds.cues.size() == 1);
    CHECK(sounds.cues[0] == sdk::sound_cue::kMatchStopped);
}

TEST_CASE("2026 REBUILT preserves Auto score across the Auto-to-Teleop Gap") {
    TestRegistries reg;
    RecordingSoundSink sounds;
    core::match::MatchWorldParts parts;
    parts.world = core::physics::createBox3dWorld();
    parts.mechanisms = &reg.mechanisms;
    parts.drivetrains = &reg.drivetrains;
    parts.tireModels = &reg.tireModels;
    parts.plugins = &reg.plugins;
    parts.gamePluginId = "game_2026";
    parts.sounds = &sounds;
    auto mw = core::match::MatchWorld::build(std::move(parts)).value();

    core::match::RobotSpawnSpec spec;
    spec.displayName = "RedScorer";
    spec.station = sdk::proto::AllianceStation::Red1;
    spec.config = makeSwerveRobot(true);
    spec.isLocal = true;
    const auto rid = mw->addRobot(std::move(spec)).value();

    core::match::MatchTimelineConfig tl;
    tl.countdownSeconds = 0.05;
    tl.autoSeconds = 1.0;
    tl.gapSeconds = 0.5;
    tl.teleopSeconds = 1.0;
    core::match::MatchController ctrl(tl, &sounds);
    ctrl.startMatch(mw->clock().simTimeUs());

    auto stepTicks = [&](int count) {
        for (int i = 0; i < count; ++i) {
            const std::string gmsg = mw->gameSpecificMessage().value_or(std::string{});
            mw->setRobotDriverStation(rid, ctrl.dsForRobot(sdk::proto::AllianceStation::Red1, true, gmsg));
            mw->tick();
            ctrl.step(mw->clock().fixedStepUs(), mw->clock().simTimeUs());
        }
    };

    // Enter Auto (past 0.05 s countdown)
    stepTicks(15);
    REQUIRE(ctrl.phase() == core::match::MatchPhase::Auto);

    // Drop 3 fuel balls directly above the Red hub opening so they score during Auto
    // (Red hub center x = 11.915 m, y = 4.035 m, opening height ~1.83 m)
    std::vector<sdk::ReplicatedEntity> drop = {
        {901, 0, {11.915f, 4.035f, 2.15f}, {0.f, 0.f, -2.5f}, false, {}},
        {902, 0, {11.850f, 4.035f, 2.30f}, {0.f, 0.f, -2.5f}, false, {}},
        {903, 0, {11.980f, 4.035f, 2.45f}, {0.f, 0.f, -2.5f}, false, {}},
    };
    mw->applyEntities(drop, false);

    // Step until Auto ends and we are inside Gap
    stepTicks(200);
    REQUIRE(ctrl.phase() == core::match::MatchPhase::Gap);
    const int autoRedScore = mw->gameState()->allianceScores().first;
    REQUIRE(autoRedScore >= 1);
    CHECK(ctrl.dsForRobot(sdk::proto::AllianceStation::Red1, true).matchTimeS >= 0.0);

    // Step through the rest of Gap into Teleop: Auto score must NOT be wiped!
    stepTicks(120);
    REQUIRE(ctrl.phase() == core::match::MatchPhase::Teleop);
    CHECK(mw->gameState()->allianceScores().first == autoRedScore);
    // Match result chime must not fire prematurely during Gap
    CHECK(std::find(sounds.cues.begin(), sounds.cues.end(), sdk::sound_cue::kMatchResult) == sounds.cues.end());
}

TEST_CASE("MatchWorld runs 2v3 and 3v3 offline matches with robot-vs-robot contact and plain field") {
    TestRegistries reg;
    core::match::MatchWorldParts parts;
    parts.world = core::physics::createBox3dWorld();
    parts.mechanisms = &reg.mechanisms;
    parts.drivetrains = &reg.drivetrains;
    parts.tireModels = &reg.tireModels;
    parts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };

    auto worldRes = core::match::MatchWorld::build(std::move(parts));
    REQUIRE(worldRes.ok());
    auto& mw = *worldRes.value();

    // Spawn 6 robots (3v3), Blue1 & Red1 face each other on the midline so they collide
    const sdk::proto::AllianceStation stations[6] = {
        sdk::proto::AllianceStation::Blue1, sdk::proto::AllianceStation::Blue2, sdk::proto::AllianceStation::Blue3,
        sdk::proto::AllianceStation::Red1,  sdk::proto::AllianceStation::Red2,  sdk::proto::AllianceStation::Red3,
    };
    std::vector<sdk::RobotId> ids;
    for (int i = 0; i < 6; ++i) {
        core::match::RobotSpawnSpec spec;
        spec.displayName = "Bot" + std::to_string(i + 1);
        spec.station = stations[i];
        spec.config = makeSwerveRobot();
        spec.isLocal = (i == 0);
        if (i == 0) spec.startPose = sdk::RobotStartPose{6.0f, 4.0f, 0.0f};
        if (i == 3) spec.startPose = sdk::RobotStartPose{8.5f, 4.0f, sdk::kPiF};
        auto brain = std::make_unique<core::match::ManualBrain>(core::match::ManualInputMap::defaultFor(spec.config));
        if (i == 0) brain->setExternalJoysticks(makeStick(-1.0f));  // Blue1 drives +X toward Red1
        spec.actuatorSource = std::move(brain);
        auto idRes = mw.addRobot(std::move(spec));
        REQUIRE(idRes.ok());
        ids.push_back(idRes.value());
    }
    // 7th robot rejected
    {
        core::match::RobotSpawnSpec extra;
        extra.config = makeSwerveRobot();
        CHECK_FALSE(mw.addRobot(std::move(extra)).ok());
    }

    sdk::proto::DsState enabledDs;
    enabledDs.enabled = true;
    enabledDs.mode = sdk::proto::RobotMode::Teleop;
    for (auto id : ids) mw.setRobotDriverStation(id, enabledDs);

    const float red1StartX = mw.poseOf(ids[3]).position.x;
    for (int t = 0; t < 350; ++t) mw.tick();  // 1.75 s: Blue1 crosses 2.5 m and pushes Red1!
    const float red1EndX = mw.poseOf(ids[3]).position.x;
    CHECK(red1EndX > red1StartX + 0.25f);  // Red1 was physically pushed along +X!

    auto snap = mw.buildSnapshot(false, {true, "Teleop", 120.0, 0, 0});
    REQUIRE(snap->robots().size() == 6);
    CHECK(snap->robots()[0].isLocal);
    CHECK(snap->matchInfo().active);
}

TEST_CASE("MatchWorld with 2026 plugin tracks per-robot fuel and reconciles entities across replicas") {
    TestRegistries reg;

    auto make2026World = [&]() {
        core::match::MatchWorldParts parts;
        parts.world = core::physics::createBox3dWorld();
        parts.mechanisms = &reg.mechanisms;
        parts.drivetrains = &reg.drivetrains;
        parts.tireModels = &reg.tireModels;
        parts.plugins = &reg.plugins;
        parts.gamePluginId = "game_2026";
        return core::match::MatchWorld::build(std::move(parts)).value();
    };

    auto host = make2026World();
    auto replica = make2026World();

    // Add 2 robots on opposite alliances with intake/shooter zones
    core::match::RobotSpawnSpec b1;
    b1.id = sdk::RobotId{1};
    b1.displayName = "BlueShooter";
    b1.station = sdk::proto::AllianceStation::Blue1;
    b1.config = makeSwerveRobot(true);
    b1.isLocal = true;
    auto b1Brain = std::make_unique<core::match::ManualBrain>(core::match::ManualInputMap::defaultFor(b1.config));
    b1Brain->setExternalJoysticks(makeStick(0.0f, 1u << 1));  // Button 2 = reverse roller => triggers shooter!
    b1.actuatorSource = std::move(b1Brain);

    core::match::RobotSpawnSpec r1;
    r1.id = sdk::RobotId{2};
    r1.displayName = "RedIdle";
    r1.station = sdk::proto::AllianceStation::Red1;
    r1.config = makeSwerveRobot(true);

    REQUIRE(host->addRobot(std::move(b1)).ok());
    REQUIRE(host->addRobot(std::move(r1)).ok());

    sdk::proto::DsState ds;
    ds.enabled = true;
    ds.mode = sdk::proto::RobotMode::Teleop;
    ds.matchTimeS = 100.0;
    host->setRobotDriverStation(sdk::RobotId{1}, ds);
    host->setRobotDriverStation(sdk::RobotId{2}, ds);

    const auto fuelBefore1 = host->gameState()->gameValueForRobot(sdk::RobotId{1}, "game_2026.fuel.count");
    const auto fuelBefore2 = host->gameState()->gameValueForRobot(sdk::RobotId{2}, "game_2026.fuel.count");
    REQUIRE(fuelBefore1.has_value());
    REQUIRE(fuelBefore2.has_value());
    CHECK(*fuelBefore1 > 0.0);
    CHECK(*fuelBefore2 == *fuelBefore1);

    // Step host: BlueShooter spins reverse and fires fuel while RedIdle keeps its preload
    for (int t = 0; t < 100; ++t) host->tick();
    const auto fuelAfter1 = host->gameState()->gameValueForRobot(sdk::RobotId{1}, "game_2026.fuel.count");
    const auto fuelAfter2 = host->gameState()->gameValueForRobot(sdk::RobotId{2}, "game_2026.fuel.count");
    REQUIRE(fuelAfter1.has_value());
    REQUIRE(fuelAfter2.has_value());
    CHECK(*fuelAfter1 < *fuelBefore1);
    CHECK(*fuelAfter2 == *fuelBefore2);

    // Export dynamic entities from host and apply onto another world
    std::vector<sdk::ReplicatedEntity> hostEntities;
    host->exportEntities(hostEntities);
    CHECK(hostEntities.size() > 300);

    replica->applyEntities(hostEntities, true);
    std::vector<sdk::ReplicatedEntity> replicaEntities;
    replica->exportEntities(replicaEntities);
    CHECK(replicaEntities.size() == hostEntities.size());
}

TEST_CASE("MatchWorld proxy buffer rejects stale sequences and stale poseEpochs and damps on hold timeout") {
    TestRegistries reg;
    core::match::MatchWorldParts parts;
    parts.world = core::physics::createBox3dWorld();
    parts.mechanisms = &reg.mechanisms;
    parts.drivetrains = &reg.drivetrains;
    parts.tireModels = &reg.tireModels;
    parts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };
    parts.proxyHoldTimeoutUs = 100'000;  // 100 ms timeout
    auto mw = core::match::MatchWorld::build(std::move(parts)).value();

    core::match::RobotSpawnSpec spec;
    spec.displayName = "RemoteProxy";
    spec.station = sdk::proto::AllianceStation::Blue1;
    spec.config = makeSwerveRobot();
    spec.startPose = sdk::RobotStartPose{2.0f, 3.0f, 0.0f};
    spec.isProxy = true;
    const auto pid = mw->addRobot(std::move(spec)).value();

    sdk::proto::DsState ds;
    ds.enabled = true;
    ds.station = sdk::proto::AllianceStation::Blue1;
    REQUIRE(mw->setRobotDriverStation(pid, ds));

    core::match::RemoteOwnerStateFrame f5;
    f5.sequence = 5;
    f5.poseEpoch = 1;
    f5.clientNetTimeUs = 10'000;
    f5.pose = {{4.f, 3.f, 0.2f}, sdk::Quat::identity()};
    f5.linearVelocity = {2.f, 0.f, 0.f};
    CHECK(mw->pushRemoteOwnerState(pid, f5, 10'000));
    CHECK(mw->lastRemoteOwnerSequence(pid) == 5);

    core::match::RemoteOwnerStateFrame f4 = f5;
    f4.sequence = 4;
    CHECK_FALSE(mw->pushRemoteOwnerState(pid, f4, 15'000));  // stale sequence -> ignored

    mw->setCurrentNetTimeUs(50'000);
    mw->tick();
    REQUIRE(mw->robots().size() == 1);
    CHECK(mw->robots()[0].hasOwnerKinematics);
    CHECK(mw->robots()[0].ownerPose.position.x == doctest::Approx(4.f));

    // Advance poseEpoch -> older frames rejected until new epoch arrives
    CHECK(mw->advancePoseEpoch() == 2);
    CHECK_FALSE(mw->pushRemoteOwnerState(pid, f5, 60'000));
    mw->setCurrentNetTimeUs(60'000);
    mw->tick();
    CHECK_FALSE(mw->robots()[0].hasOwnerKinematics);

    // Push frame on epoch 2 -> accepted, then times out after 100 ms
    f5.poseEpoch = 2;
    f5.sequence = 1;
    CHECK(mw->pushRemoteOwnerState(pid, f5, 70'000));
    mw->setCurrentNetTimeUs(250'000);
    mw->tick();
    CHECK_FALSE(mw->robots()[0].hasOwnerKinematics);
}

TEST_CASE("MatchWorld proxy robots skip local drivetrain braking and enforce field safety bounds") {
    TestRegistries reg;
    core::match::MatchWorldParts parts;
    parts.world = core::physics::createBox3dWorld();
    parts.mechanisms = &reg.mechanisms;
    parts.drivetrains = &reg.drivetrains;
    parts.tireModels = &reg.tireModels;
    parts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };
    auto mw = core::match::MatchWorld::build(std::move(parts)).value();

    core::match::RobotSpawnSpec proxySpec;
    proxySpec.displayName = "RemoteProxy";
    proxySpec.station = sdk::proto::AllianceStation::Blue1;
    proxySpec.config = makeSwerveRobot();
    proxySpec.startPose = sdk::RobotStartPose{5.0f, 4.0f, 0.0f};
    proxySpec.isProxy = true;
    const auto pid = mw->addRobot(std::move(proxySpec)).value();

    // Proxy wheels always report airborne = true so RobotRig keeps them anchored to chassis-local hubs
    const auto wheels = mw->wheelsOf(pid);
    REQUIRE(wheels.size() == 4);
    for (const auto& w : wheels) CHECK(w.airborne);

    // Out-of-bounds body is automatically recovered back inside the field instead of vanishing!
    mw->world().setPose(mw->bodyOf(pid), {{-5.0f, 4.0f, -3.0f}, sdk::Quat::identity()});
    mw->tick();
    const auto recovered = mw->takeSafetyRecoveredRobots();
    REQUIRE(recovered.size() == 1);
    CHECK(recovered[0] == pid);
    CHECK(mw->isPoseWithinFieldBounds(mw->poseOf(pid)));
}

TEST_CASE("MatchWorld multi-robot physics is deterministic across Box3D worker counts") {
    TestRegistries reg;
    auto runWithWorkers = [&](int workers) {
        sdk::PhysicsConfig pcfg;
        pcfg.workerCount = workers;
        core::match::MatchWorldParts parts;
        parts.world = core::physics::createBox3dWorld(pcfg);
        parts.mechanisms = &reg.mechanisms;
        parts.drivetrains = &reg.drivetrains;
        parts.tireModels = &reg.tireModels;
        parts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };
        auto mw = core::match::MatchWorld::build(std::move(parts)).value();

        core::match::RobotSpawnSpec a;
        a.station = sdk::proto::AllianceStation::Blue1;
        a.config = makeSwerveRobot();
        a.startPose = sdk::RobotStartPose{5.0f, 4.0f, 0.0f};
        auto brain = std::make_unique<core::match::ManualBrain>(core::match::ManualInputMap::defaultFor(a.config));
        brain->setExternalJoysticks(makeStick(-1.0f));
        a.actuatorSource = std::move(brain);

        core::match::RobotSpawnSpec b;
        b.station = sdk::proto::AllianceStation::Red1;
        b.config = makeSwerveRobot();
        b.startPose = sdk::RobotStartPose{6.5f, 4.0f, sdk::kPiF};

        auto idA = mw->addRobot(std::move(a)).value();
        auto idB = mw->addRobot(std::move(b)).value();
        sdk::proto::DsState ds;
        ds.enabled = true;
        mw->setRobotDriverStation(idA, ds);
        mw->setRobotDriverStation(idB, ds);
        for (int t = 0; t < 200; ++t) mw->tick();
        return mw->world().stateHash();
    };
    const auto h1 = runWithWorkers(1);
    const auto h2 = runWithWorkers(2);
    const auto h4 = runWithWorkers(4);
    CHECK(h1 == h2);
    CHECK(h1 == h4);
}

TEST_CASE("M1 offline verification: uneven 2v3 full Practice timeline on 2026 REBUILT completes cleanly") {
    TestRegistries reg;
    RecordingSoundSink sounds;
    core::match::MatchWorldParts parts;
    parts.world = core::physics::createBox3dWorld();
    parts.mechanisms = &reg.mechanisms;
    parts.drivetrains = &reg.drivetrains;
    parts.tireModels = &reg.tireModels;
    parts.plugins = &reg.plugins;
    parts.gamePluginId = "game_2026";
    parts.sounds = &sounds;
    auto mw = core::match::MatchWorld::build(std::move(parts)).value();

    const sdk::proto::AllianceStation stations[5] = {
        sdk::proto::AllianceStation::Blue1, sdk::proto::AllianceStation::Blue2,
        sdk::proto::AllianceStation::Red1,  sdk::proto::AllianceStation::Red2,
        sdk::proto::AllianceStation::Red3,
    };
    std::vector<sdk::RobotId> ids;
    for (int i = 0; i < 5; ++i) {
        core::match::RobotSpawnSpec spec;
        spec.displayName = "Team" + std::to_string(i + 1);
        spec.station = stations[i];
        spec.config = makeSwerveRobot(true);
        spec.isLocal = (i == 0);
        auto brain = std::make_unique<core::match::ManualBrain>(core::match::ManualInputMap::defaultFor(spec.config));
        brain->setExternalJoysticks(makeStick(-0.5f, i == 0 ? (1u << 1) : 0u));
        spec.actuatorSource = std::move(brain);
        ids.push_back(mw->addRobot(std::move(spec)).value());
    }

    core::match::MatchTimelineConfig tl;
    tl.countdownSeconds = 0.2;
    tl.autoSeconds = 0.5;
    tl.gapSeconds = 0.2;
    tl.teleopSeconds = 0.5;
    core::match::MatchController ctrl(tl, &sounds);
    ctrl.startMatch(mw->clock().simTimeUs());

    // Disconnect Red3 mid-match and verify match still completes
    for (int tick = 0; tick < 320; ++tick) {
        if (tick == 120) mw->setRobotConnected(ids[4], false);
        const std::string gmsg = mw->gameSpecificMessage().value_or(std::string{});
        for (std::size_t i = 0; i < ids.size(); ++i) {
            const bool conn = (i != 4) || (tick < 120);
            mw->setRobotDriverStation(ids[i], ctrl.dsForRobot(stations[i], conn, gmsg));
        }
        mw->tick();
        ctrl.step(mw->clock().fixedStepUs(), mw->clock().simTimeUs());
    }
    CHECK(ctrl.phase() == core::match::MatchPhase::Ended);
    auto snap = mw->buildSnapshot(false, ctrl.snapshotInfo());
    CHECK(snap->robots().size() == 5);
    CHECK_FALSE(snap->robots()[4].connected);
    CHECK(snap->entityGroups().size() == 1);
    CHECK(snap->entityGroups()[0].entityIds.size() == snap->entityGroups()[0].positions.size());
}

TEST_CASE("RobotSimulation parity: SimulationSession and 1-robot MatchWorld produce identical physics and feedback") {
    TestRegistries reg;
    const sdk::RobotConfig cfg = makeSwerveRobot(true);
    const sdk::RobotStartPose start{4.0f, 3.0f, 0.25f};

    // Build solo SimulationSession
    core::runtime::SessionParts soloParts;
    soloParts.config = cfg;
    soloParts.world = core::physics::createBox3dWorld();
    soloParts.mechanisms = &reg.mechanisms;
    soloParts.drivetrains = &reg.drivetrains;
    soloParts.tireModels = &reg.tireModels;
    soloParts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };
    auto solo = core::runtime::SessionBuilder::build(std::move(soloParts)).value();
    solo->setStartPlacement(start);
    solo->reset();

    // Build 1-robot MatchWorld with identical config, field, coupling, and start pose
    core::match::MatchWorldParts matchParts;
    matchParts.world = core::physics::createBox3dWorld();
    matchParts.mechanisms = &reg.mechanisms;
    matchParts.drivetrains = &reg.drivetrains;
    matchParts.tireModels = &reg.tireModels;
    matchParts.fallbackField = [](sdk::IPhysicsWorld& w) { return sdk::createDefaultField(w); };
    matchParts.seed = cfg.sim.seed;
    auto mw = core::match::MatchWorld::build(std::move(matchParts)).value();

    core::match::RobotSpawnSpec spec;
    spec.displayName = "ParityBot";
    spec.station = sdk::proto::AllianceStation::Blue1;
    spec.config = cfg;
    spec.startPose = start;
    spec.isLocal = true;
    const auto rid = mw->addRobot(std::move(spec)).value();

    sdk::proto::DsState ds;
    ds.enabled = true;
    ds.station = sdk::proto::AllianceStation::Blue1;
    solo->setDriverStation(ds);
    mw->setRobotDriverStation(rid, ds);

    // Drive the same wheel voltage through DeviceHub on both paths
    for (const auto& w : cfg.drivetrain.spec.wheels) {
        const sdk::SlotAddress driveSlot{sdk::slot_owner::kDrivetrain, sdk::driveSlotName(w.name, 0)};
        solo->hub().setDirectSlotVoltage(driveSlot, 6.0);
        mw->hubOf(rid)->setDirectSlotVoltage(driveSlot, 6.0);
    }

    sdk::proto::SensorFrame soloFrame, matchFrame;
    for (int t = 0; t < 100; ++t) {
        solo->tick(soloFrame, t == 99);
        mw->tick();
        if (t == 99) CHECK(mw->buildSensorFrameFor(rid, matchFrame, true));
    }

    const sdk::Pose3 soloPose = solo->world().pose(solo->chassisBody());
    const sdk::Pose3 matchPose = mw->poseOf(rid);
    CHECK(soloPose.position.x == doctest::Approx(matchPose.position.x).epsilon(1e-5));
    CHECK(soloPose.position.y == doctest::Approx(matchPose.position.y).epsilon(1e-5));
    CHECK(soloPose.rotation.yaw() == doctest::Approx(matchPose.rotation.yaw()).epsilon(1e-5));
    CHECK(soloFrame.batteryVoltageV == doctest::Approx(matchFrame.batteryVoltageV).epsilon(1e-5));
    CHECK(soloFrame.batteryCurrentA == doctest::Approx(matchFrame.batteryCurrentA).epsilon(1e-5));
    CHECK(soloFrame.tick == matchFrame.tick);
    CHECK(soloFrame.simTimeUs == matchFrame.simTimeUs);
}
