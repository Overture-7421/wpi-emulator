#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/plugins/game_2027/april_tags.h"
#include "wpiemu/plugins/game_2027/config.h"
#include "wpiemu/plugins/game_2027/field_dimensions.h"
#include "wpiemu/plugins/game_2027/field_layout.h"
#include "wpiemu/plugins/game_2027/game_sounds.h"
#include "wpiemu/plugins/game_2027/game_state.h"
#include "wpiemu/plugins/game_2027/game_ui.h"
#include "wpiemu/plugins/game_2027/game_values.h"
#include "wpiemu/plugins/game_2027/plugin.h"
#include "wpiemu/plugins/game_2027/plugin_info.h"
#include "wpiemu/plugins/game_2027/zones.h"
#include "wpiemu/sdk/game/builtin_plugins.h"
#include "wpiemu/sdk/game/plugin_registry.h"
#include "wpiemu/sdk/game/robot_directory.h"
#include "wpiemu/sdk/testing/fake_sim_environment.h"

using namespace wpiemu::sdk;
using namespace wpiemu::plugins::game_2027;

namespace {

class MultiRobotDir final : public IRobotDirectory {
public:
    std::vector<RobotView> list;
    std::span<const RobotView> robots() const override { return list; }
};

RobotConfig makeTestRobotConfig(bool withPress = true) {
    RobotConfig cfg;
    cfg.name = "test_bot";
    cfg.chassis.sizeM = {0.72f, 0.72f, 0.14f};
    cfg.chassis.massKg = 50.f;

    ZoneConfig pickup;
    pickup.id = "intake";
    pickup.kind = std::string(zone_kind::kPickup);
    pickup.sizeM = {0.60f, 0.70f, 0.50f};
    pickup.local = {{0.40f, 0.f, 0.25f}, Quat::identity()};
    pickup.properties = Value::makeObject();
    pickup.properties["pieceType"] = Value("any");
    pickup.properties["maxCapacity"] = Value(3);
    cfg.zones.push_back(pickup);

    ZoneConfig launcher;
    launcher.id = "launcher";
    launcher.kind = std::string(zone_kind::kLauncher);
    launcher.local = {{0.30f, 0.f, 0.60f}, Quat::identity()};
    launcher.properties = Value::makeObject();
    launcher.properties["pieceType"] = Value("boulder");
    launcher.properties["fixedExitSpeedMps"] = Value(10.0);
    cfg.zones.push_back(launcher);

    if (withPress) {
        ZoneConfig press;
        press.id = "plank_press";
        press.kind = std::string(zone_kind::kPlankPress);
        press.sizeM = {0.40f, 0.40f, 0.40f};
        press.local = {{0.50f, 0.f, 0.50f}, Quat::identity()};
        press.properties = Value::makeObject();
        press.properties["pressForceN"] = Value(900.0);
        cfg.zones.push_back(press);
    }
    return cfg;
}

}  // namespace

TEST_CASE("game_2027 registers cleanly, declares 20/3/100+60 timing, 16 AprilTags, and legal starts") {
    GamePluginRegistry registry;
    REQUIRE(registerBuiltinGamePlugins(registry).ok());
    const IGameModule* mod = registry.findByYear(2027);
    REQUIRE(mod != nullptr);
    CHECK(mod->metadata().id == "game_2027");
    REQUIRE(mod->matchTiming().has_value());
    CHECK(mod->matchTiming()->autoS == doctest::Approx(20.0));
    CHECK(mod->matchTiming()->gapS == doctest::Approx(3.0));
    CHECK(mod->matchTiming()->teleopS == doctest::Approx(100.0));
    CHECK(mod->matchTiming()->endgameS == doctest::Approx(60.0));
    CHECK(mod->matchTiming()->teleopTotalS() == doctest::Approx(160.0));

    // Verify no AprilTag panel or front viewing corridor intersects any field visual box.
    const FieldLayout layout = buildFieldLayout();
    const AprilTagLayout tagLayout = game2027AprilTagLayout();
    REQUIRE(tagLayout.tags.size() == 16);
    constexpr float kPanelHalfSideM = static_cast<float>(kFrcAprilTagSizeM) * (10.5f / 6.5f) * 0.5f;
    constexpr float kPanelBackDepthM = 0.008f;  // 7 mm panel + 1 mm gap behind decal
    constexpr float kFrontClearanceM = 0.15f;   // clear space directly in front of the tag face
    for (const AprilTag& tag : tagLayout.tags) {
        const Vec3 normal = tag.pose.transformVector({1.f, 0.f, 0.f});
        const Vec3 uAxis = tag.pose.transformVector({0.f, 1.f, 0.f});
        const Vec3 vAxis = tag.pose.transformVector({0.f, 0.f, 1.f});
        const Vec3 pMin = tag.pose.position - normal * kPanelBackDepthM -
                          Vec3{std::abs(uAxis.x) + std::abs(vAxis.x), std::abs(uAxis.y) + std::abs(vAxis.y),
                               std::abs(uAxis.z) + std::abs(vAxis.z)} *
                              kPanelHalfSideM;
        const Vec3 pMax = tag.pose.position + normal * kFrontClearanceM +
                          Vec3{std::abs(uAxis.x) + std::abs(vAxis.x), std::abs(uAxis.y) + std::abs(vAxis.y),
                               std::abs(uAxis.z) + std::abs(vAxis.z)} *
                              kPanelHalfSideM;
        const Vec3 tagMin{std::min(pMin.x, pMax.x), std::min(pMin.y, pMax.y), std::min(pMin.z, pMax.z)};
        const Vec3 tagMax{std::max(pMin.x, pMax.x), std::max(pMin.y, pMax.y), std::max(pMin.z, pMax.z)};

        for (const FieldVisual& v : layout.description.visuals) {
            if (v.kind != FieldVisual::Kind::Box) continue;
            const Vec3 vMin = v.pose.position - v.sizeM * 0.5f;
            const Vec3 vMax = v.pose.position + v.sizeM * 0.5f;
            const bool overlaps = (tagMin.x < vMax.x && tagMax.x > vMin.x) &&
                                  (tagMin.y < vMax.y && tagMax.y > vMin.y) &&
                                  (tagMin.z < vMax.z && tagMax.z > vMin.z);
            INFO("Tag " << tag.id << " overlaps visual " << v.name);
            CHECK_FALSE(overlaps);
        }
    }

    const AprilTagLayout tags = mod->aprilTagLayout();
    CHECK(tags.tags.size() == 16);
    CHECK(tags.fieldLengthM == doctest::Approx(dim::kFieldLengthM));
    CHECK(tags.fieldWidthM == doctest::Approx(dim::kFieldWidthM));

    ChassisSpec ch;
    ch.sizeM = {0.72f, 0.72f, 0.14f};
    const auto presets = mod->legalStartPresets(ch);
    REQUIRE(presets.size() == 6);
    for (const StartPosition& sp : presets) {
        CHECK(mod->validateStartPose(sp.alliance, sp.pose, ch).ok());
    }
    // Off-line start rejected
    CHECK_FALSE(mod->validateStartPose(Alliance::Blue, {6.0f, 4.0f, 0.f}, ch).ok());
}

TEST_CASE("game_2027 match clock tracks AUTO -> TELEOP -> ENDGAME -> FINAL") {
    MatchClock clock;
    proto::DsState ds;
    ds.dsAttached = true;
    ds.enabled = true;
    ds.mode = proto::RobotMode::Autonomous;
    ds.matchTimeS = 15.0;
    auto st = clock.update(ds, 0.005);
    CHECK(st.phase == MatchPhase::Auto);
    CHECK(st.autoPeriod);

    ds.mode = proto::RobotMode::Teleop;
    ds.matchTimeS = 120.0;
    st = clock.update(ds, 0.005);
    CHECK(st.phase == MatchPhase::Teleop);
    CHECK(st.phaseRemainingS == doctest::Approx(60.0));

    ds.matchTimeS = 59.5;
    st = clock.update(ds, 0.005);
    CHECK(st.phase == MatchPhase::EndGame);
    CHECK(st.phaseRemainingS == doctest::Approx(59.5));

    ds.enabled = false;
    ds.matchTimeS = 0.0;
    st = clock.update(ds, 0.005);
    CHECK(st.phase == MatchPhase::PostMatch);
}

TEST_CASE("game_2027 real Box3D field build, repeated reset, Plank press/tilt, 2-robot balance, and Diamond unlock") {
    auto world = wpiemu::core::physics::createBox3dWorld(PhysicsConfig{});
    REQUIRE(world != nullptr);

    auto fieldRes = Game2027Field::create(*world, buildFieldLayout());
    REQUIRE(fieldRes.ok());

    testing::FakeSimEnvironment env;
    RobotConfig redCfg = makeTestRobotConfig(true);
    RobotConfig blueCfg = makeTestRobotConfig(false);

    auto makeChassis = [&](Vec3 pos) {
        BodyDesc bd;
        bd.type = BodyType::Kinematic;
        bd.pose = {pos, Quat::identity()};
        BodyId b = world->createBody(bd);
        ShapeDesc sd;
        sd.geometry = BoxShape{{0.36f, 0.36f, 0.07f}};
        sd.category = layer::Robot;
        world->addShape(b, sd);
        return b;
    };

    BodyId redBody = makeChassis({dim::kRedStartLineXM, 4.0f, 0.15f});
    BodyId blueBody = makeChassis({dim::kBlueStartLineXM, 4.0f, 0.15f});

    MultiRobotDir dir;
    dir.list.push_back({RobotId{1}, "RedBot", proto::AllianceStation::Red1, redBody, &redCfg, nullptr, &env.driverStation, true, true, false, {}, {}, 0});
    dir.list.push_back({RobotId{2}, "BlueBot", proto::AllianceStation::Blue1, blueBody, &blueCfg, nullptr, &env.driverStation, true, false, false, {}, {}, 0});

    GameConfig gcfg;
    gcfg.preloadCount = 0;  // unloaded so G409 is satisfied on the Plank
    gcfg.plankBalanceHoldS = 0.5;
    gcfg.humanPlayersEnabled = true;
    gcfg.hpFirstTossS = 0.2;

    SimContextServices svcs{*world, env.clock, env.hub, env.logger, redCfg, env.rng, env.driverStation, redBody, nullptr,
                            nullptr, &env.sounds, &dir};
    SimContext ctx(svcs);

    Game2027State state(ctx, gcfg, buildFieldLayout());
    state.reset(ctx);
    state.reset(ctx);
    CHECK(state.plankAngleRad() == doctest::Approx(0.0));
    CHECK_FALSE(state.diamondsUnlocked());

    // Verify all 44 Boulders stay seated on top of the enclosure railings (none fall off on spawn)
    for (int i = 0; i < 100; ++i) world->step(0.005f);
    std::vector<ReplicatedEntity> settled;
    state.exportEntities(settled);
    int bouldersOnRail = 0;
    for (const ReplicatedEntity& e : settled) {
        if (e.group == 0 && e.position.z > 0.25f) ++bouldersOnRail;
    }
    CHECK(bouldersOnRail == 44);

    // Enter AUTO: Plank remains locked level and Human Players do NOT toss during AUTO
    env.driverStation.enabled = true;
    env.driverStation.mode = proto::RobotMode::Autonomous;
    env.driverStation.matchTimeS = 19.0;
    world->setPose(redBody, {{dim::kHalfLengthM + 1.4f, dim::kHalfWidthM, 0.25f}, Quat::identity()});
    for (int i = 0; i < 60; ++i) {
        world->step(0.005f);
        state.step(ctx, 0.005);
    }
    CHECK(state.plankAngleRad() == doctest::Approx(0.0));
    CHECK_FALSE(state.milestones().hpTossed);
    CHECK(state.milestones().leftLine);
    CHECK(state.scoring(Alliance::Red).autoScore >= 4);

    // Enter TELEOP: Human Players toss reserve Boulders during TELEOP
    env.driverStation.mode = proto::RobotMode::Teleop;
    env.driverStation.matchTimeS = 120.0;
    for (int i = 0; i < 60; ++i) {
        world->step(0.005f);
        state.step(ctx, 0.005);
    }
    CHECK(state.milestones().hpTossed);
    CHECK(state.plankAngleRad() == doctest::Approx(0.0));

    // Enter ENDGAME: Red presses +X end down -> Plank tilts toward +kPlankMaxTiltRad
    env.driverStation.mode = proto::RobotMode::Teleop;
    env.driverStation.matchTimeS = 55.0;
    for (int i = 0; i < 160; ++i) {
        world->step(0.005f);
        state.step(ctx, 0.005);
    }
    CHECK(state.milestones().endgameEntered);
    CHECK(state.milestones().plankPressed);
    CHECK(state.plankAngleRad() > 0.15);

    // Now place both robots symmetrically on THE PLANK (unloaded) -> Plank levels & balances!
    redCfg.zones.clear();
    world->setPose(redBody, {{dim::kHalfLengthM + 0.9f, dim::kHalfWidthM, 0.85f}, Quat::identity()});
    world->setPose(blueBody, {{dim::kHalfLengthM - 0.9f, dim::kHalfWidthM, 0.85f}, Quat::identity()});
    for (int i = 0; i < 300; ++i) {
        world->step(0.005f);
        state.step(ctx, 0.005);
    }
    CHECK(state.plankBalanced());
    CHECK(state.diamondsUnlocked());
    CHECK(state.scoring(Alliance::Red).endgameScore == 15);
    CHECK(state.scoring(Alliance::Blue).endgameScore == 15);

    // Replication export/apply round-trips oriented entities including the Plank deck
    std::vector<ReplicatedEntity> exported;
    state.exportEntities(exported);
    CHECK(exported.size() >= 100);
    const auto groups = state.replicatedEntityGroups();
    REQUIRE(groups.size() == 5);
    CHECK_FALSE(groups[0].oriented);
    CHECK(groups[1].oriented);
    CHECK(groups[4].oriented);

    // Snapshot publishes oriented entities & HUD
    SnapshotBuilder sb;
    state.publish(sb);
    auto snap = sb.build();
    CHECK(snap->entityGroups().size() == 5);
    CHECK(snap->hudValue(hud::kPlankStatus) != nullptr);
    CHECK(snap->hudValue(hud::kChecklist) != nullptr);

    world->destroyBody(redBody);
    world->destroyBody(blueBody);
    fieldRes.value().reset();
}
