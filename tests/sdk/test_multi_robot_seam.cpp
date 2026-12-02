#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/core/physics/chassis_simulator.h"
#include "wpiemu/sdk/config/remote_spec_limits.h"
#include "wpiemu/sdk/core/clock.h"
#include "wpiemu/sdk/core/ids.h"
#include "wpiemu/sdk/game/game_state.h"
#include "wpiemu/sdk/game/robot_directory.h"
#include "wpiemu/sdk/physics/drive_kinematics.h"
#include "wpiemu/sdk/telemetry/snapshot.h"
#include "wpiemu/sdk/testing/fake_robot_directory.h"

using namespace wpiemu;

namespace {

sdk::DrivetrainSpec makeMecanumSpec() {
    sdk::DrivetrainSpec spec;
    spec.kind = sdk::drivetrain_kind::kMecanum;
    spec.tireModel = "brush";
    const sdk::Vec3 pos[4] = {{0.3f, 0.3f, 0.05f}, {0.3f, -0.3f, 0.05f}, {-0.3f, 0.3f, 0.05f}, {-0.3f, -0.3f, 0.05f}};
    const char* names[4] = {"fl", "fr", "bl", "br"};
    for (int i = 0; i < 4; ++i) {
        sdk::WheelSpec w;
        w.name = names[i];
        w.kind = sdk::WheelKind::Mecanum;
        w.positionM = pos[i];
        w.radiusM = 0.0762f;
        w.driveGearRatio = 8.45f;
        spec.wheels.push_back(w);
    }
    return spec;
}

}  // namespace

TEST_CASE("SDK RobotDirectory exposes local primary and lookup by id") {
    sdk::testing::FakeRobotDirectory dir;
    CHECK(dir.primary() == nullptr);

    sdk::RobotView r1;
    r1.id = sdk::RobotId{1};
    r1.station = sdk::proto::AllianceStation::Red1;
    r1.displayName = "RemoteRed";

    sdk::RobotView r2;
    r2.id = sdk::RobotId{2};
    r2.station = sdk::proto::AllianceStation::Blue2;
    r2.displayName = "LocalBlue";
    r2.isLocal = true;

    dir.add(r1);
    dir.add(r2);
    REQUIRE(dir.robots().size() == 2);
    REQUIRE(dir.primary() != nullptr);
    CHECK(dir.primary()->id == sdk::RobotId{2});
    CHECK(dir.primary()->alliance() == sdk::Alliance::Blue);
    REQUIRE(dir.find(sdk::RobotId{1}) != nullptr);
    CHECK(dir.find(sdk::RobotId{1})->alliance() == sdk::Alliance::Red);
    CHECK(dir.remove(sdk::RobotId{1}));
    CHECK(dir.find(sdk::RobotId{1}) == nullptr);
}

TEST_CASE("SDK SnapshotBuilder carries multi-robot snapshots and match info") {
    sdk::SnapshotBuilder builder;
    sdk::RobotSnapshot rs;
    rs.id = sdk::RobotId{3};
    rs.displayName = "Bot3";
    rs.station = sdk::proto::AllianceStation::Blue1;
    rs.isLocal = true;
    rs.chassis.pose.position = {2.f, 3.f, 0.2f};
    builder.addRobot(rs);
    builder.setMatchInfo({true, "Auto", 14.5, 12, 9});

    auto snap = builder.build();
    REQUIRE(snap->robots().size() == 1);
    CHECK(snap->robots()[0].id == sdk::RobotId{3});
    CHECK(snap->robots()[0].displayName == "Bot3");
    CHECK(snap->matchInfo().active);
    CHECK(snap->matchInfo().phase == "Auto");
    CHECK(snap->matchInfo().redScore == 12);
    CHECK(snap->matchInfo().blueScore == 9);
}

TEST_CASE("RemoteSpecLimits detects and clamps out-of-range remote robot configs") {
    sdk::RobotConfig cfg;
    cfg.chassis.massKg = 500.f;
    cfg.chassis.sizeM = {3.f, 0.05f, 4.f};
    cfg.battery.nominalVoltageV = 30.0;
    sdk::WheelSpec w;
    w.name = "w0";
    w.radiusM = 0.5f;
    w.driveGearRatio = 0.1f;
    w.tire.mu = 9.0f;
    cfg.drivetrain.spec.wheels.push_back(w);

    auto issues = sdk::validateRemoteRobotSpec(cfg);
    CHECK(issues.size() >= 6);

    sdk::clampRemoteRobotSpec(cfg);
    CHECK(sdk::validateRemoteRobotSpec(cfg).empty());
}

TEST_CASE("Drive kinematics drive a real mecanum ChassisSimulator in NWU +X, +Y, and +CCW") {
    sdk::DrivetrainRegistry drivetrains;
    sdk::TireModelRegistry tireModels;
    REQUIRE(core::physics::registerPhysicsComponents(drivetrains, tireModels).ok());

    const sdk::DrivetrainSpec spec = makeMecanumSpec();
    sdk::ChassisSpec chassis;
    chassis.massKg = 45.f;
    chassis.sizeM = {0.7f, 0.7f, 0.2f};
    chassis.comHeightM = 0.18f;

    auto runDirection = [&](sdk::ChassisSpeeds cmd) {
        auto world = core::physics::createBox3dWorld();
        sdk::BodyDesc floor;
        floor.type = sdk::BodyType::Static;
        const auto floorId = world->createBody(floor);
        sdk::ShapeDesc floorShape;
        floorShape.geometry = sdk::BoxShape{{20.f, 20.f, 0.5f}};
        floorShape.local.position = {0.f, 0.f, -0.5f};
        world->addShape(floorId, floorShape);

        core::physics::ChassisSimulatorArgs args{*world, chassis, spec, drivetrains, tireModels, {}, {},
                                                 {0.f, 0.f, -static_cast<float>(sdk::kDefaultGravityMps2)}};
        auto bot = core::physics::ChassisSimulator::create(args).value();
        const auto sp = sdk::computeWheelSetpoints(spec, cmd, 4.0);
        std::vector<sdk::WheelCommand> wcmd(4);
        for (std::size_t i = 0; i < 4; ++i)
            wcmd[i].driveVoltageV = std::clamp(sp[i].linearSpeedMps * 3.0, -12.0, 12.0);
        for (int t = 0; t < 120; ++t) bot->step(wcmd, 0.005f);
        return bot->pose();
    };

    const sdk::Pose3 fwd = runDirection({2.0, 0.0, 0.0});
    CHECK(fwd.position.x > 0.3f);
    CHECK(std::abs(fwd.position.y) < 0.05f);

    const sdk::Pose3 left = runDirection({0.0, 2.0, 0.0});
    CHECK(left.position.y > 0.15f);
    CHECK(std::abs(left.position.x) < 0.05f);

    const sdk::Pose3 ccw = runDirection({0.0, 0.0, 2.0});
    CHECK(ccw.rotation.yaw() > 0.2f);
}
