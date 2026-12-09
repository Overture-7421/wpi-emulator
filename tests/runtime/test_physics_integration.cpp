// Wiring test: the session over the REAL physics module (Box3D world, brush tire, swerve drivetrain, chassis coupling).
// Compiled only where core/physics is part of the build; the unit tests above use the sdk fakes.
#if __has_include("wpiemu/core/physics/box3d_world.h")

#include <doctest/doctest.h>

#include "runtime_fixtures.h"
#include "wpiemu/core/physics/box3d_world.h"
#include "wpiemu/core/physics/chassis_simulator.h"
#include "wpiemu/core/runtime/physics_wiring.h"
#include "wpiemu/sdk/mechanisms/motion_config.h"

using namespace wpiemu::sdk;
using namespace wpiemu::core::runtime;
namespace physics = wpiemu::core::physics;
using wpiemu::test_runtime::Registries;
using wpiemu::test_runtime::sampleConfig;
using wpiemu::test_runtime::sixWheelTank;
using wpiemu::sdk::testing::talonFxAnnounce;

namespace {

// What a session over the real physics module borrows; it must outlive the session.
struct PhysicsRegistries {
    Registries reg;  // brings the roller mechanism + plugin registry; drivetrains/tires come from core/physics
    DrivetrainRegistry drivetrains;
    TireModelRegistry tires;

    PhysicsRegistries() { REQUIRE(physics::registerPhysicsComponents(drivetrains, tires).ok()); }
};

// A session over a real Box3D world for `c`, standing on a static slab whose top face is at z = 0.
std::unique_ptr<SimulationSession> buildSessionOnFloor(PhysicsRegistries& registries, const RobotConfig& c) {
    SessionParts parts;
    parts.world = physics::createBox3dWorld(c.sim.physics);
    REQUIRE(parts.world != nullptr);
    parts.config = c;
    parts.mechanisms = &registries.reg.mechanisms;
    parts.drivetrains = &registries.drivetrains;
    parts.tireModels = &registries.tires;
    parts.chassisBuilder = physicsChassisBuilder();
    parts.coupling = std::make_unique<PhysicsCouplingDriver>();
    auto built = SessionBuilder::build(std::move(parts));
    REQUIRE_MESSAGE(built.ok(), (built.ok() ? "" : built.error().message));
    std::unique_ptr<SimulationSession> session = std::move(built).value();

    BodyDesc floor;
    floor.type = BodyType::Static;
    floor.pose.position = Vec3{0.f, 0.f, -0.5f};
    const BodyId floorBody = session->world().createBody(floor);
    ShapeDesc slab;
    slab.geometry = BoxShape{Vec3{30.f, 30.f, 0.5f}};
    slab.material = Material{0.8f, 0.f, 0.f};
    slab.category = layer::Field;
    REQUIRE(session->world().addShape(floorBody, slab).valid());
    return session;
}

}  // namespace

TEST_CASE("integration: the session drives a real Box3D swerve robot from hub voltages") {
    PhysicsRegistries registries;

    RobotConfig c = sampleConfig();
    c.sim.physics = PhysicsConfig{};  // real gravity
    c.drivetrain.spec.kind = "swerve";
    c.drivetrain.spec.tireModel = "brush";
    c.drivetrain.mappings.clear();
    int can = 1;
    for (WheelSpec& w : c.drivetrain.spec.wheels) {
        w.kind = WheelKind::Swerve;
        w.steered = true;
        w.positionM.z = w.radiusM;
        c.drivetrain.mappings.push_back({{slot_owner::kDrivetrain, w.name + ".drive"}, DeviceKey{"phoenix6", "talonfx", can, "rio", -1}});
        c.drivetrain.mappings.push_back({{slot_owner::kDrivetrain, steerSlotName(w.name)}, DeviceKey{"phoenix6", "talonfx", can + 10, "rio", -1}});
        c.drivetrain.mappings.push_back({{slot_owner::kDrivetrain, steerEncoderSlotName(w.name)},
                                         DeviceKey{"phoenix6", "cancoder", can + 20, "rio", -1}});
        ++can;
    }
    c.mechanisms.clear();
    c.robotMappings.clear();

    const auto session = buildSessionOnFloor(registries, c);
    SimulationSession& s = *session;

    // devices: drive talons 1..4 (runtime ids 101..104), steer talons 11..14 (111..114)
    for (std::uint32_t i = 0; i < 4; ++i) {
        s.hub().onAnnounce(talonFxAnnounce(101 + i, static_cast<int>(i) + 1));
        s.hub().onAnnounce(talonFxAnnounce(111 + i, static_cast<int>(i) + 11));
        s.hub().onAnnounce(
            wpiemu::test_runtime::cancoderAnnounce(121 + i, static_cast<int>(i) + 21));
    }
    CHECK(s.hub().loopbackSet().loopback.empty());

    proto::ActuatorFrame outputs;
    for (std::uint32_t i = 0; i < 4; ++i) {
        outputs.samples.push_back({DeviceId{101 + i}, 1, 6.0});  // drive motorVoltage
        outputs.samples.push_back({DeviceId{111 + i}, 1, 0.0});  // steer
    }
    s.hub().onActuatorFrame(outputs);

    proto::SensorFrame out;
    double firstDrivePosition = 0.0, lastDrivePosition = 0.0;
    for (int i = 0; i < 200; ++i) {
        s.tick(out, i == 0);
        for (const auto& sample : out.samples)
            if (sample.device == DeviceId{101} && sample.signal == 3) {  // rotorPosition of the front-left drive motor
                if (firstDrivePosition == 0.0) firstDrivePosition = sample.value;
                lastDrivePosition = sample.value;
            }
    }
    const Vec3 v = s.world().linearVelocity(s.chassisBody());
    const Pose3 pose = s.world().pose(s.chassisBody());
    CHECK(v.x > 0.2f);                      // driving forward
    CHECK(pose.position.x > 0.05f);
    CHECK(std::abs(pose.position.y) < 0.3f);
    CHECK(pose.position.z > 0.05f);         // still on the floor, not through it or flying
    CHECK(pose.position.z < 0.5f);
    CHECK(lastDrivePosition > firstDrivePosition);  // wheel feedback reaches the hub as rotor rotations
    CHECK(s.battery().voltageV() < 12.6);
    CHECK(s.mechanisms().all().empty());
    const auto snap = s.buildSnapshot(false, true);
    CHECK(snap->wheels().size() == 4);
    CHECK(snap->chassis().pose.position.x == pose.position.x);

    outputs.samples[1].value = 2.0;
    s.hub().onActuatorFrame(outputs);
    for (int i = 0; i < 20; ++i) s.tick(out, true);
    const auto& azimuth = s.drivetrain()->wheelStates().front();
    CHECK(std::abs(azimuth.steerAngleRad) > 0.01);
    bool positionSeen = false, velocitySeen = false;
    for (const auto& sample : out.samples) {
        if (sample.device != DeviceId{121}) continue;
        if (sample.signal == 0) {
            positionSeen = true;
            CHECK(sample.value == doctest::Approx(azimuth.steerAngleRad / kTwoPi));
        }
        if (sample.signal == 1) {
            velocitySeen = true;
            CHECK(sample.value == doctest::Approx(azimuth.steerOmegaRadPerSec / kTwoPi));
        }
    }
    CHECK(positionSeen);
    CHECK(velocitySeen);
    s.reset();
    CHECK(s.clock().tickIndex() == 0);
    s.tick(out, true);
    for (const auto& sample : out.samples)
        if (sample.device == DeviceId{121}) CHECK(sample.value == doctest::Approx(0.0));
    CHECK(std::abs(s.world().pose(s.chassisBody()).position.x) < 0.01f);
}

TEST_CASE("integration: two motors move and turn a six-contact linked tank in Box3D") {
    PhysicsRegistries registries;
    RobotConfig c = sixWheelTank();
    c.motionLinks = tankMotionLinks(c).value();
    const auto session = buildSessionOnFloor(registries, c);
    SimulationSession& s = *session;
    s.hub().onAnnounce(talonFxAnnounce(101, 1));
    s.hub().onAnnounce(talonFxAnnounce(102, 2));
    proto::ActuatorFrame outputs;
    outputs.samples = {{DeviceId{101}, 1, 4.0}, {DeviceId{102}, 1, 4.0}};
    s.hub().onActuatorFrame(outputs);
    proto::SensorFrame frame;
    for (int i = 0; i < 200; ++i) s.tick(frame, true);
    CHECK(s.world().pose(s.chassisBody()).position.x > 0.05f);
    const auto wheels = s.drivetrain()->wheelStates();
    REQUIRE(wheels.size() == 6);
    for (std::size_t i : {0u, 2u, 3u, 5u}) {
        const std::size_t source = i < 3 ? 1 : 4;
        CHECK(wheels[i].driveWheelAngleRad == doctest::Approx(wheels[source].driveWheelAngleRad));
        CHECK(wheels[i].driveWheelOmegaRadPerSec ==
              doctest::Approx(wheels[source].driveWheelOmegaRadPerSec));
        CHECK(wheels[i].driveMotorCurrentA == 0);
        CHECK(wheels[i].normalLoadN > 0);
    }
    outputs.samples[0].value = -3.0;
    outputs.samples[1].value = 3.0;
    s.hub().onActuatorFrame(outputs);
    for (int i = 0; i < 200; ++i) s.tick(frame, true);
    CHECK(std::abs(s.world().angularVelocity(s.chassisBody()).z) > 0.01f);
}

TEST_CASE("integration: drive-steer couplingGearRatio adds steer-coupled rotor rotations and velocity") {
    PhysicsRegistries registries;
    RobotConfig c = sampleConfig();
    c.sim.physics = PhysicsConfig{};
    c.drivetrain.spec.kind = "swerve";
    c.drivetrain.spec.tireModel = "brush";
    c.drivetrain.mappings.clear();
    constexpr float kCouple = 3.5714285f;
    int can = 1;
    for (WheelSpec& w : c.drivetrain.spec.wheels) {
        w.kind = WheelKind::Swerve;
        w.steered = true;
        w.positionM.z = w.radiusM;
        w.couplingGearRatio = kCouple;
        c.drivetrain.mappings.push_back(
            {{slot_owner::kDrivetrain, w.name + ".drive"}, DeviceKey{"phoenix6", "talonfx", can, "rio", -1}});
        c.drivetrain.mappings.push_back(
            {{slot_owner::kDrivetrain, steerSlotName(w.name)}, DeviceKey{"phoenix6", "talonfx", can + 10, "rio", -1}});
        ++can;
    }
    c.mechanisms.clear();
    c.robotMappings.clear();

    const auto session = buildSessionOnFloor(registries, c);
    SimulationSession& s = *session;
    for (std::uint32_t i = 0; i < 4; ++i) {
        s.hub().onAnnounce(talonFxAnnounce(101 + i, static_cast<int>(i) + 1));
        s.hub().onAnnounce(talonFxAnnounce(111 + i, static_cast<int>(i) + 11));
    }

    // Drive voltage = 0, steer voltage = 4 V on front-left module only.
    proto::ActuatorFrame outputs;
    outputs.samples = {{DeviceId{101}, 1, 0.0}, {DeviceId{111}, 1, 4.0}};
    s.hub().onActuatorFrame(outputs);

    proto::SensorFrame out;
    for (int i = 0; i < 40; ++i) s.tick(out, true);

    const WheelSpec& flSpec = c.drivetrain.spec.wheels.front();
    const WheelState& fl = s.drivetrain()->wheelStates().front();
    REQUIRE(std::abs(fl.steerAngleRad) > 0.1);
    REQUIRE(std::abs(fl.steerOmegaRadPerSec) > 0.5);
    // Shorted 0 V brake on the coupled drive motor pulls the wheel backward against positive azimuth rotation.
    CHECK(fl.driveWheelOmegaRadPerSec < -0.05);

    double rotorPosRot = 0.0, rotorVelRps = 0.0;
    bool posSeen = false, velSeen = false;
    for (const auto& sample : out.samples) {
        if (sample.device != DeviceId{101}) continue;
        if (sample.signal == 3) {
            rotorPosRot = sample.value;
            posSeen = true;
        } else if (sample.signal == 4) {
            rotorVelRps = sample.value;
            velSeen = true;
        }
    }
    REQUIRE(posSeen);
    REQUIRE(velSeen);
    const double expectedPosRot =
        (fl.driveWheelAngleRad * flSpec.driveGearRatio + fl.steerAngleRad * kCouple) / kTwoPi;
    const double expectedVelRps =
        (fl.driveWheelOmegaRadPerSec * flSpec.driveGearRatio + fl.steerOmegaRadPerSec * kCouple) / kTwoPi;
    CHECK(rotorPosRot == doctest::Approx(expectedPosRot).epsilon(1e-4));
    CHECK(rotorVelRps == doctest::Approx(expectedVelRps).epsilon(1e-4));
}

TEST_CASE("integration: terrain ramp patch tilts swerve chassis and drives IMU pitch") {
    PhysicsRegistries registries;
    RobotConfig c = sampleConfig();
    c.sim.physics = PhysicsConfig{};
    c.drivetrain.spec.kind = "swerve";
    c.drivetrain.spec.tireModel = "brush";
    c.drivetrain.mappings.clear();
    int can = 1;
    for (WheelSpec& w : c.drivetrain.spec.wheels) {
        w.kind = WheelKind::Swerve;
        w.steered = true;
        w.positionM.z = w.radiusM;
        c.drivetrain.mappings.push_back(
            {{slot_owner::kDrivetrain, w.name + ".drive"}, DeviceKey{"phoenix6", "talonfx", can, "rio", -1}});
        c.drivetrain.mappings.push_back(
            {{slot_owner::kDrivetrain, steerSlotName(w.name)}, DeviceKey{"phoenix6", "talonfx", can + 10, "rio", -1}});
        ++can;
    }
    c.mechanisms.clear();
    c.robotMappings = {{{slot_owner::kRobot, slot_owner::kRobotImuSlot}, DeviceKey{"phoenix6", "pigeon2", 20, "rio", -1}, false}};

    TerrainPatch bump;
    bump.name = "test_bump";
    bump.centerM = Vec3{1.4f, 0.f, 0.f};
    bump.lengthM = 1.6f;
    bump.widthM = 3.0f;
    bump.ridgeHeightM = 0.16f;
    bump.plateauLengthM = 0.2f;
    bump.frictionScale = 0.6f;
    c.sim.terrainPatches.push_back(bump);

    CHECK(terrainFrictionScaleAt(c.sim.terrainPatches, Vec3{1.4f, 0.f, 0.1f}) == doctest::Approx(0.6f));
    CHECK(terrainFrictionScaleAt(c.sim.terrainPatches, Vec3{5.0f, 0.f, 0.f}) == doctest::Approx(1.0f));

    const auto session = buildSessionOnFloor(registries, c);
    SimulationSession& s = *session;
    for (std::uint32_t i = 0; i < 4; ++i) {
        s.hub().onAnnounce(talonFxAnnounce(101 + i, static_cast<int>(i) + 1));
        s.hub().onAnnounce(talonFxAnnounce(111 + i, static_cast<int>(i) + 11));
    }
    s.hub().onAnnounce(wpiemu::sdk::testing::pigeon2Announce(150, 20, "rad"));

    proto::ActuatorFrame outputs;
    for (std::uint32_t i = 0; i < 4; ++i) {
        outputs.samples.push_back({DeviceId{101 + i}, 1, 8.0});
        outputs.samples.push_back({DeviceId{111 + i}, 1, 0.0});
    }
    s.hub().onActuatorFrame(outputs);

    proto::SensorFrame out;
    float maxAbsPitchRad = 0.f;
    double maxAbsImuPitchRad = 0.0;
    float maxZ = 0.f;
    for (int i = 0; i < 450; ++i) {
        s.tick(out, true);
        const Pose3 pose = s.world().pose(s.chassisBody());
        maxAbsPitchRad = std::max(maxAbsPitchRad, std::fabs(pose.rotation.toEuler().pitchRad));
        maxZ = std::max(maxZ, pose.position.z);
        for (const auto& sample : out.samples) {
            if (sample.device == DeviceId{150} && sample.signal == 1) {
                maxAbsImuPitchRad = std::max(maxAbsImuPitchRad, std::fabs(sample.value));
            }
        }
    }
    CHECK(maxAbsPitchRad > 0.12f);  // > ~7 deg real 3D chassis tilt
    CHECK(maxAbsImuPitchRad == doctest::Approx(static_cast<double>(maxAbsPitchRad)).epsilon(0.05));
    CHECK(maxZ > c.chassis.comHeightM + 0.05f);
    CHECK(s.world().pose(s.chassisBody()).position.x > 1.8f);  // crossed past the bump
}

#endif
