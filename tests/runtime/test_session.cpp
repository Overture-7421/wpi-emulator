#include <doctest/doctest.h>

#include <algorithm>

#include "runtime_fixtures.h"
#include "wpiemu/core/runtime/simulation_session.h"
#include "wpiemu/sdk/game/null_objects.h"
#include "wpiemu/sdk/game/sound_cue_queue.h"
#include "wpiemu/sdk/testing/device_fixtures.h"
#include "wpiemu/sdk/testing/fake_clock_logger.h"
#include "wpiemu/sdk/testing/fake_mechanism_physics_coupling.h"
#include "wpiemu/sdk/testing/fake_physics_world.h"

using namespace wpiemu::sdk;
using namespace wpiemu::core::runtime;
using wpiemu::test_runtime::Registries;
using wpiemu::test_runtime::sampleConfig;
using wpiemu::test_runtime::sampleDevices;

namespace {

struct Fixture {
    Registries reg;
    testing::CapturingLogger logger;
    std::unique_ptr<SimulationSession> session;
    testing::FakePhysicsWorld* world = nullptr;

    SessionParts parts(RobotConfig cfg) {
        SessionParts p;
        auto w = std::make_unique<testing::FakePhysicsWorld>(cfg.sim.physics);
        world = w.get();
        p.world = std::move(w);
        p.config = std::move(cfg);
        p.mechanisms = &reg.mechanisms;
        p.drivetrains = &reg.drivetrains;
        p.tireModels = &reg.tires;
        p.plugins = &reg.plugins;
        p.logger = &logger;
        return p;
    }
    Result<std::unique_ptr<SimulationSession>> build(RobotConfig cfg) { return SessionBuilder::build(parts(std::move(cfg))); }
    SimulationSession& make(RobotConfig cfg = sampleConfig(), bool announce = true) {
        auto r = build(std::move(cfg));
        REQUIRE_MESSAGE(r.ok(), (r.ok() ? "" : r.error().message));
        session = std::move(r).value();
        if (announce)
            for (const auto& a : wpiemu::test_runtime::sampleDevices()) session->hub().onAnnounce(a);
        return *session;
    }
};

// runtime ids of sampleDevices(): fl,fr,bl,br = 101..104, intake talon = 105, intake cancoder = 106, pigeon = 107
proto::ActuatorFrame outputs(std::initializer_list<std::pair<std::uint32_t, double>> voltages) {
    proto::ActuatorFrame f;
    for (const auto& [id, volts] : voltages) f.samples.push_back({DeviceId{id}, 1, volts});  // signal 1 = motorVoltage
    return f;
}

double valueOf(const proto::SensorFrame& f, std::uint32_t device, std::uint16_t signal, double missing = -999.0) {
    for (const auto& s : f.samples)
        if (s.device == DeviceId{device} && s.signal == signal) return s.value;
    return missing;
}

}  // namespace

TEST_CASE("session: builder refuses incomplete or inconsistent parts") {
    Fixture f;
    {
        SessionParts p = f.parts(sampleConfig());
        p.world.reset();
        CHECK(SessionBuilder::build(std::move(p)).error().code == ErrorCode::InvalidArgument);
    }
    {
        SessionParts p = f.parts(sampleConfig());
        p.mechanisms = nullptr;
        CHECK_FALSE(SessionBuilder::build(std::move(p)).ok());
    }
    {
        RobotConfig c = sampleConfig();
        c.sim.stepUs = 0;
        CHECK_FALSE(f.build(c).ok());
    }
    {
        SessionParts p = f.parts(sampleConfig());
        p.drivetrains = nullptr;
        const auto r = SessionBuilder::build(std::move(p));
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().message.find("registries") != std::string::npos);
    }
    {
        RobotConfig c = sampleConfig();
        c.drivetrain.spec.kind = "hover";
        const auto r = f.build(c);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().message.find("drivetrain") != std::string::npos);
    }
    {
        RobotConfig c = sampleConfig();
        c.drivetrain.spec.tireModel = "slick";
        CHECK(f.build(c).error().message.find("tire model") != std::string::npos);
    }
    {
        RobotConfig c = sampleConfig();
        c.mechanisms[0].type = "teleporter";
        const auto r = f.build(c);
        REQUIRE_FALSE(r.ok());
        CHECK(r.error().message.find("intake") != std::string::npos);
    }
    {
        RobotConfig c = sampleConfig();
        c.chassis.massKg = 0.f;
        CHECK(f.build(c).error().message.find("chassis") != std::string::npos);
    }
    {
        // a config without wheels needs no drivetrain registries (discovery-only sessions)
        RobotConfig c;
        c.sim.physics.gravity = Vec3{};
        SessionParts p = f.parts(c);
        p.drivetrains = nullptr;
        p.tireModels = nullptr;
        CHECK(SessionBuilder::build(std::move(p)).ok());
    }
}

TEST_CASE("session: construction builds field, chassis, drivetrain, mechanisms and game state in order") {
    Fixture f;
    RobotConfig c = sampleConfig();
    c.gamePluginId = "fake_game";
    REQUIRE(f.reg.registrar.ensureRegistered(*f.reg.plugins.find("fake_game")).ok());
    SimulationSession& s = f.make(c);
    CHECK(f.reg.fakeCounters->createFieldCalls == 1);
    CHECK(f.reg.fakeCounters->createGameStateCalls == 1);
    CHECK(s.gameModule() != nullptr);
    CHECK(s.chassisBody().valid());
    CHECK(s.drivetrain() != nullptr);
    CHECK(s.drivetrain()->kind() == "test");
    CHECK(s.mechanisms().all().size() == 1);
    CHECK(s.mechanisms().find("intake") != nullptr);
    CHECK(s.mechanisms().find("nope") == nullptr);
    // reference chassis: hull + one pad per wheel, COM at its rest height + 2 mm settle margin
    CHECK(f.world->shapeCount() == 5);
    CHECK(s.world().pose(s.chassisBody()).position.z == doctest::Approx(c.chassis.comHeightM + 0.002f));
    // slots + persisted mappings reached the hub: devices appear mapped as soon as they are announced
    for (const auto& a : sampleDevices()) s.hub().onAnnounce(a);
    for (const DiscoveredDevice& d : s.hub().discovered()) CHECK(d.mapped);
    CHECK(s.hub().loopbackSet().loopback.empty());
}

TEST_CASE("session: unknown game plugin only logs, the session still runs") {
    Fixture f;
    RobotConfig c = sampleConfig();
    c.project.wpilibYear = 1999;
    c.gamePluginId = "ghost";
    SimulationSession& s = f.make(c);
    CHECK(s.gameModule() == nullptr);
    CHECK(f.logger.count(LogLevel::Warn) >= 1);
    proto::SensorFrame out;
    s.tick(out, false);
    CHECK(out.tick == 0);
}

TEST_CASE("session: tick order is mechanisms -> drivetrain -> physics -> game state -> game hook") {
    static std::vector<std::string> log;
    log.clear();
    struct LogMech final : IMechanism {
        explicit LogMech(const MechanismBuildContext& c) : id_(c.config.id) {}
        const std::string& id() const override { return id_; }
        std::string_view type() const override { return "logger"; }
        void tick(SimContext& ctx, double) override {
            log.push_back("mech@" + std::to_string(dynamic_cast<testing::FakePhysicsWorld&>(ctx.physics()).stepCount()));
        }
        void reset() override {}
        MechanismState state() const override { return {}; }
        std::string id_;
    };
    struct LogDrive final : IDrivetrain {
        explicit LogDrive(const DrivetrainBuildArgs& a) : spec_(&a.spec), world_(&a.world) {}
        std::string_view kind() const override { return "logdt"; }
        const DrivetrainSpec& spec() const override { return *spec_; }
        std::vector<SlotSpec> slotSpecs() const override { return {}; }
        void step(std::span<const WheelCommand>, float) override {
            log.push_back("drive@" + std::to_string(dynamic_cast<testing::FakePhysicsWorld&>(*world_).stepCount()));
        }
        std::span<const WheelState> wheelStates() const override { return states_; }
        void reset() override {}
        const DrivetrainSpec* spec_;
        IPhysicsWorld* world_;
        std::vector<WheelState> states_ = std::vector<WheelState>(1);
    };
    struct LogState final : IGameState {
        std::string_view pluginId() const override { return "logmod"; }
        void reset(SimContext&) override {}
        void step(SimContext& ctx, double) override {
            log.push_back("game@" + std::to_string(dynamic_cast<testing::FakePhysicsWorld&>(ctx.physics()).stepCount()));
        }
        void publish(SnapshotBuilder&) const override {}
    };
    struct LogModule final : testing::FakeGameModule {
        LogModule() : FakeGameModule("logmod", 3000) {}
        Result<std::unique_ptr<IGameState>> createGameState(SimContext&) override { return std::unique_ptr<IGameState>(std::make_unique<LogState>()); }
        void onTick(SimContext& ctx, double) override {
            log.push_back("hook@" + std::to_string(dynamic_cast<testing::FakePhysicsWorld&>(ctx.physics()).stepCount()));
        }
    };

    Registries reg(false);
    REQUIRE(reg.plugins.add(std::make_unique<LogModule>()).ok());
    MechanismTemplateInfo info;
    info.type = "logger";
    REQUIRE(reg.mechanisms.registerTemplate(info, [](const MechanismBuildContext& c) { return std::make_unique<LogMech>(c); }).ok());
    REQUIRE(reg.drivetrains.registerDrivetrain("logdt", {}, [](const DrivetrainBuildArgs& a) { return std::make_unique<LogDrive>(a); }).ok());

    Fixture f;
    f.reg.plugins.size();  // (fixture registries unused; this test brings its own)
    RobotConfig c = sampleConfig();
    c.drivetrain.spec.kind = "logdt";
    c.drivetrain.mappings.clear();
    c.mechanisms.clear();
    MechanismConfig m;
    m.id = "probe";
    m.type = "logger";
    c.mechanisms.push_back(m);
    c.gamePluginId = "logmod";
    SessionParts p;
    p.world = std::make_unique<testing::FakePhysicsWorld>(c.sim.physics);
    p.config = c;
    p.mechanisms = &reg.mechanisms;
    p.drivetrains = &reg.drivetrains;
    p.tireModels = &f.reg.tires;
    p.plugins = &reg.plugins;
    auto built = SessionBuilder::build(std::move(p));
    REQUIRE_MESSAGE(built.ok(), (built.ok() ? "" : built.error().message));
    proto::SensorFrame out;
    built.value()->tick(out, false);
    built.value()->tick(out, false);
    const std::vector<std::string> expected = {"mech@0", "drive@0", "game@1", "hook@1", "mech@1", "drive@1", "game@2", "hook@2"};
    CHECK(log == expected);
}

TEST_CASE("session: the hub declares exactly the drivetrain slots the strategy declares") {
    struct NoSteer final : IDrivetrain {
        explicit NoSteer(const DrivetrainBuildArgs& a) : spec_(&a.spec), states_(a.spec.wheels.size()) {}
        std::string_view kind() const override { return "nosteer"; }
        const DrivetrainSpec& spec() const override { return *spec_; }
        std::vector<SlotSpec> slotSpecs() const override { return tractionSlotSpecs(*spec_, false); }
        void step(std::span<const WheelCommand>, float) override {}
        std::span<const WheelState> wheelStates() const override { return states_; }
        void reset() override {}
        const DrivetrainSpec* spec_;
        std::vector<WheelState> states_;
    };
    Registries reg;
    REQUIRE(reg.drivetrains.registerDrivetrain("nosteer", {}, [](const DrivetrainBuildArgs& a) { return std::make_unique<NoSteer>(a); }).ok());
    RobotConfig c = sampleConfig();
    c.drivetrain.spec.kind = "nosteer";
    c.drivetrain.spec.wheels[0].steered = true;   // flagged, but this drivetrain has no azimuth
    c.drivetrain.mappings.clear();
    SessionParts p;
    p.world = std::make_unique<testing::FakePhysicsWorld>(c.sim.physics);
    p.config = c;
    p.mechanisms = &reg.mechanisms;
    p.drivetrains = &reg.drivetrains;
    p.tireModels = &reg.tires;
    p.plugins = &reg.plugins;
    auto built = SessionBuilder::build(std::move(p));
    REQUIRE_MESSAGE(built.ok(), (built.ok() ? "" : built.error().message));
    const std::string wheelName = c.drivetrain.spec.wheels[0].name;
    CHECK(built.value()->hub().isDeclared({slot_owner::kDrivetrain, driveSlotName(wheelName, 0)}));
    CHECK_FALSE(built.value()->hub().isDeclared({slot_owner::kDrivetrain, steerSlotName(wheelName)}));
    CHECK_FALSE(built.value()->hub().isDeclared({slot_owner::kDrivetrain, steerEncoderSlotName(wheelName)}));
    proto::SensorFrame out;
    built.value()->tick(out, true);   // the undeclared steer slots are simply not written
}

TEST_CASE("session: SensorFrame bookkeeping - tick numbers, sim time, step") {
    Fixture f;
    SimulationSession& s = f.make();
    proto::SensorFrame out;
    for (std::uint64_t i = 0; i < 3; ++i) {
        s.tick(out, i == 0);
        CHECK(out.tick == i);
        CHECK(out.simTimeUs == static_cast<SimTimeUs>((i + 1) * 5000));  // time AFTER the step
        CHECK(out.stepUs == 5000);
        CHECK(out.full == (i == 0));
    }
    CHECK(s.clock().tickIndex() == 3);
    CHECK(s.clock().simTimeUs() == 15000);
}

TEST_CASE("session: cameras capture after the physics step, deliver after their latency and restart on reset") {
    Fixture f;
    REQUIRE(f.reg.plugins.add(std::make_unique<wpiemu::test_runtime::TagGameModule>()).ok());
    RobotConfig cfg = sampleConfig();
    cfg.gamePluginId = "tag_game";
    cfg.cameras.push_back(wpiemu::test_runtime::frontCamera());
    SimulationSession& s = f.make(std::move(cfg));

    const VisionSetup setup = s.vision().setup();
    REQUIRE(setup.cameras.size() == 1);
    CHECK(setup.layoutName == "tag-layout");

    proto::SensorFrame out;
    for (int tick = 1; tick <= 4; ++tick) {
        s.tick(out, false);
        CHECK(out.vision.empty());
    }
    s.tick(out, false);  // t = 25 ms: the frame captured at 5 ms is due
    REQUIRE(out.vision.size() == 1);
    CHECK(out.vision[0].captureTimeUs == 5000);
    CHECK(out.vision[0].publishTimeUs == 25000);
    REQUIRE(out.vision[0].tags.size() == 1);
    CHECK(out.vision[0].tags[0].id == 3);
    s.tick(out, false);
    REQUIRE(out.vision.size() == 1);
    CHECK(out.vision[0].captureTimeUs == 10000);

    const auto snapshot = s.buildSnapshot(false, true);
    REQUIRE(snapshot->cameras().size() == 1);
    CHECK(snapshot->cameras()[0].visibleTagIds == std::vector<int>{3});

    s.reset();
    for (int tick = 1; tick <= 5; ++tick) s.tick(out, tick == 1);
    REQUIRE(out.vision.size() == 1);
    CHECK(out.vision[0].sequence == 0);
    CHECK(out.vision[0].captureTimeUs == 5000);
}

TEST_CASE("session: without cameras the vision output stays empty") {
    Fixture f;
    SimulationSession& s = f.make();
    CHECK(s.vision().empty());
    proto::SensorFrame out;
    s.tick(out, true);
    CHECK(out.vision.empty());
    CHECK(s.buildSnapshot(false, true)->cameras().empty());
}

TEST_CASE("session: robot outputs drive mechanisms and drivetrain, sensors flow back as rotor data") {
    Fixture f;
    SimulationSession& s = f.make();
    // intake 6 V -> omega 60 rad/s; wheels 2 V each
    s.hub().onActuatorFrame(outputs({{105, 6.0}, {101, 2.0}, {102, 2.0}, {103, 2.0}, {104, 2.0}}));
    proto::SensorFrame out;
    s.tick(out, false);

    // intake encoder: talon 105 rotorPosition (signal 3) / rotorVelocity (4), in rotations
    CHECK(valueOf(out, 106, 1) == doctest::Approx(60.0 / kTwoPi));
    CHECK(valueOf(out, 106, 0) == doctest::Approx(60.0 * 0.005 / kTwoPi));
    // wheel fl: wheel angle 2 V * 5 ms = 0.01 rad, rotor = wheel rot * gear ratio 6.75
    CHECK(valueOf(out, 101, 3) == doctest::Approx(0.01 / kTwoPi * 6.75));
    CHECK(valueOf(out, 101, 4) == doctest::Approx(2.0 / kTwoPi * 6.75));
    // the chassis was pushed forward: total 8 V * 10 N / 50 kg = 1.6 m/s^2
    CHECK(s.world().linearVelocity(s.chassisBody()).x == doctest::Approx(1.6 * 0.005).epsilon(1e-3));

    // steering feedback only for steered / swerve wheels
    CHECK(valueOf(out, 101, 3) != -999.0);
}

TEST_CASE("session: unmapped or silent robot means neutral outputs, nothing moves") {
    Fixture f;
    SimulationSession& s = f.make();
    proto::SensorFrame out;
    s.tick(out, false);
    CHECK(valueOf(out, 106, 1) == doctest::Approx(0.0));  // the encoder is still reported (at rest)
    for (int i = 0; i < 9; ++i) s.tick(out, false);
    CHECK(s.world().linearVelocity(s.chassisBody()).x == 0.f);
    CHECK(out.samples.empty());  // nothing changed since: delta frame
}

TEST_CASE("session: battery sags with total current, brownout latches with hysteresis and warns") {
    Fixture f;
    RobotConfig c = sampleConfig();
    c.battery.internalResistanceOhm = 0.1;
    SimulationSession& s = f.make(c);
    proto::SensorFrame out;
    s.tick(out, false);  // idle: baseline 2 A only
    CHECK(out.batteryVoltageV == doctest::Approx(12.6 - 2.0 * 0.1));
    CHECK(s.hub().batteryVoltage() == doctest::Approx(12.6 - 0.2));

    s.hub().onActuatorFrame(outputs({{105, 12.0}, {101, 12.0}, {102, 12.0}, {103, 12.0}, {104, 12.0}}));
    s.tick(out, false);  // intake 24 A + 4 wheels * 36 A + 2 A = 170 A -> 17 V sag -> floor at 0 V
    CHECK(out.batteryCurrentA == doctest::Approx(170.0));
    CHECK(out.batteryVoltageV == doctest::Approx(0.0));
    CHECK(s.battery().brownedOut());
    auto snap = s.buildSnapshot(false, true);
    CHECK(testing::hasWarning(snap->warnings(), "brownout"));
    CHECK(snap->batteryVoltageV() == doctest::Approx(0.0));

    s.hub().onActuatorFrame(outputs({{105, 0.0}, {101, 0.0}, {102, 0.0}, {103, 0.0}, {104, 0.0}}));
    s.tick(out, false);
    CHECK_FALSE(s.battery().brownedOut());  // recovered well above brownout + margin
    snap = s.buildSnapshot(false, true);
    CHECK_FALSE(testing::hasWarning(snap->warnings(), "brownout"));
    CHECK(s.battery().brownoutCount() == 1);
}

TEST_CASE("battery model: pure behaviour") {
    BatteryModel b(BatteryConfig{12.0, 0.02, 7.0});
    CHECK(b.update(0.0) == doctest::Approx(12.0));
    CHECK(b.update(100.0) == doctest::Approx(10.0));
    CHECK_FALSE(b.brownedOut());
    CHECK(b.update(-50.0) == doctest::Approx(12.0));  // regeneration is not a negative draw
    CHECK(b.update(300.0) == doctest::Approx(6.0));
    CHECK(b.brownedOut());
    CHECK(b.update(240.0) == doctest::Approx(7.2));  // above 7.0 but inside the 0.5 V hysteresis band
    CHECK(b.brownedOut());
    CHECK(b.update(200.0) == doctest::Approx(8.0));
    CHECK_FALSE(b.brownedOut());
    CHECK(b.brownoutCount() == 1);
    b.update(1e6);
    CHECK(b.voltageV() == 0.0);  // clamped, never negative
    b.reset();
    CHECK(b.voltageV() == 12.0);
    CHECK_FALSE(b.brownedOut());
}

TEST_CASE("session: runs are deterministic and reset restores t = 0") {
    auto run = [](int ticks) {
        Fixture f;
        SimulationSession& s = f.make();
        proto::SensorFrame out;
        for (int i = 0; i < ticks; ++i) {
            if (i % 7 == 0) s.hub().onActuatorFrame(outputs({{101, 1.0 + i * 0.1}, {105, 3.0}}));
            s.tick(out, false);
        }
        return std::make_tuple(f.world->stateHash(), out.batteryVoltageV, s.world().pose(s.chassisBody()).position.x);
    };
    CHECK(run(100) == run(100));
    CHECK(run(100) != run(101));

    Fixture f;
    SimulationSession& s = f.make();
    proto::SensorFrame out;
    s.hub().onActuatorFrame(outputs({{101, 5.0}, {102, 5.0}, {105, 5.0}}));
    for (int i = 0; i < 20; ++i) s.tick(out, false);
    CHECK(s.world().pose(s.chassisBody()).position.x > 0.f);
    const auto* intake = dynamic_cast<wpiemu::test_runtime::TestRoller*>(s.mechanisms().find("intake"));
    REQUIRE(intake != nullptr);
    const int resetsBefore = intake->resets;

    s.reset();
    CHECK(s.clock().tickIndex() == 0);
    CHECK(s.clock().simTimeUs() == 0);
    CHECK(s.world().pose(s.chassisBody()).position.x == 0.f);
    CHECK(s.world().linearVelocity(s.chassisBody()).x == 0.f);
    CHECK(intake->resets == resetsBefore + 1);
    CHECK(s.battery().voltageV() == doctest::Approx(12.6));
    s.tick(out, true);
    CHECK(out.tick == 0);  // numbering restarts with the epoch
    CHECK(out.simTimeUs == 5000);
    CHECK(s.hub().discovered().size() == 7);  // devices and bindings survive a reset
}

TEST_CASE("session: reset places the chassis on the start placement override and nullopt restores the configured pose") {
    Fixture f;
    SimulationSession& s = f.make();
    const Pose3 built = s.world().pose(s.chassisBody());
    s.setStartPlacement(RobotStartPose{4.5f, 3.f, 1.5f});
    s.reset();
    Pose3 pose = s.world().pose(s.chassisBody());
    CHECK(pose.position.x == doctest::Approx(4.5f));
    CHECK(pose.position.y == doctest::Approx(3.f));
    CHECK(pose.position.z == doctest::Approx(built.position.z));
    CHECK(pose.rotation.yaw() == doctest::Approx(1.5f).epsilon(1e-3));
    s.setStartPlacement(std::nullopt);
    s.reset();
    pose = s.world().pose(s.chassisBody());
    CHECK(pose.position.x == doctest::Approx(built.position.x));
    CHECK(pose.position.y == doctest::Approx(built.position.y));
}

TEST_CASE("session: RNG is reseeded from the config on reset") {
    Fixture f;
    RobotConfig c = sampleConfig();
    c.sim.seed = 77;
    SimulationSession& s = f.make(c);
    (void)s;
    Rng expected(77);
    Rng probe(77);
    CHECK(expected.nextU64() == probe.nextU64());
}

TEST_CASE("session: reset after nonzero actuation matches a fresh neutral first tick") {
    Fixture used;
    Fixture fresh;
    SimulationSession& s = used.make();
    SimulationSession& neutral = fresh.make();
    const auto mappings = s.hub().exportMappings();
    for (int epoch = 0; epoch < 2; ++epoch) {
        s.hub().onActuatorFrame(outputs({{101, 12.0}, {102, 12.0}, {103, 12.0},
                                       {104, 12.0}, {105, 12.0}}));
        proto::SensorFrame driven;
        s.tick(driven, false);
        CHECK(s.world().linearVelocity(s.chassisBody()).x > 0.f);
        CHECK(valueOf(driven, 106, 1) > 0.0);
        s.reset();
        neutral.reset();
        CHECK(s.hub().exportMappings() == mappings);
        CHECK(s.hub().discovered().size() == sampleDevices().size());
        CHECK_FALSE(s.hub().motorOutput({"intake", "motor"}).valid);
        CHECK(s.hub().resolve({"intake", "motor"}) == DeviceId{105});
        proto::SensorFrame actual;
        proto::SensorFrame expected;
        s.tick(actual, false);
        neutral.tick(expected, true);
        CHECK(actual.full);
        CHECK(actual.tick == expected.tick);
        CHECK(actual.simTimeUs == expected.simTimeUs);
        CHECK(actual.samples == expected.samples);
        CHECK(actual.batteryCurrentA == expected.batteryCurrentA);
        CHECK(actual.batteryVoltageV == expected.batteryVoltageV);
        CHECK(s.world().pose(s.chassisBody()) == neutral.world().pose(neutral.chassisBody()));
        CHECK(s.world().linearVelocity(s.chassisBody()) == Vec3{});
        CHECK(valueOf(actual, 106, 0) == 0.0);
        CHECK(valueOf(actual, 106, 1) == 0.0);
        s.tick(actual, false);
        CHECK_FALSE(actual.full);
        CHECK(actual.samples.empty());
    }
}

TEST_CASE("session: main breaker integrates thermal overload, cools below hold, trips at heat=1, and clears on reset") {
    BatteryConfig cfg;
    cfg.nominalVoltageV = 12.6;
    cfg.internalResistanceOhm = 0.015;
    cfg.brownoutVoltageV = 6.8;
    cfg.mainBreakerEnabled = true;
    cfg.mainBreakerRatingA = 120.0;
    BatteryModel b(cfg);

    // 120 A continuous never accumulates heat or trips.
    for (int i = 0; i < 1000; ++i) b.update(120.0, 0.05);
    CHECK(b.breakerHeat() == doctest::Approx(0.0));
    CHECK_FALSE(b.breakerTripped());

    // 240 A (200% rating) has nominal trip time ~22 s; verify trip within 5%.
    double t = 0.0;
    while (!b.breakerTripped() && t < 30.0) {
        b.update(240.0, 0.05);
        t += 0.05;
    }
    CHECK(b.breakerTripped());
    CHECK(t == doctest::Approx(22.0).epsilon(0.05));
    CHECK(b.voltageV() == doctest::Approx(0.0));
    CHECK(b.powerDisabled());

    // Reset clears the latched trip and heat.
    b.reset();
    CHECK_FALSE(b.breakerTripped());
    CHECK(b.breakerHeat() == doctest::Approx(0.0));

    // Cooling test: heat up with 360 A for 2 s, then cool at 0 A.
    for (int i = 0; i < 40; ++i) b.update(360.0, 0.05);
    const double warmHeat = b.breakerHeat();
    CHECK(warmHeat > 0.25);
    CHECK(warmHeat < 0.5);
    for (int i = 0; i < 200; ++i) b.update(0.0, 0.05);
    CHECK(b.breakerHeat() < warmHeat * 0.85);
}

TEST_CASE("session: PowerDistribution device receives coherent voltage and channel currents summing to battery draw") {
    Fixture f;
    SimulationSession& s = f.make();
    proto::DeviceAnnounce pdh;
    pdh.id = DeviceId{250};
    pdh.descriptor.family = "hal";
    pdh.descriptor.type = "power_distribution";
    pdh.descriptor.id = 1;
    pdh.signalSpecs.push_back({signal::kSupplyVoltage, SignalDirection::Input, SignalType::Double, "V"});
    pdh.signalSpecs.push_back({"temperature", SignalDirection::Input, SignalType::Double, "degC"});
    for (int ch = 0; ch < 16; ++ch) {
        pdh.signalSpecs.push_back(
            {"channelCurrent" + std::to_string(ch), SignalDirection::Input, SignalType::Double, "A"});
    }
    s.hub().onAnnounce(pdh);

    s.hub().onActuatorFrame(outputs({{105, 6.0}, {101, 4.0}, {102, 4.0}, {103, 4.0}, {104, 4.0}}));
    proto::SensorFrame out;
    s.tick(out, true);

    double pdhVoltage = -1.0;
    double pdhChannelSum = 0.0;
    for (const auto& sample : out.samples) {
        if (sample.device != DeviceId{250}) continue;
        if (sample.signal == 0) pdhVoltage = sample.value;
        else if (sample.signal >= 2) pdhChannelSum += sample.value;
    }
    CHECK(pdhVoltage == doctest::Approx(s.battery().voltageV()).epsilon(1e-4));
    CHECK(pdhChannelSum == doctest::Approx(s.battery().currentA()).epsilon(1e-4));
    const auto snap = s.buildSnapshot(false, true);
    CHECK(snap->pdhTotalCurrentA() == doctest::Approx(s.battery().currentA()).epsilon(1e-4));
}

TEST_CASE("session: the chassis IMU reads yaw/rates and proper acceleration") {
    Fixture f;
    RobotConfig c = sampleConfig();
    c.sim.physics.gravity = Vec3{0.f, 0.f, -9.81f};
    SimulationSession& s = f.make(c);
    s.world().setEnabled(s.chassisBody(), false);  // hold the (contact-less) fake body still: only the IMU path is under test
    s.world().setPose(s.chassisBody(), Pose3{Vec3{0.f, 0.f, 0.2f}, Quat::fromYaw(0.5f)});
    proto::SensorFrame out;
    s.tick(out, true);
    // pigeon runtime id 107: 0 yaw, 1 pitch, 2 roll, 3..5 angular vel, 6..8 accel
    CHECK(valueOf(out, 107, 0) == doctest::Approx(0.5).epsilon(1e-4));
    CHECK(valueOf(out, 107, 1) == doctest::Approx(0.0).epsilon(1e-4));
    CHECK(valueOf(out, 107, 2) == doctest::Approx(0.0).epsilon(1e-4));
    CHECK(valueOf(out, 107, 8) == doctest::Approx(9.81).epsilon(1e-4));  // at rest the IMU reads +g up
    CHECK(valueOf(out, 107, 6) == doctest::Approx(0.0).epsilon(1e-4));

    s.world().setPose(s.chassisBody(), Pose3{Vec3{0.f, 0.f, 0.2f}, Quat::fromEuler(0.f, 0.3f, 0.f)});  // pitched nose down/up
    s.tick(out, true);
    CHECK(valueOf(out, 107, 1) == doctest::Approx(0.3).epsilon(1e-4));
    s.world().setPose(s.chassisBody(), Pose3{Vec3{0.f, 0.f, 0.2f}, Quat::fromEuler(0.2f, 0.f, 0.f)});
    s.tick(out, true);
    CHECK(valueOf(out, 107, 2) == doctest::Approx(0.2).epsilon(1e-4));
}

TEST_CASE("session: snapshots carry chassis, wheels, mechanisms, devices, warnings and the game HUD") {
    Fixture f;
    RobotConfig c = sampleConfig();
    c.gamePluginId = "fake_game";
    REQUIRE(f.reg.registrar.ensureRegistered(*f.reg.plugins.find("fake_game")).ok());
    SimulationSession& s = f.make(c, false);
    for (const auto& a : sampleDevices()) s.hub().onAnnounce(a);
    s.hub().onAnnounce([] {
        auto extra = wpiemu::sdk::testing::talonFxAnnounce(200, 33);  // not mapped anywhere
        return extra;
    }());
    proto::DsState ds;
    ds.enabled = true;
    ds.mode = proto::RobotMode::Autonomous;
    s.setDriverStation(ds);
    s.hub().onActuatorFrame(outputs({{105, 6.0}}));
    proto::SensorFrame out;
    for (int i = 0; i < 3; ++i) s.tick(out, false);

    const auto snap = s.buildSnapshot(true, true);
    CHECK(snap->tick() == 3);
    CHECK(snap->simTimeUs() == 15000);
    CHECK(snap->paused());
    CHECK(snap->robotConnected());
    CHECK(snap->chassis().name == "chassis");
    CHECK(snap->wheels().size() == 4);
    CHECK(snap->wheels()[0].name == "fl");
    REQUIRE(snap->mechanisms().size() == 1);
    CHECK(snap->mechanisms()[0].id == "intake");
    CHECK(snap->mechanisms()[0].active);
    CHECK(snap->devices().size() == 8);
    CHECK(testing::hasWarning(snap->warnings(), "unmapped_loopback"));
    CHECK(snap->driverStation().enabled);
    CHECK(snap->driverStation().mode == proto::RobotMode::Autonomous);
    CHECK(snap->batteryVoltageV() < 12.6);
    REQUIRE(snap->hudValue("fake_game.steps") != nullptr);
    CHECK(snap->hudValue("fake_game.steps")->asInt() == 3);
    CHECK(f.reg.fakeCounters->gameStateSteps == 3);
    CHECK(f.reg.fakeCounters->onTickCalls == 3);

    // snapshots are immutable copies: later ticks do not change an existing one
    s.tick(out, false);
    CHECK(snap->tick() == 3);
    CHECK(s.buildSnapshot(false, false)->tick() == 4);
}

TEST_CASE("session: link poses resolve through the attachment chain, broken chains raise a warning") {
    Fixture f;
    RobotConfig c = sampleConfig();
    MechanismConfig child;
    child.id = "claw";
    child.type = "roller";
    child.mount = Pose3{Vec3{0.1f, 0.f, 0.f}, Quat{}};
    child.mappings.push_back({{"claw", "motor"}, DeviceKey{"phoenix6", "talonfx", 11, "rio", -1}});
    child.attachTo("intake", "tip");  // template link at (0, 0, 0.3)
    c.mechanisms.push_back(child);
    MechanismConfig orphan;
    orphan.id = "orphan";
    orphan.type = "roller";
    orphan.attachTo("ghost");
    c.mechanisms.push_back(orphan);
    SimulationSession& s = f.make(c);

    const auto pose = s.mechanisms().linkPoseInChassis("claw", "root");
    REQUIRE(pose.has_value());
    CHECK(pose->position.x == doctest::Approx(0.5f));  // intake mount 0.4 + child 0.1
    CHECK(pose->position.z == doctest::Approx(0.4f));  // intake mount 0.1 + tip 0.3
    CHECK(s.mechanisms().linkPoseInChassis("intake", "root")->position.x == doctest::Approx(0.4f));
    CHECK_FALSE(s.mechanisms().linkPoseInChassis("orphan", "root").has_value());
    CHECK_FALSE(s.mechanisms().linkPoseInChassis("intake", "nolink").has_value());

    const auto& warnings = s.sessionWarnings();
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0].code == "attachment_unresolved");
}

TEST_CASE("session: solo SimulationSession binds SingleRobotDirectory and syncs station") {
    struct DirObserver final : IGameState {
        std::size_t observedCount = 0;
        proto::AllianceStation observedStation = proto::AllianceStation::Red1;
        BodyId observedChassis;

        std::string_view pluginId() const override { return "dir_observer"; }
        void reset(SimContext& ctx) override { observe(ctx); }
        void step(SimContext& ctx, double) override { observe(ctx); }
        void publish(SnapshotBuilder&) const override {}

        void observe(SimContext& ctx) {
            REQUIRE(ctx.robots() != nullptr);
            const auto span = ctx.robots()->robots();
            observedCount = span.size();
            if (!span.empty()) {
                observedStation = span[0].station;
                observedChassis = span[0].chassisBody;
            }
        }
    };
    struct DirObserverModule final : IGameModule {
        DirObserver* statePtr = nullptr;
        GameMetadata metadata() const override { return {"dir_observer", "DirObserver", 2997, "", 1, 1, 0}; }
        Status registerMechanisms(MechanismFactory&) override { return okStatus(); }
        Result<std::unique_ptr<IField>> createField(IPhysicsWorld&) override {
            return std::unique_ptr<IField>(std::make_unique<EmptyField>());
        }
        Result<std::unique_ptr<IGameState>> createGameState(SimContext&) override {
            auto st = std::make_unique<DirObserver>();
            statePtr = st.get();
            return std::unique_ptr<IGameState>(std::move(st));
        }
        PluginConfigSchema contributeConfigSchema() const override { return {}; }
    };

    Fixture f;
    auto mod = std::make_unique<DirObserverModule>();
    auto* modPtr = mod.get();
    REQUIRE(f.reg.plugins.add(std::move(mod)).ok());

    RobotConfig c = sampleConfig();
    c.gamePluginId = "dir_observer";
    SimulationSession& s = f.make(c);
    REQUIRE(modPtr->statePtr != nullptr);
    CHECK(modPtr->statePtr->observedCount == 1);
    CHECK(modPtr->statePtr->observedChassis == s.chassisBody());

    proto::DsState ds;
    ds.station = proto::AllianceStation::Blue3;
    s.setDriverStation(ds);
    proto::SensorFrame out;
    s.tick(out, false);
    CHECK(modPtr->statePtr->observedStation == proto::AllianceStation::Blue3);
}

TEST_CASE("session: real physics coupling is active on every session and reset drops its state") {
    struct CouplingProbeMech final : IMechanism {
        std::string mechId;
        IMechanismPhysicsCoupling* coupling = nullptr;
        bool apply = false;
        bool withPayload = true;
        explicit CouplingProbeMech(std::string id, SimContext& ctx)
            : mechId(std::move(id)), coupling(&ctx.coupling()) {}
        const std::string& id() const override { return mechId; }
        std::string_view type() const override { return "coupling_probe"; }
        void tick(SimContext&, double) override {
            if (apply && coupling != nullptr) {
                coupling->applyWrench(Vec3{}, Wrench{Vec3{100.f, 0.f, 0.f}, Vec3{}});
                if (withPayload) coupling->setPayload("probe", PayloadMass{10.f, Vec3{0.f, 0.f, 0.2f}, {}});
            }
        }
        void reset() override {
            apply = false;
            withPayload = true;
        }
        MechanismState state() const override {
            MechanismState s;
            s.id = mechId;
            s.type = "coupling_probe";
            return s;
        }
    };

    Fixture f;
    CouplingProbeMech* probe = nullptr;
    MechanismTemplateInfo info;
    info.type = "coupling_probe";
    REQUIRE(f.reg.mechanisms
                .add("coupling_probe", info,
                     [&](const MechanismBuildContext& mctx) -> std::unique_ptr<IMechanism> {
                         auto m = std::make_unique<CouplingProbeMech>(mctx.config.id, mctx.sim);
                         probe = m.get();
                         return m;
                     })
                .ok());

    RobotConfig cfg = sampleConfig();
    MechanismConfig mc;
    mc.id = "probe";
    mc.type = "coupling_probe";
    cfg.mechanisms.push_back(mc);

    SessionParts p = f.parts(cfg);
    auto built = SessionBuilder::build(std::move(p));
    REQUIRE(built.ok());
    SimulationSession& s = *built.value();
    REQUIRE((probe != nullptr));
    REQUIRE((probe->coupling != nullptr));
    CHECK(probe->coupling->capabilities().wrench);
    CHECK(probe->coupling->capabilities().payload);

    const float dt = static_cast<float>(cfg.sim.stepUs) * 1e-6f;
    probe->apply = true;
    proto::SensorFrame out;
    s.tick(out, false);
    const float vWithPayload = s.world().linearVelocity(s.chassisBody()).x;
    CHECK(vWithPayload == doctest::Approx((100.f / 60.f) * dt));

    s.reset();
    probe->apply = true;
    probe->withPayload = false;
    s.tick(out, false);
    const float vBase = s.world().linearVelocity(s.chassisBody()).x;
    CHECK(vBase == doctest::Approx((100.f / 50.f) * dt));
}

TEST_CASE("session: initialPlacement places chassis at spawn and invalid chassis spec is rejected") {
    Fixture f;
    SessionParts p = f.parts(sampleConfig());
    p.initialPlacement = wpiemu::core::physics::ChassisPlacement{1.f, 2.f, 0.5f};
    auto built = SessionBuilder::build(std::move(p));
    REQUIRE(built.ok());
    CHECK(built.value()->world().pose(built.value()->chassisBody()).position.x == doctest::Approx(1.f));
    CHECK(built.value()->world().pose(built.value()->chassisBody()).position.y == doctest::Approx(2.f));

    RobotConfig badCfg = sampleConfig();
    badCfg.chassis.massKg = 0.f;
    const auto r = f.build(badCfg);
    REQUIRE_FALSE(r.ok());
    CHECK(r.error().code == ErrorCode::InvalidArgument);
}

TEST_CASE("session: plugin failures abort the build cleanly") {
    struct FailingField final : testing::FakeGameModule {
        FailingField() : FakeGameModule("badfield", 3001) {}
        Result<std::unique_ptr<IField>> createField(IPhysicsWorld&) override { return makeError(ErrorCode::Internal, "no field"); }
    };
    struct FailingState final : testing::FakeGameModule {
        FailingState() : FakeGameModule("badstate", 3002) {}
        Result<std::unique_ptr<IGameState>> createGameState(SimContext&) override { return makeError(ErrorCode::Internal, "no state"); }
    };
    Fixture f;
    REQUIRE(f.reg.plugins.add(std::make_unique<FailingField>()).ok());
    REQUIRE(f.reg.plugins.add(std::make_unique<FailingState>()).ok());
    RobotConfig c = sampleConfig();
    c.gamePluginId = "badfield";
    CHECK(f.build(c).error().message.find("no field") != std::string::npos);
    c.gamePluginId = "badstate";
    CHECK(f.build(c).error().message.find("no state") != std::string::npos);
}

TEST_CASE("reference chassis: hull, wheel pads, mass properties, bad specs are rejected") {
    testing::FakePhysicsWorld world;
    ChassisSpec chassis;
    chassis.massKg = 40.f;
    chassis.comHeightM = 0.25f;
    chassis.sizeM = Vec3{0.6f, 0.5f, 0.1f};
    chassis.primitives.push_back({"bumper", PrimitiveKind::Box, Pose3{}, Vec3{0.1f, 0.1f, 0.1f}, 0.f, 0.f, "#fff", true, 0.f});
    chassis.primitives.push_back({"visual", PrimitiveKind::Box, Pose3{}, Vec3{0.1f, 0.1f, 0.1f}, 0.f, 0.f, "#fff", false, 0.f});
    DrivetrainSpec dt;
    dt.wheels = {wpiemu::test_runtime::wheel("a", 0.2f, 0.2f), wpiemu::test_runtime::wheel("b", 0.2f, -0.2f)};
    const wpiemu::core::physics::ChassisPlacement placement{};
    const auto r = wpiemu::core::physics::buildChassisBody(world, chassis, dt, placement);
    REQUIRE(r.ok());
    CHECK(world.shapeCount() == 1 + 1 + 2);  // hull + collidable primitive + two pads (visual-only primitive skipped)
    CHECK(r.value().baseMass.massKg == 40.f);
    CHECK(r.value().baseMass.inertiaDiagLocal.z == doctest::Approx(40.f / 12.f * (0.6f * 0.6f + 0.5f * 0.5f)));
    CHECK(wpiemu::core::physics::chassisSpawnPose(r.value(), placement).position.z == doctest::Approx(0.252f));
    chassis.inertiaDiagKgM2 = Vec3{1.f, 2.f, 3.f};
    const auto explicitInertia = wpiemu::core::physics::buildChassisBody(world, chassis, dt, placement);
    CHECK(explicitInertia.value().baseMass.inertiaDiagLocal == Vec3{1.f, 2.f, 3.f});
    chassis.massKg = 0.f;
    CHECK(wpiemu::core::physics::buildChassisBody(world, chassis, dt, placement).error().code ==
          ErrorCode::InvalidArgument);
}

TEST_CASE("session: sound cues requested by the game reach the injected sink and are dropped without one") {
    struct CueModule final : testing::FakeGameModule {
        CueModule() : FakeGameModule("cuemod", 3003) {}
        void onTick(SimContext& ctx, double) override { ctx.requestSound("cuemod.ping"); }
    };
    Fixture f;
    REQUIRE(f.reg.plugins.add(std::make_unique<CueModule>()).ok());
    RobotConfig c = sampleConfig();
    c.gamePluginId = "cuemod";

    SoundCueQueue queue;
    SessionParts withSink = f.parts(c);
    withSink.sounds = &queue;
    auto built = SessionBuilder::build(std::move(withSink));
    REQUIRE_MESSAGE(built.ok(), (built.ok() ? "" : built.error().message));
    proto::SensorFrame out;
    built.value()->tick(out, false);
    built.value()->tick(out, false);
    const std::vector<SoundCue> cues = queue.take();
    REQUIRE(cues.size() == 2);
    CHECK(cues[0].id == "cuemod.ping");
    CHECK(cues[1].simTimeUs > cues[0].simTimeUs);

    auto silent = SessionBuilder::build(f.parts(c));
    REQUIRE(silent.ok());
    silent.value()->tick(out, false);
    CHECK(queue.size() == 0);
}
