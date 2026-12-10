#include <doctest/doctest.h>

#include <algorithm>

#include "wpiemu/core/runtime/device_hub.h"
#include "wpiemu/sdk/core/units.h"
#include "wpiemu/sdk/devices/signals.h"
#include "wpiemu/sdk/testing/device_fixtures.h"

using namespace wpiemu::sdk;
using wpiemu::core::runtime::DeviceHub;
using wpiemu::sdk::testing::doubleSignal;
using wpiemu::sdk::testing::hasWarning;
using wpiemu::sdk::testing::pigeon2Announce;
using wpiemu::sdk::testing::talonFxAnnounce;

namespace {

proto::DeviceAnnounce pwm(std::uint32_t id, int channel) {
    proto::DeviceAnnounce a;
    a.id = DeviceId{id};
    a.descriptor.family = "hal";
    a.descriptor.type = "pwm";
    a.descriptor.id = channel;
    a.descriptor.bus = "rio";
    a.descriptor.capabilities = CapabilitySet(Capability::MotorOutput) | CapabilitySet(Capability::PwmOutput);
    a.signalSpecs = {doubleSignal(signal::kPwmSpeed, SignalDirection::Output)};
    return a;
}

proto::DeviceAnnounce dio(std::uint32_t id, int channel) {
    proto::DeviceAnnounce a;
    a.id = DeviceId{id};
    a.descriptor.family = "hal";
    a.descriptor.type = "dio";
    a.descriptor.id = channel;
    a.descriptor.bus = "rio";
    a.descriptor.capabilities = CapabilitySet(Capability::DigitalInput) | CapabilitySet(Capability::DigitalOutput);
    a.signalSpecs = {doubleSignal(signal::kDigitalIn, SignalDirection::Input), doubleSignal(signal::kDigitalOut, SignalDirection::Output)};
    return a;
}

proto::ActuatorFrame frame(std::initializer_list<SignalSample> samples) {
    proto::ActuatorFrame f;
    f.samples = samples;
    return f;
}

const DeviceKey kTalon1{"phoenix6", "talonfx", 1, "rio", -1};
const SlotAddress kSlotA{"arm", "motor"};
const SlotAddress kSlotB{"arm", "encoder"};

}  // namespace

TEST_CASE("hub: an announced, unmapped device is looped back with a warning until it is bound") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    REQUIRE(hub.discovered().size() == 1);
    CHECK_FALSE(hub.discovered()[0].mapped);
    CHECK(hub.loopbackSet().loopback == std::vector<DeviceId>{DeviceId{1}});
    CHECK(hasWarning(hub, "unmapped_loopback"));
    CHECK_FALSE(hub.isMapped(DeviceId{1}));

    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    CHECK(hub.isMapped(DeviceId{1}));
    CHECK(hub.loopbackSet().loopback.empty());
    CHECK_FALSE(hasWarning(hub, "unmapped_loopback"));  // derived warnings clear themselves
    REQUIRE(hub.resolve(kSlotA).has_value());
    CHECK(*hub.resolve(kSlotA) == DeviceId{1});

    hub.unbind(kSlotA);
    CHECK(hasWarning(hub, "unmapped_loopback"));
    CHECK_FALSE(hub.resolve(kSlotA).has_value());
}

TEST_CASE("hub: a device no slot type can take (the roboRIO) never raises the unmapped warning") {
    DeviceHub hub;
    proto::DeviceAnnounce rio;
    rio.id = DeviceId{9};
    rio.descriptor.family = "wpilib";
    rio.descriptor.type = "roborio";
    rio.descriptor.id = 0;
    rio.descriptor.bus = "rio";
    rio.descriptor.capabilities = CapabilitySet(Capability::SupplyVoltage);
    rio.signalSpecs = {doubleSignal(signal::kSupplyVoltage, SignalDirection::Input)};
    hub.onAnnounce(rio);
    REQUIRE(hub.discovered().size() == 1);
    CHECK_FALSE(isMappable(hub.discovered()[0].descriptor));
    CHECK_FALSE(hasWarning(hub, "unmapped_loopback"));
}

TEST_CASE("hub: the declared bus never takes part in resolving a device") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(7, 4));
    const DeviceKey onCanivore{"phoenix6", "talonfx", 4, "canivore", -1};
    const DeviceKey onRio{"phoenix6", "talonfx", 4, "rio", -1};
    REQUIRE(hub.find(onCanivore) != nullptr);
    CHECK(hub.find(onCanivore) == hub.find(onRio));
    CHECK(hub.find(onRio)->id == DeviceId{7});
    CHECK(hub.findPhysical(onRio.physical()) == hub.find(onRio));
    CHECK(hub.find(DeviceKey{"phoenix6", "talonfx", 5, "rio", -1}) == nullptr);
    CHECK(hub.find(DeviceId{99}) == nullptr);
    CHECK(hub.find(DeviceId{7}) != nullptr);
}

TEST_CASE("hub: saved mappings bind before the device exists and take effect when it appears") {
    DeviceHub hub;
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    CHECK_FALSE(hub.resolve(kSlotA).has_value());
    CHECK(hub.motorOutput(kSlotA).valid == false);
    hub.onAnnounce(talonFxAnnounce(3, 1));
    CHECK(hub.discovered()[0].mapped);
    CHECK(*hub.resolve(kSlotA) == DeviceId{3});
    CHECK(hub.loopbackSet().loopback.empty());
}

TEST_CASE("hub: one device, one slot, rebinding the same pair is a no-op") {
    DeviceHub hub;
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    const auto again = hub.bind(kSlotA, kTalon1);
    CHECK(again.ok());
    const auto stolen = hub.bind(kSlotB, kTalon1);
    REQUIRE_FALSE(stolen.ok());
    CHECK(stolen.error().code == ErrorCode::AlreadyExists);
    CHECK(hub.bind(SlotAddress{"", "x"}, kTalon1).error().code == ErrorCode::InvalidArgument);
    REQUIRE(hub.bind(kSlotA, DeviceKey{"phoenix6", "talonfx", 2, "rio", -1}).ok());  // slot re-pointed
    CHECK(hub.boundDevice(kSlotA)->id == 2);
    CHECK_FALSE(hub.boundDevice(kSlotB).has_value());
}

TEST_CASE("hub: actuator frames become typed motor output (voltage falls back to duty x battery)") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    hub.onAnnounce(pwm(2, 0));
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    REQUIRE(hub.bind({"drive", "motor"}, DeviceKey{"hal", "pwm", 0, "rio", -1}).ok());
    hub.setBatteryVoltage(12.0);
    CHECK(hub.batteryVoltage() == 12.0);

    CHECK_FALSE(hub.motorOutput(kSlotA).valid);  // nothing received yet

    hub.onActuatorFrame(frame({{DeviceId{1}, 0, 0.5}, {DeviceId{1}, 1, 5.5}, {DeviceId{2}, 0, -0.25}}));
    const MotorOutput talonOut = hub.motorOutput(kSlotA);
    CHECK(talonOut.valid);
    CHECK(talonOut.dutyCycle == 0.5);
    CHECK(talonOut.voltageV == 5.5);  // the device's own motorVoltage wins over duty x battery
    CHECK_FALSE(talonOut.hasTorqueCurrent);

    const MotorOutput pwmOut = hub.motorOutput({"drive", "motor"});
    CHECK(pwmOut.valid);
    CHECK(pwmOut.dutyCycle == -0.25);
    CHECK(pwmOut.voltageV == doctest::Approx(-3.0));  // no voltage signal: duty * battery

    hub.onActuatorFrame(frame({{DeviceId{1}, 2, 12.5}}));
    CHECK(hub.motorOutput(kSlotA).hasTorqueCurrent);
    CHECK(hub.motorOutput(kSlotA).torqueCurrentA == 12.5);
    CHECK(hub.motorOutput(kSlotA).dutyCycle == 0.5);  // partial frame keeps earlier values
}

TEST_CASE("hub: digital and solenoid outputs") {
    DeviceHub hub;
    hub.onAnnounce(dio(5, 3));
    REQUIRE(hub.bind({"claw", "out"}, DeviceKey{"hal", "dio", 3, "rio", -1}).ok());
    CHECK_FALSE(hub.digitalOutput({"claw", "out"}));
    hub.onActuatorFrame(frame({{DeviceId{5}, 1, 1.0}}));
    CHECK(hub.digitalOutput({"claw", "out"}));
    hub.onActuatorFrame(frame({{DeviceId{5}, 1, 0.0}}));
    CHECK_FALSE(hub.digitalOutput({"claw", "out"}));
    CHECK_FALSE(hub.digitalOutput({"nobody", "out"}));
}

TEST_CASE("hub: invalid actuator samples are dropped and counted, never crash") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    hub.onActuatorFrame(frame({{DeviceId{42}, 0, 1.0},     // unknown device
                               {DeviceId{1}, 99, 1.0},     // signal index out of range
                               {DeviceId{1}, 3, 1.0}}));   // rotorPosition is an Input signal: the robot cannot write it
    CHECK(hub.droppedSamples() == 3);
    CHECK_FALSE(hub.motorOutput(kSlotA).valid);
}

TEST_CASE("hub: sensor writes are delta-compressed, full frames resend everything written") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());

    proto::SensorFrame out;
    hub.setBatteryVoltage(11.5);
    hub.buildSensorFrame(out, false);
    CHECK(out.samples.empty());
    CHECK(out.batteryVoltageV == 11.5);

    MotorFeedback fb;
    fb.shaftPositionRad = 1.5 * kTwoPi;
    fb.shaftVelocityRadPerS = 2.0 * kTwoPi;
    fb.forwardLimit = true;
    hub.writeMotorFeedback(kSlotA, fb);
    hub.buildSensorFrame(out, false);
    REQUIRE(out.samples.size() == 4);  // position, velocity, acceleration, forwardLimit
    auto valueOf = [&](std::uint16_t index) {
        for (const auto& s : out.samples)
            if (s.signal == index) return s.value;
        return -999.0;
    };
    CHECK(valueOf(3) == doctest::Approx(1.5));
    CHECK(valueOf(4) == doctest::Approx(2.0));
    CHECK(valueOf(6) == 1.0);
    for (const auto& s : out.samples) CHECK(s.device == DeviceId{1});

    hub.buildSensorFrame(out, false);
    CHECK(out.samples.empty());  // nothing changed

    fb.shaftPositionRad = 1.75 * kTwoPi;
    hub.writeMotorFeedback(kSlotA, fb);
    hub.buildSensorFrame(out, false);
    REQUIRE(out.samples.size() == 1);
    CHECK(out.samples[0].signal == 3);

    hub.buildSensorFrame(out, true);
    CHECK(out.full);
    CHECK(out.samples.size() == 4);  // every signal ever written
    CHECK(valueOf(3) == doctest::Approx(1.75));
}

TEST_CASE("hub: writes to an unbound or undiscovered slot are ignored") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    hub.writeMotorFeedback(kSlotA, MotorFeedback{});  // not bound
    REQUIRE(hub.bind(kSlotB, DeviceKey{"phoenix6", "talonfx", 8, "rio", -1}).ok());  // bound, device never appears
    hub.writeEncoder(kSlotB, EncoderFeedback{1.0, 1.0});
    proto::SensorFrame out;
    hub.buildSensorFrame(out, true);
    CHECK(out.samples.empty());
}

TEST_CASE("hub: epoch reset invalidates outputs and sends neutral feedback in a full frame") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    hub.onAnnounce(dio(2, 3));
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    const SlotAddress digital{"claw", "out"};
    REQUIRE(hub.bind(digital, DeviceKey{"hal", "dio", 3, "rio", -1}).ok());
    hub.markDiscoveryComplete();
    const auto mappings = hub.exportMappings();
    const auto revision = hub.mappingRevision();
    MotorFeedback feedback;
    feedback.shaftPositionRad = 7.0 * kTwoPi;
    feedback.shaftVelocityRadPerS = 9.0 * kTwoPi;
    feedback.forwardLimit = true;
    hub.writeMotorFeedback(kSlotA, feedback);
    hub.writeDigital(digital, true);
    hub.onActuatorFrame(
        frame({{DeviceId{1}, 1, 12.0}, {DeviceId{1}, 2, 5.0}, {DeviceId{2}, 1, 1.0}}));
    proto::SensorFrame out;
    hub.buildSensorFrame(out, false);
    REQUIRE_FALSE(out.samples.empty());
    REQUIRE(hub.motorOutput(kSlotA).valid);
    REQUIRE(hub.digitalOutput(digital));

    hub.resetSignalHistory();
    CHECK_FALSE(hub.motorOutput(kSlotA).valid);
    CHECK(hub.motorOutput(kSlotA).voltageV == 0.0);
    CHECK_FALSE(hub.digitalOutput(digital));
    CHECK(hub.exportMappings() == mappings);
    CHECK(hub.mappingRevision() == revision);
    CHECK(hub.discoveryComplete());
    REQUIRE(hub.discovered().size() == 2);
    CHECK(hub.find(DeviceId{1})->signalSpecs == talonFxAnnounce(1, 1).signalSpecs);
    hub.buildSensorFrame(out, false);
    CHECK(out.full);
    REQUIRE(out.samples.size() == 5);
    for (const auto& sample : out.samples) CHECK(sample.value == 0.0);
    hub.buildSensorFrame(out, false);
    CHECK_FALSE(out.full);
    CHECK(out.samples.empty());
    // A partial fresh output must not resurrect an old voltage/torque/digital value.
    hub.onActuatorFrame(frame({{DeviceId{1}, 0, 0.25}}));
    CHECK(hub.motorOutput(kSlotA).valid);
    CHECK(hub.motorOutput(kSlotA).dutyCycle == 0.25);
    CHECK(hub.motorOutput(kSlotA).voltageV == 0.0);
    CHECK_FALSE(hub.motorOutput(kSlotA).hasTorqueCurrent);
    CHECK_FALSE(hub.digitalOutput(digital));

    hub.writeMotorFeedback(kSlotA, MotorFeedback{});
    hub.resetSignalHistory();
    hub.buildSensorFrame(out, false);
    CHECK(out.full);
    for (const auto& sample : out.samples) CHECK(sample.value == 0.0);
}
TEST_CASE("hub: encoder / digital / analog / IMU writes land on the canonical signals") {
    DeviceHub hub;
    hub.onAnnounce(pigeon2Announce(1, 20, ""));
    hub.onAnnounce(dio(2, 4));
    REQUIRE(hub.bind({"robot", "imu"}, DeviceKey{"phoenix6", "pigeon2", 20, "rio", -1}).ok());
    REQUIRE(hub.bind({"intake", "beam"}, DeviceKey{"hal", "dio", 4, "rio", -1}).ok());

    ImuFeedback imu;
    imu.yawRad = 0.5;
    imu.pitchRad = 0.1;
    imu.angularVelocityRadPerSec = {1.f, 2.f, 3.f};
    imu.accelerationMps2 = {0.f, 0.f, 9.8f};
    hub.writeImu({"robot", "imu"}, imu);
    hub.writeDigital({"intake", "beam"}, true);
    proto::SensorFrame out;
    hub.buildSensorFrame(out, false);
    CHECK(out.samples.size() == 10);  // 9 IMU + 1 digital
    auto value = [&](DeviceId d, std::uint16_t s) {
        for (const auto& x : out.samples)
            if (x.device == d && x.signal == s) return x.value;
        return -999.0;
    };
    CHECK(value(DeviceId{1}, 0) == 0.5);   // yaw
    CHECK(value(DeviceId{1}, 5) == 3.0);   // angularVelZ
    CHECK(value(DeviceId{1}, 8) == doctest::Approx(9.8));
    CHECK(value(DeviceId{2}, 0) == 1.0);
}

TEST_CASE("hub: built-in hal/imu is auto-fed alongside a mapped third-party gyro") {
    DeviceHub hub;
    hub.onAnnounce(pigeon2Announce(1, 13, ""));
    proto::DeviceAnnounce onboard;
    onboard.id = DeviceId{2};
    onboard.descriptor = {"hal", "imu", "wpilib", 0, "rio", -1, {}, "", ""};
    onboard.descriptor.capabilities = Capability::Imu;
    onboard.signalSpecs = {
        doubleSignal(signal::kAccelX, SignalDirection::Input),
        doubleSignal(signal::kAccelY, SignalDirection::Input),
        doubleSignal(signal::kAccelZ, SignalDirection::Input),
        doubleSignal(signal::kYaw, SignalDirection::Input),
    };
    hub.onAnnounce(onboard);
    REQUIRE(hub.bind({"robot", "imu"}, DeviceKey{"phoenix6", "pigeon2", 13, "", -1}).ok());

    ImuFeedback imu;
    imu.yawRad = 0.75;
    imu.accelerationMps2 = {3.2f, -1.1f, 9.81f};
    hub.writeImu({"robot", "imu"}, imu);

    proto::SensorFrame out;
    hub.buildSensorFrame(out, false);
    auto value = [&](DeviceId d, std::uint16_t s) {
        for (const auto& x : out.samples)
            if (x.device == d && x.signal == s) return x.value;
        return -999.0;
    };
    CHECK(value(DeviceId{1}, 0) == doctest::Approx(0.75));
    CHECK(value(DeviceId{2}, 0) == doctest::Approx(3.2));
    CHECK(value(DeviceId{2}, 1) == doctest::Approx(-1.1));
    CHECK(value(DeviceId{2}, 2) == doctest::Approx(9.81));
    CHECK(value(DeviceId{2}, 3) == doctest::Approx(0.75));
}

TEST_CASE("hub: distance slots accept CANrange and deliver metres rather than voltage") {
    DeviceHub hub;
    proto::DeviceAnnounce range;
    range.id = DeviceId{1};
    range.descriptor = {"phoenix6", "canrange", "ctre", 33, kBusUnknown, -1, {}, "", ""};
    range.descriptor.capabilities = Capability::Distance;
    range.signalSpecs = {doubleSignal(signal::kDistance, SignalDirection::Input)};
    const SlotSpec sensor{"sensor", "Distance", SlotType::DistanceSensor, false, "", "", 0, {}};
    hub.declareSlots("hopper", {sensor});
    hub.onAnnounce(range);
    CHECK(hasWarning(hub, "unmapped_loopback"));
    REQUIRE(hub.bind({"hopper", "sensor"}, range.descriptor.key()).ok());
    CHECK_FALSE(hasWarning(hub, "unmapped_loopback"));
    CHECK(isCompatible(sensor, range.descriptor));
    CHECK_FALSE(isCompatible({"voltage", "", SlotType::AnalogSensor, true, "", "", 0, {}}, range.descriptor));
    hub.writeDistance({"hopper", "sensor"}, 0.12);
    proto::SensorFrame out;
    hub.buildSensorFrame(out, true);
    REQUIRE(out.samples.size() == 1);
    CHECK(out.samples.front().value == doctest::Approx(0.12));
}

TEST_CASE("hub: aliases of one physical device mapped twice are disabled (conflict), one mapping is only a warning") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    const DeviceKey onRio{"phoenix6", "talonfx", 1, "rio", -1};
    const DeviceKey onCanivore{"phoenix6", "talonfx", 1, "canivore", -1};
    REQUIRE(hub.bind(kSlotA, onRio).ok());
    REQUIRE(hub.bind(kSlotB, onCanivore).ok());  // accepted at runtime, the validator is what rejects it

    const DiscoveredDevice* d = hub.find(DeviceId{1});
    REQUIRE(d != nullptr);
    CHECK(d->aliasState == AliasState::Conflict);
    CHECK_FALSE(d->mapped);
    CHECK(d->aliases.size() == 2);
    CHECK(hasWarning(hub, validation_code::kDeviceAliasConflict));
    CHECK_FALSE(hasWarning(hub, "unmapped_loopback"));
    CHECK(hub.loopbackSet().loopback == std::vector<DeviceId>{DeviceId{1}});
    CHECK_FALSE(hub.resolve(kSlotA).has_value());

    hub.onActuatorFrame(frame({{DeviceId{1}, 0, 1.0}}));
    CHECK_FALSE(hub.motorOutput(kSlotA).valid);  // neutral
    hub.writeMotorFeedback(kSlotA, MotorFeedback{1.0, 1.0, 0.0, {}, {}});
    proto::SensorFrame out;
    hub.buildSensorFrame(out, true);
    CHECK(out.samples.empty());  // writes ignored

    hub.unbind(kSlotB);  // the config was fixed: the device comes back to life
    CHECK(hub.find(DeviceId{1})->aliasState == AliasState::None);
    CHECK(hub.isMapped(DeviceId{1}));
    CHECK_FALSE(hasWarning(hub, validation_code::kDeviceAliasConflict));
    CHECK(hub.motorOutput(kSlotA).valid);
}

TEST_CASE("hub: declared aliases from the robot program give Aliased + bus mismatch warnings") {
    DeviceHub hub;
    hub.onAnnounce(pwm(1, 0));  // announces itself on "rio"
    REQUIRE(hub.bind({"a", "motor"}, DeviceKey{"hal", "pwm", 0, "rio", -1}).ok());
    CHECK(hub.find(DeviceId{1})->aliasState == AliasState::None);

    hub.onAnnounce(talonFxAnnounce(2, 9));
    REQUIRE(hub.bind({"b", "motor"}, DeviceKey{"phoenix6", "talonfx", 9, "rio", -1}).ok());
    hub.observeBus(DeviceId{2}, "canivore");
    CHECK(hub.find(DeviceId{2})->observedBus == "canivore");
    CHECK(hasWarning(hub, validation_code::kDeviceBusMismatch));
    CHECK(hub.isMapped(DeviceId{2}));  // a warning only: traffic flows

    // same physical device announced on a second bus by the robot + one mapping => Aliased
    proto::DeviceAnnounce second = pwm(1, 0);
    second.descriptor.bus = "other";
    hub.onAnnounce(second);
    // re-announce replaces the declared address; still one declared key + the mapping's key => 2 distinct, 1 mapping
    CHECK(hub.find(DeviceId{1})->aliasState == AliasState::Aliased);
    CHECK(hasWarning(hub, validation_code::kDeviceAliased));
    CHECK(hub.isMapped(DeviceId{1}));

    DeviceHub other;
    other.onAnnounce(talonFxAnnounce(5, 5));
    other.observeBus(DeviceId{5}, "canivore");
    other.observeBus(DeviceId{404}, "x");  // unknown device: ignored
    CHECK(other.find(DeviceId{5})->observedBus == "canivore");
    other.onAnnounce([&] {
        auto a = talonFxAnnounce(5, 5);
        a.observedBus = "rio";
        return a;
    }());
    CHECK(other.find(DeviceId{5})->observedBus == "rio");
}

TEST_CASE("hub: retired devices leave the loopback set and stop resolving, re-announce revives them") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    hub.onAnnounce(pwm(2, 0));
    CHECK(hub.loopbackSet().loopback == std::vector<DeviceId>{DeviceId{2}});

    auto retired = pwm(2, 0);
    retired.retired = true;
    hub.onAnnounce(retired);
    CHECK_FALSE(hub.find(DeviceId{2})->live);
    CHECK(hub.loopbackSet().loopback.empty());
    CHECK_FALSE(hasWarning(hub, "unmapped_loopback"));

    auto retiredMapped = talonFxAnnounce(1, 1);
    retiredMapped.retired = true;
    hub.onAnnounce(retiredMapped);
    CHECK_FALSE(hub.resolve(kSlotA).has_value());

    hub.onAnnounce(pwm(2, 0));
    CHECK(hub.find(DeviceId{2})->live);
    CHECK(hub.discovered().size() == 2);  // idempotent: no duplicate entry
}

TEST_CASE("hub: clearDevices forgets the robot's devices but keeps the mappings, a new session id works") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    hub.onActuatorFrame(frame({{DeviceId{1}, 0, 1.0}}));
    hub.clearDevices();
    CHECK(hub.discovered().empty());
    CHECK(hub.boundDevice(kSlotA).has_value());
    CHECK_FALSE(hub.motorOutput(kSlotA).valid);
    CHECK(hub.loopbackSet().loopback.empty());

    hub.onAnnounce(talonFxAnnounce(77, 1));  // robot restarted: same physical device, new runtime id
    CHECK(*hub.resolve(kSlotA) == DeviceId{77});
    CHECK_FALSE(hub.motorOutput(kSlotA).valid);  // outputs of the previous run are gone
    hub.onActuatorFrame(frame({{DeviceId{77}, 0, 0.3}}));
    CHECK(hub.motorOutput(kSlotA).dutyCycle == 0.3);
}

TEST_CASE("hub: a re-announce of the same physical device under a new id re-keys it in place") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    hub.onAnnounce(talonFxAnnounce(9, 1));
    REQUIRE(hub.discovered().size() == 1);
    CHECK(hub.discovered()[0].id == DeviceId{9});
    CHECK(hub.find(DeviceId{1}) == nullptr);
}

TEST_CASE("hub: delta sensor frames suppress sub-deadband noise but keep exact zero transitions") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());

    proto::SensorFrame out;
    hub.writeMotorFeedback(kSlotA, MotorFeedback{1.0, 2.0, 10.0, {}, {}});
    hub.buildSensorFrame(out, false);
    CHECK(out.samples.size() >= 3);

    // Sub-deadband jitter on pos/vel/acc produces zero delta samples.
    hub.writeMotorFeedback(kSlotA, MotorFeedback{1.0 + 1e-6, 2.0 + 1e-5, 10.0 + 0.05, {}, {}});
    hub.buildSensorFrame(out, false);
    CHECK(out.samples.empty());

    // Exact transition back to zero is always emitted.
    hub.writeMotorFeedback(kSlotA, MotorFeedback{1.0, 0.0, 0.0, {}, {}});
    hub.buildSensorFrame(out, false);
    CHECK(out.samples.size() == 2);
}

TEST_CASE("hub: slot_missing_device only after discovery completed, slot_incompatible by declared slot types") {
    DeviceHub hub;
    REQUIRE(hub.bind(kSlotA, kTalon1).ok());
    CHECK_FALSE(hasWarning(hub, "slot_missing_device"));
    hub.markDiscoveryComplete();
    CHECK(hub.discoveryComplete());
    CHECK(hasWarning(hub, "slot_missing_device"));
    hub.onAnnounce(talonFxAnnounce(1, 1));
    CHECK_FALSE(hasWarning(hub, "slot_missing_device"));

    hub.declareSlots("arm", {{"motor", "Motor", SlotType::Motor, true, "", "", 0}, {"encoder", "Enc", SlotType::LimitSwitch, false, "", "", 0}});
    CHECK_FALSE(hasWarning(hub, "slot_incompatible"));
    hub.unbind(kSlotA);
    REQUIRE(hub.bind(kSlotB, kTalon1).ok());  // a TalonFX cannot be a limit switch (no DigitalInput capability)
    CHECK(hasWarning(hub, "slot_incompatible"));
    hub.clearSlotDeclarations();
    CHECK_FALSE(hasWarning(hub, "slot_incompatible"));
}

TEST_CASE("hub: persisted mappings round trip and the revision tracks loopback changes") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    const std::uint64_t r0 = hub.mappingRevision();
    const std::vector<SlotMapping> saved = {{kSlotA, kTalon1}, {kSlotB, DeviceKey{"phoenix6", "talonfx", 2, "rio", -1}}};
    REQUIRE(hub.loadMappings(saved).ok());
    CHECK(hub.mappingRevision() > r0);  // device 1 left the loopback set
    CHECK(hub.exportMappings().size() == 2);
    const auto exported = hub.exportMappings();  // ordered by slot address
    REQUIRE(exported.size() == 2);
    CHECK(std::find(exported.begin(), exported.end(), saved[0]) != exported.end());
    CHECK(std::find(exported.begin(), exported.end(), saved[1]) != exported.end());

    const std::uint64_t r1 = hub.mappingRevision();
    hub.unbind(kSlotB);  // device 2 was never discovered: loopback set unchanged
    CHECK(hub.mappingRevision() == r1);

    DeviceHub partial;
    const auto status = partial.loadMappings(std::vector<SlotMapping>{{kSlotA, kTalon1}, {kSlotB, kTalon1}, {{"c", "motor"}, DeviceKey{"hal", "pwm", 1, "rio", -1}}});
    CHECK_FALSE(status.ok());  // second one steals the device
    CHECK(partial.exportMappings().size() == 2);  // the others were still applied
}

TEST_CASE("hub: a reversed motor slot flips its command and its rotor feedback") {
    DeviceHub hub;
    hub.onAnnounce(talonFxAnnounce(1, 1));
    hub.onAnnounce(talonFxAnnounce(2, 2));
    const SlotAddress second{"arm", "motor2"};
    const DeviceKey talon2{"phoenix6", "talonfx", 2, "rio", -1};
    REQUIRE(hub.loadMappings(std::vector<SlotMapping>{{kSlotA, kTalon1}, {second, talon2, true}}).ok());
    CHECK_FALSE(hub.isReversed(kSlotA));
    CHECK(hub.isReversed(second));

    hub.onActuatorFrame(frame({{DeviceId{1}, 0, 0.5}, {DeviceId{1}, 1, 6.0}, {DeviceId{1}, 2, 20.0},
                               {DeviceId{2}, 0, 0.5}, {DeviceId{2}, 1, 6.0}, {DeviceId{2}, 2, 20.0}}));
    const MotorOutput a = hub.motorOutput(kSlotA), b = hub.motorOutput(second);
    CHECK(a.voltageV == 6.0);
    CHECK(b.voltageV == -6.0);
    CHECK(b.dutyCycle == -0.5);
    CHECK(b.torqueCurrentA == -20.0);

    MotorFeedback fb;
    fb.shaftPositionRad = 2.0 * kTwoPi;
    fb.shaftVelocityRadPerS = 3.0 * kTwoPi;
    fb.shaftAccelerationRadPerS2 = 4.0 * kTwoPi;
    hub.writeMotorFeedback(kSlotA, fb);
    hub.writeMotorFeedback(second, fb);
    proto::SensorFrame out;
    hub.buildSensorFrame(out, true);
    auto valueOf = [&](std::uint32_t device, std::uint16_t index) {
        for (const auto& s : out.samples)
            if (s.device == DeviceId{device} && s.signal == index) return s.value;
        return -999.0;
    };
    CHECK(valueOf(1, 3) == doctest::Approx(2.0));
    CHECK(valueOf(2, 3) == doctest::Approx(-2.0));
    CHECK(valueOf(2, 4) == doctest::Approx(-3.0));
    CHECK(valueOf(2, 5) == doctest::Approx(-4.0));

    const auto exported = hub.exportMappings();
    CHECK(std::find(exported.begin(), exported.end(), SlotMapping{second, talon2, true}) != exported.end());
    hub.unbind(second);
    CHECK_FALSE(hub.isReversed(second));
}

TEST_CASE("hub: declared slot feedback specs convert SI output-shaft state into rotor and encoder rotations") {
    DeviceHub hub;
    proto::DeviceAnnounce talon = talonFxAnnounce(1, 1);
    talon.signalSpecs.push_back(doubleSignal(signal::kMotorFamily, SignalDirection::Input));  // index 7
    proto::DeviceAnnounce cancoder;
    cancoder.id = DeviceId{2};
    cancoder.descriptor = {"phoenix6", "cancoder", "ctre", 21, kBusUnknown, -1, {}, "", ""};
    cancoder.descriptor.capabilities = Capability::PositionSensor | Capability::VelocitySensor;
    cancoder.signalSpecs = {
        doubleSignal(signal::kPosition, SignalDirection::Input),
        doubleSignal(signal::kVelocity, SignalDirection::Input),
    };
    hub.onAnnounce(talon);
    hub.onAnnounce(cancoder);

    SlotSpec motor{"motor", "Motor", SlotType::Motor, true, "", "", 0,
                   SlotFeedbackSpec{12.0, false, 0.0, MotorFamily::KrakenX60}};
    SlotSpec encoder{"encoder", "Encoder", SlotType::PositionSensor, false, "", "", 0,
                     SlotFeedbackSpec{4.0, true, 0.25, MotorFamily::Unknown}};
    hub.declareSlots("arm", {motor, encoder});
    REQUIRE(hub.loadMappings(std::vector<SlotMapping>{
                                 {kSlotA, kTalon1, true},  // reversed motor, encoder mapping is NOT reversed by flag
                                 {kSlotB, cancoder.descriptor.key(), true}})
                .ok());

    MotorFeedback mfb;
    mfb.shaftPositionRad = 0.1 * kTwoPi;
    mfb.shaftVelocityRadPerS = 0.5 * kTwoPi;
    mfb.shaftAccelerationRadPerS2 = 2.0 * kTwoPi;
    hub.writeMotorFeedback(kSlotA, mfb);

    EncoderFeedback efb;
    efb.shaftPositionRad = 0.5 * kTwoPi;
    efb.shaftVelocityRadPerS = 2.0 * kTwoPi;
    hub.writeEncoder(kSlotB, efb);

    proto::SensorFrame out;
    hub.buildSensorFrame(out, false);
    auto sample = [&](std::uint32_t dev, std::uint16_t sig) {
        for (const auto& s : out.samples)
            if (s.device == DeviceId{dev} && s.signal == sig) return s.value;
        return -999.0;
    };
    // Motor: 0.1 rot * 12.0 ratio * (-1 reversed) = -1.2 rot; motorFamily forwarded once.
    CHECK(sample(1, 3) == doctest::Approx(-1.2));
    CHECK(sample(1, 4) == doctest::Approx(-6.0));
    CHECK(sample(1, 5) == doctest::Approx(-24.0));
    CHECK(sample(1, 7) == static_cast<double>(static_cast<int>(MotorFamily::KrakenX60)));

    // Encoder: 0.5 rot * (-4.0 inverted sensorRatio) + 0.25 offset = -1.75 rot; mapping.reversed ignored on encoders.
    CHECK(sample(2, 0) == doctest::Approx(-1.75));
    CHECK(sample(2, 1) == doctest::Approx(-8.0));

    // Unchanged motorFamily is not resent in subsequent delta frames.
    mfb.shaftPositionRad = 0.2 * kTwoPi;
    hub.writeMotorFeedback(kSlotA, mfb);
    hub.buildSensorFrame(out, false);
    CHECK(sample(1, 3) == doctest::Approx(-2.4));
    CHECK(sample(1, 7) == -999.0);
}