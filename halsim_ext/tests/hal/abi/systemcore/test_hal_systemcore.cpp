#include <doctest/doctest.h>

#include <atomic>
#include <limits>
#include <thread>

#include "fakes.h"
#include "scoped_env.h"
#include "wpi/hal/CAN.h"
#include "wpi/hal/CANAPITypes.h"
#include "wpi/hal/DIO.h"
#include "wpi/hal/DriverStation.h"
#include "wpi/hal/QuadratureEncoder.h"
#include "wpi/hal/Extensions.h"
#include "wpi/hal/HAL.h"
#include "wpi/hal/IMU.h"
#include "wpi/hal/Notifier.h"
#include "wpi/hal/PWM.h"
#include "wpi/hal/SimDevice.h"
#include "wpi/hal/simulation/DIOData.h"
#include "wpi/hal/simulation/DriverStationData.h"
#include "wpi/hal/simulation/QuadratureEncoderData.h"
#include "wpi/hal/simulation/MockHooks.h"
#include "wpi/hal/simulation/PWMData.h"
#include "wpi/util/Synchronization.h"
#include "wpiemu/halsim_ext/hal_sim_platform.h"
#include "wpiemu/ipc/binary_codec.h"
#include "wpiemu/ipc/endpoint.h"
#include "wpiemu/ipc/local_ipc.h"
#include "wpiemu/sdk/testing/fake_emulator.h"

using namespace wpiemu;
using namespace wpiemu::halsim;
using namespace wpiemu::halsim::testing;

TEST_CASE("2027 HAL: driver station converts modes, joystick masks and POV hats") {
    HalSimPlatform platform;
    proto::DsState ds;
    ds.enabled = true;
    ds.mode = proto::RobotMode::Autonomous;
    ds.station = proto::AllianceStation::Blue2;
    ds.gameSpecificMessage = "ABC";
    auto& joystick = ds.joysticks[0];
    joystick.present = true;
    // Canonical gamepad layout: 0=LX, 1=LY, 2=LT, 3=RT, 4=RX, 5=RY
    joystick.axes = {-1.0f, 0.5f, 0.25f, 0.75f, -0.4f, 0.8f};
    joystick.povs = {45, 180, 315, -1};
    joystick.buttonCount = 12;
    // Press A(0), LB(4), RB(5), Back(6), Start(7), LS(8), RS(9), extra Button 11(10)
    joystick.buttons = (1u << 0) | (1u << 4) | (1u << 5) | (1u << 6) | (1u << 7) | (1u << 8) | (1u << 9) | (1u << 10);
    platform.driverStation().apply(ds);
    CHECK(HALSIM_GetDriverStationRobotMode() == HAL_ROBOT_MODE_AUTONOMOUS);
    CHECK(HALSIM_GetDriverStationEnabled());
    CHECK(HALSIM_GetDriverStationAllianceStationId() == HAL_ALLIANCE_STATION_BLUE_2);
    HAL_JoystickAxes axes{};
    HALSIM_GetJoystickAxes(0, &axes);
    // SystemCore / SDL3 layout: 0=LX, 1=LY, 2=RX, 3=RY, 4=LT, 5=RT
    CHECK(axes.available == 0x3fu);
    CHECK(axes.axes[0] == doctest::Approx(-1.0));
    CHECK(axes.axes[1] == doctest::Approx(0.5));
    CHECK(axes.axes[2] == doctest::Approx(-0.4));
    CHECK(axes.axes[3] == doctest::Approx(0.8));
    CHECK(axes.axes[4] == doctest::Approx(0.25));
    CHECK(axes.axes[5] == doctest::Approx(0.75));
    HAL_JoystickPOVs povs{};
    HALSIM_GetJoystickPOVs(0, &povs);
    CHECK(povs.available == 15);
    CHECK(povs.povs[0] == HAL_JOYSTICK_POV_RIGHT_UP);
    CHECK(povs.povs[1] == HAL_JOYSTICK_POV_DOWN);
    CHECK(povs.povs[2] == HAL_JOYSTICK_POV_LEFT_UP);
    CHECK(povs.povs[3] == HAL_JOYSTICK_POV_CENTERED);
    HAL_JoystickButtons buttons{};
    HALSIM_GetJoystickButtons(0, &buttons);
    // SystemCore XboxController buttons: A(0), View(4), Menu(6), LS(7), RS(8), LB(9), RB(10),
    // DpadUp(11) & DpadRight(14) from povs[0]=45 deg, extra Button 11(15).
    const std::uint64_t expectedButtons = (1ull << 0) | (1ull << 4) | (1ull << 6) | (1ull << 7) | (1ull << 8) |
                                          (1ull << 9) | (1ull << 10) | (1ull << 11) | (1ull << 14) | (1ull << 15);
    CHECK(buttons.buttons == expectedButtons);
    CHECK((buttons.available & expectedButtons) == expectedButtons);
    CHECK((buttons.available & (1ull << 5)) == 0);  // Xbox guide button not exposed by canonical layout
    HAL_GameData game{};
    HALSIM_GetGameData(&game);
    CHECK(std::string(game.gameData) == "ABC");
    ds.mode = proto::RobotMode::Test;
    ds.eStop = true;
    joystick.present = false;
    platform.driverStation().apply(ds);
    CHECK(HALSIM_GetDriverStationRobotMode() == HAL_ROBOT_MODE_UTILITY);
    CHECK_FALSE(HALSIM_GetDriverStationEnabled());
    HALSIM_GetJoystickButtons(0, &buttons);
    CHECK(buttons.available == 0);
}

namespace {
class Robot2027 {
public:
    Robot2027() {
        std::int32_t status = 0;
        notifier_ = HAL_CreateNotifier(&status);
        thread_ = std::thread([this] { run(); });
    }
    ~Robot2027() {
        stop_ = true;
        HAL_DestroyNotifier(notifier_);
        thread_.join();
    }
    std::atomic<int> loops{0};
    std::atomic<bool> inputSeen{false};
    std::atomic<bool> enabledSeen{false};

private:
    void run() {
        std::int32_t status = 0;
        const auto pwm = HAL_InitializePWMPort(2, "2027 robot", &status);
        const auto dio = HAL_InitializeDIOPort(1, true, "2027 robot", &status);
        HAL_ObserveUserProgramStarting();
        HAL_SetNotifierAlarm(notifier_, 20000000, 20000000, false, true, &status);
        while (!stop_ && WPI_WaitForObject(notifier_)) {
            if (stop_) break;
            const bool enabled = HALSIM_GetDriverStationEnabled() != 0;
            enabledSeen = enabled;
            HAL_SetPWMPulseTimeMicroseconds(pwm, enabled ? 1750 : 1500, &status);
            inputSeen = HAL_GetDIO(dio, &status) == 0;
            ++loops;
            HAL_SimPeriodicAfter();
            HAL_AcknowledgeNotifierAlarm(notifier_, &status);
        }
        HAL_FreePWMPort(pwm);
        HAL_FreeDIOPort(dio);
    }
    HAL_NotifierHandle notifier_ = 0;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};
}

TEST_CASE("2027 extension: real library handshakes and exchanges lockstep ticks over local IPC") {
    const auto endpoint = ipc::ConnectionEndpoint::generate();
    auto server = ipc::makeLocalServer(endpoint);
    REQUIRE(server);
    REQUIRE(server.value()->listen());
    auto codec = std::make_shared<ipc::BinaryMessageCodec>();
    std::unique_ptr<sdk::testing::FakeEmulator> emulator;
    std::thread accepting([&] {
        auto transport = server.value()->accept(10s);
        if (transport && transport.value()) {
            emulator = std::make_unique<sdk::testing::FakeEmulator>(std::move(transport).value(), codec);
            auto ack = defaultAck();
            ack.watchdogTimeoutMs = 5000;
            emulator->autoAck(ack);
        }
    });
    const test_support::ScopedEnv endpointVar("WPIEMU_IPC_ENDPOINT", endpoint.address());
    const int rc = HAL_LoadOneExtension(WPIEMU_EXTENSION_PATH);
    accepting.join();
    REQUIRE(rc == 0);
    REQUIRE(emulator);
    const auto hello = emulator->take<proto::Hello>(2s);
    REQUIRE(hello);
    CHECK(hello->wpilibYear == std::atoi(WPIEMU_WPILIB_VERSION));
    CHECK(hello->wpilibVersion == WPIEMU_WPILIB_VERSION);
    CHECK(HALSIM_IsTimingPaused());
    Robot2027 robot;
    REQUIRE(emulator->waitForLifecycle(5s));
    const auto dio = emulator->take<proto::DeviceAnnounce>(2s, [](const auto& a) {
        return a.descriptor.type == "dio" && a.descriptor.id == 1;
    });
    const auto pwm = emulator->take<proto::DeviceAnnounce>(2s, [](const auto& a) {
        return a.descriptor.type == "pwm" && a.descriptor.id == 2;
    });
    REQUIRE(dio);
    REQUIRE(pwm);
    proto::DsState ds;
    ds.enabled = true;
    ds.mode = proto::RobotMode::Teleop;
    REQUIRE(emulator->sendDs(ds));
    const auto start = HAL_GetMonotonicTime();
    bool outputSeen = false;
    for (int i = 0; i < 40; ++i) {
        const auto ack = emulator->tick({{dio->id, 0, 0.0}}, 5000, 12.0, 5s);
        REQUIRE(ack);
        REQUIRE(ack->result == proto::TickResult::Completed);
        for (const auto& sample : ack->samples)
            if (sample.device == pwm->id && sample.value == 1750) outputSeen = true;
    }
    CHECK(HAL_GetMonotonicTime() - start == 200000000);
    CHECK(robot.loops == 10);
    CHECK(robot.inputSeen);
    CHECK(robot.enabledSeen);
    CHECK(outputSeen);
    emulator->disconnect();
    REQUIRE(waitUntil([] { return !HALSIM_IsTimingPaused(); }, 5s));
    const auto before = robot.loops.load();
    CHECK(waitUntil([&] { return robot.loops > before; }, 3s));
}
