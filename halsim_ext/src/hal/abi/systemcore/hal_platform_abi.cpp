// Platform HAL calls of the systemcore generation (WPILib 2027): nanosecond clock, a robot-mode enum, 16-bit availability
// masks for axes/POVs/buttons, no controller input current, and CAN-bus and smart-IO port families.
#include "hal_platform_abi.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <thread>

#include "wpiemu/hal_abi/hal_includes.h"

namespace wpiemu::halsim::abi {

namespace proto = sdk::proto;

bool schedulerArmed() { return HALSIM_GetNextNotifierTimeout() != std::numeric_limits<std::int64_t>::max(); }

void stepTiming(std::uint64_t deltaUs, const std::atomic<std::uint64_t>* robotLoops) {
    constexpr auto limit = static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max() / 1000);
    if (deltaUs > limit) throw std::overflow_error("HAL timing step exceeds nanosecond range");
    std::int64_t remaining = static_cast<std::int64_t>(deltaUs) * 1000;

    // TODO(wpilib-2027): Once WPILib 2027 is upgraded past v2027.0.0-alpha-8 to a release
    // containing wpilibsuite/allwpilib#9770 (commit 1e1d9cd8, merged 2026-11-29: notify_all on
    // notifier acknowledge), re-benchmark plain HALSIM_StepTiming(deltaNs) in SessionMode::Armed
    // and remove this HALSIM_StepTimingAsync + yield workaround if native wakeups match <=0.8 ms.
    //
    // WPILib 2027 alpha-7 / alpha-8 lack upstream PR #9770 (notify_all on notifier ack), so
    // HALSIM_StepTiming(delta) sleeps out DoWaitNotifiers's 1 ms wait_for timeout (~1.8-2.0 ms on
    // Windows) on every single notifier wakeup — and repeats it per staggered phase when timing
    // was paused mid-run (SessionMode::Armed -> BeginLockstep). Advance via HALSIM_StepTimingAsync
    // in sub-steps bounded by the shortest active periodic notifier interval, yield briefly so woken
    // callbacks can acknowledge (waiting on SimPeriodicAfterCallback when a 50 Hz TimedRobot loop is
    // due), and finish with HALSIM_StepTiming(0) as an exact lockstep barrier.
    HALSIM_StepTiming(0);

    HALSIM_NotifierInfo infos[32];
    const int32_t infoCount = std::min<int32_t>(HALSIM_GetNotifierInfo(infos, 32), 32);
    std::int64_t minInterval = remaining;
    for (int32_t i = 0; i < infoCount; ++i) {
        if (infos[i].intervalTime > 0 && infos[i].intervalTime < minInterval) {
            minInterval = infos[i].intervalTime;
        }
    }

    while (remaining > 0) {
        const std::int64_t curTime = HAL_GetMonotonicTime();
        const std::int64_t nextTimeout = HALSIM_GetNextNotifierTimeout();
        if (nextTimeout > curTime + remaining) {
            HALSIM_StepTimingAsync(remaining);
            remaining = 0;
            break;
        }
        const std::int64_t step = std::min(remaining, minInterval);
        const std::int64_t targetTime = curTime + step;

        bool slowLoopDue = false;
        const int32_t liveCount = std::min<int32_t>(HALSIM_GetNotifierInfo(infos, 32), 32);
        for (int32_t i = 0; i < liveCount; ++i) {
            if (infos[i].alarmTime <= targetTime && infos[i].intervalTime >= 15'000'000) {
                slowLoopDue = true;
                break;
            }
        }
        const std::uint64_t loopsBefore = robotLoops != nullptr ? robotLoops->load(std::memory_order_relaxed) : 0;

        HALSIM_StepTimingAsync(step);
        remaining -= step;

        if (slowLoopDue && robotLoops != nullptr) {
            const auto maxUntil = std::chrono::steady_clock::now() + std::chrono::microseconds(2000);
            while (robotLoops->load(std::memory_order_relaxed) == loopsBefore &&
                   std::chrono::steady_clock::now() < maxUntil) {
                std::this_thread::yield();
            }
            const auto ackGrace = std::chrono::steady_clock::now() + std::chrono::microseconds(120);
            while (std::chrono::steady_clock::now() < ackGrace) {
                std::this_thread::yield();
            }
        } else {
            const auto yieldUntil = std::chrono::steady_clock::now() + std::chrono::microseconds(300);
            while (std::chrono::steady_clock::now() < yieldUntil) {
                std::this_thread::yield();
            }
        }
        HALSIM_StepTiming(0);
    }
}

void setRobotMode(proto::RobotMode mode) {
    HALSIM_SetDriverStationRobotMode(mode == proto::RobotMode::Autonomous ? HAL_ROBOT_MODE_AUTONOMOUS
                                     : mode == proto::RobotMode::Test     ? HAL_ROBOT_MODE_UTILITY
                                                                          : HAL_ROBOT_MODE_TELEOPERATED);
}

void setAllianceStation(proto::AllianceStation station) {
    HAL_AllianceStationID id = HAL_ALLIANCE_STATION_UNKNOWN;
    switch (station) {
        case proto::AllianceStation::Red1: id = HAL_ALLIANCE_STATION_RED_1; break;
        case proto::AllianceStation::Red2: id = HAL_ALLIANCE_STATION_RED_2; break;
        case proto::AllianceStation::Red3: id = HAL_ALLIANCE_STATION_RED_3; break;
        case proto::AllianceStation::Blue1: id = HAL_ALLIANCE_STATION_BLUE_1; break;
        case proto::AllianceStation::Blue2: id = HAL_ALLIANCE_STATION_BLUE_2; break;
        case proto::AllianceStation::Blue3: id = HAL_ALLIANCE_STATION_BLUE_3; break;
    }
    HALSIM_SetDriverStationAllianceStationId(id);
}

void setGameMessage(const std::string& message) {
    const WPI_String text{message.data(), message.size()};
    HALSIM_SetGameDataString(&text);
}

std::size_t maxJoysticks() { return HAL_MAX_JOYSTICKS; }

namespace {

// The emulator's canonical JoystickState uses the roboRIO / XInput slot layout (see app/runview/joystick_types.cpp):
//   Axes:    0=LX, 1=LY, 2=LT, 3=RT, 4=RX, 5=RY
//   Buttons: 0=A, 1=B, 2=X, 3=Y, 4=LB, 5=RB, 6=Back, 7=Start, 8=LS, 9=RS, 10..31=extra
// WPILib 2027 (systemcore) XboxController / FIRST DS uses SDL3 standard gamepad ordering:
//   Axes:    0=LX, 1=LY, 2=RX, 3=RY, 4=LT, 5=RT
//   Buttons: 0=A, 1=B, 2=X, 3=Y, 4=View(Back), 5=Xbox, 6=Menu(Start), 7=LS, 8=RS,
//            9=LB, 10=RB, 11=DpadUp, 12=DpadDown, 13=DpadLeft, 14=DpadRight
constexpr std::size_t mapCanonicalAxisToSystemcore(std::size_t canonicalAxis) {
    switch (canonicalAxis) {
        case 2: return 4;  // Left trigger
        case 3: return 5;  // Right trigger
        case 4: return 2;  // Right stick X
        case 5: return 3;  // Right stick Y
        default: return canonicalAxis;
    }
}

constexpr int mapCanonicalButtonToSystemcore(int canonicalButton) {
    switch (canonicalButton) {
        case 0: return 0;   // A
        case 1: return 1;   // B
        case 2: return 2;   // X
        case 3: return 3;   // Y
        case 4: return 9;   // Left bumper
        case 5: return 10;  // Right bumper
        case 6: return 4;   // Back -> View
        case 7: return 6;   // Start -> Menu
        case 8: return 7;   // Left stick
        case 9: return 8;   // Right stick
        default: return canonicalButton + 5;  // Extra buttons start after DpadRight (14) at bit 15
    }
}

}  // namespace

void setJoystick(int index, const proto::JoystickState& j) {
    HAL_JoystickAxes axes{};
    HAL_JoystickPOVs povs{};
    HAL_JoystickButtons buttons{};
    HAL_JoystickDescriptor descriptor{};
    if (j.present) {
        const auto axisCount = std::min<std::size_t>(j.axes.size(), HAL_MAX_JOYSTICK_AXES);
        for (std::size_t a = 0; a < axisCount; ++a) {
            const std::size_t dst = mapCanonicalAxisToSystemcore(a);
            if (dst >= HAL_MAX_JOYSTICK_AXES) continue;
            const float value = std::clamp(j.axes[a], -1.0f, 1.0f);
            axes.available |= static_cast<std::uint16_t>(1u << dst);
            axes.axes[dst] = value;
            axes.raw[dst] = static_cast<std::int16_t>(std::lround(value * 32767.0f));
        }
        const auto povCount = std::min<std::size_t>(j.povs.size(), HAL_MAX_JOYSTICK_POVS);
        povs.available = static_cast<std::uint8_t>((1u << povCount) - 1u);
        constexpr HAL_JoystickPOV hats[]{HAL_JOYSTICK_POV_UP,         HAL_JOYSTICK_POV_RIGHT_UP, HAL_JOYSTICK_POV_RIGHT,
                                         HAL_JOYSTICK_POV_RIGHT_DOWN, HAL_JOYSTICK_POV_DOWN,     HAL_JOYSTICK_POV_LEFT_DOWN,
                                         HAL_JOYSTICK_POV_LEFT,       HAL_JOYSTICK_POV_LEFT_UP};
        for (std::size_t p = 0; p < povCount; ++p) {
            const int degrees = j.povs[p];
            povs.povs[p] = degrees >= 0 && degrees < 360 ? hats[((degrees + 22) / 45) % 8] : HAL_JOYSTICK_POV_CENTERED;
        }
        const int buttonCount = std::clamp<int>(j.buttonCount, 0, 32);
        for (int b = 0; b < buttonCount; ++b) {
            const int dst = mapCanonicalButtonToSystemcore(b);
            if (dst < 0 || dst >= 64) continue;
            const std::uint64_t mask = std::uint64_t{1} << dst;
            buttons.available |= mask;
            if ((j.buttons & (std::uint32_t{1} << b)) != 0) buttons.buttons |= mask;
        }
        if (povCount > 0) {
            buttons.available |= (std::uint64_t{1} << 11) | (std::uint64_t{1} << 12) |
                                 (std::uint64_t{1} << 13) | (std::uint64_t{1} << 14);
            if ((povs.povs[0] & HAL_JOYSTICK_POV_UP) != 0) buttons.buttons |= (std::uint64_t{1} << 11);
            if ((povs.povs[0] & HAL_JOYSTICK_POV_DOWN) != 0) buttons.buttons |= (std::uint64_t{1} << 12);
            if ((povs.povs[0] & HAL_JOYSTICK_POV_LEFT) != 0) buttons.buttons |= (std::uint64_t{1} << 13);
            if ((povs.povs[0] & HAL_JOYSTICK_POV_RIGHT) != 0) buttons.buttons |= (std::uint64_t{1} << 14);
        }
        descriptor.isGamepad = 1;
        descriptor.gamepadType = 1;  // Standard gamepad (SDL3 / WPILib 2027 XboxController)
        std::snprintf(descriptor.name, sizeof(descriptor.name), "WPI Emulator gamepad %d", index);
    }
    HALSIM_SetJoystickDescriptor(index, &descriptor);
    HALSIM_SetJoystickAxes(index, &axes);
    HALSIM_SetJoystickPOVs(index, &povs);
    HALSIM_SetJoystickButtons(index, &buttons);
}

void setBatteryVoltage(double volts) { HALSIM_SetSystemcoreVInVoltage(volts); }
void setBatteryCurrent(double) {}   // the controller has no HAL input-current channel

std::int32_t encoderChannelCount() { return HAL_GetNumQuadratureEncoders(); }
std::vector<std::pair<std::string, std::int32_t>> extraPortCounts() {
    return {{"can_bus", HAL_GetNumCanBuses()}, {"smart_io", HAL_GetNumSmartIo()}};
}

}  // namespace wpiemu::halsim::abi
