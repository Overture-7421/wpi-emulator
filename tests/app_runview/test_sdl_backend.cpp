#include <doctest/doctest.h>

#include "joystick_source.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <vector>
#endif

using namespace wpiemu::app::runview;

TEST_CASE("the default gamepad backend, when compiled in, initialises and enumerates without a device") {
    const auto provider = createDefaultJoystickProvider();
    if (!provider) return;   // build without SDL2: keyboard only
    CHECK(provider->backendName() == QStringLiteral("SDL2"));
    provider->pump();
    for (const auto& source : provider->sources()) {
        const joy::RawInput raw = source->poll();   // any attached pad reports the WPILib Xbox layout
        CHECK(raw.axes.size() == joy::kAxisCount);
    }

#if defined(_WIN32)
    // Regression guard: SDL2's RAWINPUT joystick backend must not register WM_INPUT sinks on Windows,
    // otherwise high-polling controllers (1-8 kHz) exhaust the 10,000 per-process USER handle quota.
    UINT count = 0;
    (void)GetRegisteredRawInputDevices(nullptr, &count, sizeof(RAWINPUTDEVICE));
    std::vector<RAWINPUTDEVICE> devices(count > 0 ? count : 16);
    count = static_cast<UINT>(devices.size());
    const UINT got = GetRegisteredRawInputDevices(devices.data(), &count, sizeof(RAWINPUTDEVICE));
    REQUIRE(got != static_cast<UINT>(-1));
    int registeredJoystickRawInputs = 0;
    for (UINT i = 0; i < got; ++i) {
        if (devices[i].usUsagePage == 0x01 &&
            (devices[i].usUsage == 0x04 || devices[i].usUsage == 0x05 || devices[i].usUsage == 0x08)) {
            ++registeredJoystickRawInputs;
        }
    }
    CHECK(registeredJoystickRawInputs == 0);
#endif
}
