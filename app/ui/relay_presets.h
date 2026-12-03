#pragma once

// Canonical Azure relay address presets shared by the main emulator and the simplified desktop client.
// Guarded against drift from infra/relay/main.bicep by infra/relay/tests/test_relay_presets.py.

#include <cstdint>
#include <string>
#include <string_view>

namespace wpiemu::app::ui {

inline constexpr std::string_view kRelayRegion = "southcentralus";
inline constexpr std::string_view kRelayDnsSuffix = "47c926";
inline constexpr std::uint16_t kDefaultRelayPort = 7777;

enum class RelayPreset {
    Production = 0,
    Development = 1,
    Custom = 2,
};

inline std::string relayHostForEnvironment(std::string_view env) {
    return "wpiemu-relay-" + std::string(env) + std::string(kRelayDnsSuffix) + "." +
           std::string(kRelayRegion) + ".azurecontainer.io";
}

inline std::string productionRelayHost() { return relayHostForEnvironment("prod"); }
inline std::string developmentRelayHost() { return relayHostForEnvironment("dev"); }

// Development builds use the placeholder version "0.0.0" (see tools/release_version.py) or a "-dev" suffix.
// Production release builds hide and ignore the Development relay preset, using Production automatically.
inline bool isDevBuild(std::string_view appVersion) {
    return appVersion.empty() || appVersion == "0.0.0" || appVersion.find("-dev") != std::string_view::npos;
}

inline RelayPreset effectiveRelayPreset(int storedPreset, std::string_view appVersion) {
    if (storedPreset == static_cast<int>(RelayPreset::Custom)) return RelayPreset::Custom;
    if (storedPreset == static_cast<int>(RelayPreset::Development) && isDevBuild(appVersion)) {
        return RelayPreset::Development;
    }
    return RelayPreset::Production;
}

}  // namespace wpiemu::app::ui
