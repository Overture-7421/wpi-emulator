#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "wpiemu/sdk/config/zone.h"
#include "wpiemu/sdk/game/zone_kind.h"

namespace wpiemu::plugins::game_2027 {

namespace zone_kind {
inline constexpr std::string_view kPickup = "game_2027.pickup";
inline constexpr std::string_view kLauncher = "game_2027.launcher";
inline constexpr std::string_view kPlankPress = "game_2027.plank_press";
}  // namespace zone_kind

struct PickupZoneProps {
    std::string pieceType = "boulder";  // "boulder" | "doubloon" | "any"
    int maxCapacity = 3;
    double intakeRateHz = 6.0;
};

struct LauncherZoneProps {
    std::string pieceType = "boulder";  // "boulder" | "doubloon"
    double fixedExitSpeedMps = 10.0;
    double fireRateHz = 3.0;
    double pitchRad = 0.785;            // default 45 deg
    std::string flywheelMechanism;
    double wheelRadiusM = 0.05;
    double efficiency = 0.85;
    std::string hoodMechanism;
    double minExitSpeedMps = 1.0;
    double shotGhostS = 0.25;
};

struct PlankPressZoneProps {
    double pressForceN = 600.0;
};

std::vector<sdk::ZoneKindInfo> zoneKinds();
PickupZoneProps parsePickupProps(const sdk::Value& props);
LauncherZoneProps parseLauncherProps(const sdk::Value& props);
PlankPressZoneProps parsePlankPressProps(const sdk::Value& props);

}  // namespace wpiemu::plugins::game_2027
