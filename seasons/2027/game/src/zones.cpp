#include "wpiemu/plugins/game_2027/zones.h"

#include "wpiemu/sdk/config/config_bindings.h"
#include "wpiemu/sdk/config/property_builders.h"

namespace wpiemu::plugins::game_2027 {
namespace {

using sdk::PropertyUnit;
namespace props = sdk::props;

sdk::ConfigBindings<PickupZoneProps> pickupBindings() {
    sdk::ConfigBindings<PickupZoneProps> b;
    b.add(props::choice("pieceType", "Piece type", "Intake", "boulder",
                        {{"boulder", "Boulders (11\" spheres)"},
                         {"doubloon", "Doubloons (Gold & Diamond cubes)"},
                         {"any", "Either (enforces no-mixing G403)"}},
                        "Which scoring elements this intake collects."),
          &PickupZoneProps::pieceType);
    b.add(props::integer("maxCapacity", "Max capacity", "Intake", 3, 1, 3,
                         "Carry limit for this robot (G403: max 3)."),
          &PickupZoneProps::maxCapacity);
    b.add(props::real("intakeRateHz", "Intake rate", "Intake", 6.0, 0.5, 50.0, PropertyUnit::None,
                      "Maximum pieces absorbed per second."),
          &PickupZoneProps::intakeRateHz);
    return b;
}

sdk::ConfigBindings<LauncherZoneProps> launcherBindings() {
    sdk::ConfigBindings<LauncherZoneProps> b;
    b.add(props::choice("pieceType", "Piece type", "Launcher", "boulder",
                        {{"boulder", "Boulders"}, {"doubloon", "Doubloons"}},
                        "Which held scoring element this launcher fires."),
          &LauncherZoneProps::pieceType);
    b.add(props::real("fixedExitSpeedMps", "Fixed exit speed", "Launcher", 10.0, 0.0, 30.0,
                      PropertyUnit::MetersPerSecond, "Exit speed when > 0 (bypasses flywheel reference)."),
          &LauncherZoneProps::fixedExitSpeedMps);
    b.add(props::real("fireRateHz", "Fire rate", "Launcher", 3.0, 0.2, 20.0, PropertyUnit::None,
                      "Maximum pieces launched per second."),
          &LauncherZoneProps::fireRateHz);
    b.add(props::real("pitchRad", "Launch pitch", "Launcher", 0.785, -0.5, 1.5, PropertyUnit::Radians,
                      "Upward launch pitch angle when no hood mechanism is bound."),
          &LauncherZoneProps::pitchRad);
    b.add(props::text("flywheelMechanism", "Flywheel mechanism", "Launcher", "",
                      "Optional flywheel mechanism ID for speed calculation."),
          &LauncherZoneProps::flywheelMechanism);
    b.add(props::real("wheelRadiusM", "Wheel radius", "Launcher", 0.05, 0.01, 0.25, PropertyUnit::Meters,
                      "Flywheel radius for angular-to-linear speed conversion."),
          &LauncherZoneProps::wheelRadiusM);
    b.add(props::real("efficiency", "Efficiency", "Launcher", 0.85, 0.1, 1.0, PropertyUnit::None,
                      "Flywheel surface speed transfer efficiency."),
          &LauncherZoneProps::efficiency);
    b.add(props::text("hoodMechanism", "Hood mechanism", "Launcher", "",
                      "Optional hood mechanism ID whose angle sets launch pitch."),
          &LauncherZoneProps::hoodMechanism);
    b.add(props::real("minExitSpeedMps", "Minimum exit speed", "Launcher", 1.0, 0.1, 20.0,
                      PropertyUnit::MetersPerSecond, "Minimum speed required to release a piece."),
          &LauncherZoneProps::minExitSpeedMps);
    b.add(props::real("shotGhostS", "Shot ghost time", "Launcher", 0.25, 0.0, 1.0, PropertyUnit::Seconds,
                      "Temporary collision suppression with launching robot."),
          &LauncherZoneProps::shotGhostS);
    return b;
}

sdk::ConfigBindings<PlankPressZoneProps> plankPressBindings() {
    sdk::ConfigBindings<PlankPressZoneProps> b;
    b.add(props::real("pressForceN", "Press force", "Plank Press", 600.0, 50.0, 2500.0, PropertyUnit::None,
                      "Downward force (N) applied to a Plank deck end while active."),
          &PlankPressZoneProps::pressForceN);
    return b;
}

}  // namespace

std::vector<sdk::ZoneKindInfo> zoneKinds() {
    sdk::ZoneKindInfo pickup;
    pickup.kind = std::string(zone_kind::kPickup);
    pickup.displayName = "STORMY SEAS Intake";
    pickup.description = "Collects Boulders or Doubloons inside the volume while active (max 3, no mixing).";
    pickup.shape = sdk::ZoneShape::Volume;
    pickup.properties = pickupBindings().schema();
    pickup.defaultSizeM = {0.35f, 0.60f, 0.35f};
    pickup.defaultLocal = {{0.45f, 0.f, 0.18f}, sdk::Quat::identity()};
    pickup.color = "#22c55e";

    sdk::ZoneKindInfo launcher;
    launcher.kind = std::string(zone_kind::kLauncher);
    launcher.displayName = "STORMY SEAS Launcher";
    launcher.description = "Fires held Boulders toward alliance targets or Doubloons into the external Vault.";
    launcher.shape = sdk::ZoneShape::Muzzle;
    launcher.properties = launcherBindings().schema();
    launcher.defaultLocal = {{0.20f, 0.f, 0.55f}, sdk::Quat::identity()};
    launcher.color = "#f97316";

    sdk::ZoneKindInfo press;
    press.kind = std::string(zone_kind::kPlankPress);
    press.displayName = "STORMY SEAS Plank Press";
    press.description = "Pushes down a raised end of THE PLANK during ENDGAME so robots can board.";
    press.shape = sdk::ZoneShape::Volume;
    press.properties = plankPressBindings().schema();
    press.defaultSizeM = {0.30f, 0.40f, 0.30f};
    press.defaultLocal = {{0.50f, 0.f, 0.55f}, sdk::Quat::identity()};
    press.color = "#a855f7";

    return {std::move(pickup), std::move(launcher), std::move(press)};
}

PickupZoneProps parsePickupProps(const sdk::Value& props) { return pickupBindings().decode(props); }

LauncherZoneProps parseLauncherProps(const sdk::Value& props) { return launcherBindings().decode(props); }

PlankPressZoneProps parsePlankPressProps(const sdk::Value& props) { return plankPressBindings().decode(props); }

}  // namespace wpiemu::plugins::game_2027
