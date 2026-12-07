#include "wpiemu/plugins/game_2027/config.h"

#include "wpiemu/sdk/config/config_bindings.h"
#include "wpiemu/sdk/config/property_builders.h"

namespace wpiemu::plugins::game_2027 {
namespace {

using sdk::PropertyUnit;
namespace props = sdk::props;

constexpr const char* kGroupPreload = "Preload";
constexpr const char* kGroupFlags = "Power-Up Flags";
constexpr const char* kGroupHp = "Human Players";
constexpr const char* kGroupContainers = "Boulder Containers";
constexpr const char* kGroupPlank = "THE PLANK";
constexpr const char* kGroupRules = "Match Rules";

sdk::ConfigBindings<GameConfig> bindings() {
    sdk::ConfigBindings<GameConfig> b;
    b.add(props::choice("preloadPiece", "Preload piece", kGroupPreload, "boulder",
                        {{"none", "None"}, {"boulder", "Boulders"}, {"gold", "Gold Doubloons"}},
                        "Scoring element preloaded at match start (G301: never mixed)."),
          &GameConfig::preloadPiece);
    b.add(props::integer("preloadCount", "Preload count", kGroupPreload, 3, 0, 3,
                         "Number of preloaded pieces per robot (G301: max 3)."),
          &GameConfig::preloadCount);

    b.add(props::integer("flag1Threshold", "Flag 1 threshold", kGroupFlags, 9, 1, 64,
                         "Stolen vaulted Gold Doubloons for Flag 1 (+1 pt/Boulder for 15 s)."),
          &GameConfig::flag1Threshold);
    b.add(props::integer("flag2Threshold", "Flag 2 threshold", kGroupFlags, 18, 1, 64,
                         "Stolen vaulted Gold Doubloons for Flag 2 (+1 perm pt/Boulder + 1 RP)."),
          &GameConfig::flag2Threshold);
    b.add(props::integer("flag3Threshold", "Flag 3 threshold", kGroupFlags, 30, 1, 64,
                         "Stolen vaulted Gold Doubloons for Flag 3 (+1 perm pt/Boulder + 1 RP)."),
          &GameConfig::flag3Threshold);
    b.add(props::real("flag1DurationS", "Flag 1 boost duration", kGroupFlags, 15.0, 1.0, 120.0, PropertyUnit::Seconds,
                      "Duration of the Flag 1 Boulder bonus."),
          &GameConfig::flag1DurationS);

    b.add(props::flag("humanPlayersEnabled", "Scripted human players", kGroupHp, true,
                      "Human players in Crow's Nests toss reserve Boulders during AUTO/TELEOP (stopped at ENDGAME)."),
          &GameConfig::humanPlayersEnabled);
    b.add(props::integer("hpReserveBoulders", "Reserve Boulders per nest", kGroupHp, 6, 0, 24,
                         "Reserve Boulders available to each Crow's Nest."),
          &GameConfig::hpReserveBoulders);
    b.add(props::real("hpFirstTossS", "First toss time", kGroupHp, 2.0, 0.5, 60.0, PropertyUnit::Seconds,
                      "Match time before first Human Player toss."),
          &GameConfig::hpFirstTossS);
    b.add(props::real("hpTossIntervalS", "Toss interval", kGroupHp, 8.0, 1.0, 60.0, PropertyUnit::Seconds,
                      "Seconds between Human Player Boulder tosses."),
          &GameConfig::hpTossIntervalS);

    b.add(props::flag("containersEnabled", "Boulder containers", kGroupContainers, true,
                      "Enable sensor-triggered external Boulder containers."),
          &GameConfig::containersEnabled);
    b.add(props::integer("containerBoulders", "Boulders per container", kGroupContainers, 6, 0, 24,
                         "Boulders staged in each external container."),
          &GameConfig::containerBoulders);
    b.add(props::real("containerTriggerHoldS", "Trigger hold time", kGroupContainers, 0.5, 0.05, 5.0,
                      PropertyUnit::Seconds, "Overlap duration required to release one Boulder."),
          &GameConfig::containerTriggerHoldS);
    b.add(props::real("containerCooldownS", "Release cooldown", kGroupContainers, 2.0, 0.2, 30.0,
                      PropertyUnit::Seconds, "Cooldown between container releases."),
          &GameConfig::containerCooldownS);

    b.add(props::flag("recycleScoredBoulders", "Recycle scored Boulders", kGroupRules, true,
                      "Scored Boulders return to the field via Corner Return Chutes."),
          &GameConfig::recycleScoredBoulders);
    b.add(props::real("boulderReturnDelayS", "Return chute delay", kGroupRules, 1.5, 0.1, 10.0, PropertyUnit::Seconds,
                      "Seconds before a scored Boulder exits the Corner Return Chute."),
          &GameConfig::boulderReturnDelayS);

    b.add(props::flag("lockPlankUntilEndgame", "Lock Plank until ENDGAME", kGroupPlank, true,
                      "Hold THE PLANK level before ENDGAME and after match end."),
          &GameConfig::lockPlankUntilEndgame);
    b.add(props::real("plankMassKg", "Plank deck mass", kGroupPlank, 35.0, 5.0, 200.0, PropertyUnit::Kilograms,
                      "Mass of the tilting Plank deck."),
          &GameConfig::plankMassKg);
    b.add(props::real("plankDampingNms", "Plank damping", kGroupPlank, 120.0, 5.0, 2000.0, PropertyUnit::None,
                      "Viscous rotational damping (N*m*s/rad) on THE PLANK."),
          &GameConfig::plankDampingNms);
    b.add(props::real("plankBalanceToleranceDeg", "Balance tolerance", kGroupPlank, 3.0, 0.5, 10.0, PropertyUnit::None,
                      "Maximum tilt angle (deg) from level counted as balanced."),
          &GameConfig::plankBalanceToleranceDeg);
    b.add(props::real("plankBalanceHoldS", "Balance hold time", kGroupPlank, 2.0, 0.2, 10.0, PropertyUnit::Seconds,
                      "Seconds THE PLANK must remain level with 1 Red + 1 Blue robot aboard."),
          &GameConfig::plankBalanceHoldS);

    b.add(props::flag("assessObjectiveFouls", "Assess objective fouls", kGroupRules, true,
                      "Automatically assess G301/G403/G405/G408/G409/G410 foul points."),
          &GameConfig::assessObjectiveFouls);
    return b;
}

}  // namespace

sdk::PluginConfigSchema configSchema() {
    sdk::PluginConfigSchema s;
    s.schemaVersion = 1;
    s.properties = bindings().schema();
    return s;
}

GameConfig parseConfig(const sdk::Value& data) { return bindings().decode(data); }

}  // namespace wpiemu::plugins::game_2027
