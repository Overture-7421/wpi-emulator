#pragma once

#include <string>

#include "wpiemu/sdk/config/plugin_config.h"
#include "wpiemu/sdk/core/value.h"

namespace wpiemu::plugins::game_2027 {

struct GameConfig {
    // Preload per robot at match start (G301: max 3 boulders OR 3 gold doubloons, never mixed).
    std::string preloadPiece = "boulder";  // "none" | "boulder" | "gold"
    int preloadCount = 3;

    // Power-Up Flag thresholds (vaulted stolen Gold Doubloons). Defaults match Manual Table 6-2 (9/18/30).
    int flag1Threshold = 9;
    int flag2Threshold = 18;
    int flag3Threshold = 30;
    double flag1DurationS = 15.0;

    // Human players (Crow's Nests)
    bool humanPlayersEnabled = true;
    int hpReserveBoulders = 6;
    double hpFirstTossS = 2.0;
    double hpTossIntervalS = 8.0;

    // Sensor-triggered Boulder containers
    bool containersEnabled = true;
    int containerBoulders = 6;
    double containerTriggerHoldS = 0.5;
    double containerCooldownS = 2.0;

    // Boulder recycling through corner return chutes
    bool recycleScoredBoulders = true;
    double boulderReturnDelayS = 1.5;

    // THE PLANK parameters
    bool lockPlankUntilEndgame = true;
    double plankMassKg = 35.0;
    double plankDampingNms = 120.0;
    double plankBalanceToleranceDeg = 3.0;
    double plankBalanceHoldS = 2.0;

    // Objective foul assessment (G301/G403/G405/G408/G409/G410)
    bool assessObjectiveFouls = true;
};

sdk::PluginConfigSchema configSchema();
GameConfig parseConfig(const sdk::Value& data);

}  // namespace wpiemu::plugins::game_2027
