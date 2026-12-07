#pragma once

#include <string_view>
#include <vector>

#include "wpiemu/sdk/game/ui_descriptors.h"

namespace wpiemu::plugins::game_2027 {

namespace hud {
inline constexpr std::string_view kPhase = "game_2027.match.phase";
inline constexpr std::string_view kTimeRemaining = "game_2027.match.time_s";
inline constexpr std::string_view kBlueScore = "game_2027.score.blue";
inline constexpr std::string_view kRedScore = "game_2027.score.red";
inline constexpr std::string_view kBlueRp = "game_2027.rp.blue";
inline constexpr std::string_view kRedRp = "game_2027.rp.red";
inline constexpr std::string_view kBlueFlags = "game_2027.flags.blue";
inline constexpr std::string_view kRedFlags = "game_2027.flags.red";
inline constexpr std::string_view kBlueVaulted = "game_2027.vault.blue_gold";
inline constexpr std::string_view kRedVaulted = "game_2027.vault.red_gold";
inline constexpr std::string_view kPlankAngleDeg = "game_2027.plank.angle_deg";
inline constexpr std::string_view kPlankStatus = "game_2027.plank.status";
inline constexpr std::string_view kDiamondsStatus = "game_2027.diamonds.status";
inline constexpr std::string_view kHeldBoulders = "game_2027.robot.boulders";
inline constexpr std::string_view kHeldDoubloons = "game_2027.robot.doubloons";
inline constexpr std::string_view kFoulsBlue = "game_2027.fouls.blue";
inline constexpr std::string_view kFoulsRed = "game_2027.fouls.red";
inline constexpr std::string_view kChecklist = "game_2027.verify.checklist";
}  // namespace hud

std::vector<sdk::HudWidgetDescriptor> hudWidgets();

}  // namespace wpiemu::plugins::game_2027
