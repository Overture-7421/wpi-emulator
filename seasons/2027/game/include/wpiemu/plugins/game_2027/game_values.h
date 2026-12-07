#pragma once

#include <string_view>
#include <vector>

#include "wpiemu/sdk/game/game_value.h"

namespace wpiemu::plugins::game_2027 {

namespace gv {
inline constexpr std::string_view kBoulderCount = "game_2027.inventory.boulders";
inline constexpr std::string_view kDoubloonCount = "game_2027.inventory.doubloons";
inline constexpr std::string_view kPieceCount = "game_2027.inventory.total";
inline constexpr std::string_view kBlueScore = "game_2027.score.blue";
inline constexpr std::string_view kRedScore = "game_2027.score.red";
inline constexpr std::string_view kBlueFlags = "game_2027.flags.blue";
inline constexpr std::string_view kRedFlags = "game_2027.flags.red";
inline constexpr std::string_view kPlankAngleDeg = "game_2027.plank.angle_deg";
inline constexpr std::string_view kPlankBalanced = "game_2027.plank.balanced";
inline constexpr std::string_view kDiamondsUnlocked = "game_2027.diamonds.unlocked";
}  // namespace gv

std::vector<sdk::GameValueInfo> gameValueInfos();

}  // namespace wpiemu::plugins::game_2027
