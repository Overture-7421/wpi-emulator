#pragma once

#include <string_view>
#include <vector>

#include "wpiemu/sdk/game/sound_cue.h"

namespace wpiemu::plugins::game_2027 {

namespace sound {
inline constexpr std::string_view kFlagRaised = "game_2027.flag_raised";
inline constexpr std::string_view kPlankBalanced = "game_2027.plank_balanced";
inline constexpr std::string_view kDiamondUnlocked = "game_2027.diamond_unlocked";
inline constexpr std::string_view kFoul = "game_2027.foul";
}  // namespace sound

std::vector<sdk::SoundCueInfo> soundCueInfos();

}  // namespace wpiemu::plugins::game_2027
