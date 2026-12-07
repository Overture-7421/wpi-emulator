#include "wpiemu/plugins/game_2027/game_sounds.h"

namespace wpiemu::plugins::game_2027 {

std::vector<sdk::SoundCueInfo> soundCueInfos() {
    return {
        {std::string(sound::kFlagRaised), "Power-Up Flag raised", "An alliance raised a Power-Up Flag", "flag_raised"},
        {std::string(sound::kPlankBalanced), "Plank balanced", "Coopertition balance achieved on THE PLANK",
         "plank_balanced"},
        {std::string(sound::kDiamondUnlocked), "Diamond unlocked", "Diamond Doubloons unlocked", "diamond_unlocked"},
        {std::string(sound::kFoul), "Foul assessed", "An objective rule foul was assessed", "foul"},
    };
}

}  // namespace wpiemu::plugins::game_2027
