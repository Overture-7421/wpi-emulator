#include "wpiemu/plugins/game_2027/game_values.h"

namespace wpiemu::plugins::game_2027 {

std::vector<sdk::GameValueInfo> gameValueInfos() {
    using sdk::PropertyUnit;
    return {
        {std::string(gv::kBoulderCount), "Held Boulders", "Number of Boulders held by the robot (0-3)",
         PropertyUnit::Count},
        {std::string(gv::kDoubloonCount), "Held Doubloons", "Number of Doubloons held by the robot (0-3)",
         PropertyUnit::Count},
        {std::string(gv::kPieceCount), "Held Pieces", "Total scoring elements held by the robot (0-3)",
         PropertyUnit::Count},
        {std::string(gv::kBlueScore), "Blue Score", "Current Blue alliance score", PropertyUnit::Count},
        {std::string(gv::kRedScore), "Red Score", "Current Red alliance score", PropertyUnit::Count},
        {std::string(gv::kBlueFlags), "Blue Flags", "Number of Power-Up Flags raised by Blue (0-3)",
         PropertyUnit::Count},
        {std::string(gv::kRedFlags), "Red Flags", "Number of Power-Up Flags raised by Red (0-3)",
         PropertyUnit::Count},
        {std::string(gv::kPlankAngleDeg), "Plank Angle", "Current tilt angle of THE PLANK (deg)", PropertyUnit::None},
        {std::string(gv::kPlankBalanced), "Plank Balanced",
         "1 when Coopertition balance has been achieved, else 0", PropertyUnit::None},
        {std::string(gv::kDiamondsUnlocked), "Diamonds Unlocked",
         "1 when Diamond Doubloons are unlocked, else 0", PropertyUnit::None},
    };
}

}  // namespace wpiemu::plugins::game_2027
