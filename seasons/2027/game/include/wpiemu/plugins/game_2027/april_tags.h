#pragma once

#include "wpiemu/sdk/vision/apriltag.h"

namespace wpiemu::plugins::game_2027 {

// 16 standard 6.5 in (0.1651 m) 36h11 AprilTags per Manual Table 5-2, in WPILib field frame (Blue wall at X = 0).
sdk::AprilTagLayout game2027AprilTagLayout();

}  // namespace wpiemu::plugins::game_2027
