#pragma once

#include "wpiemu/sdk/core/result.h"

namespace wpiemu::sdk {
class GamePluginRegistry;
}

namespace wpiemu::plugins::game_2027 {

sdk::Status registerPlugin(sdk::GamePluginRegistry& registry);

}  // namespace wpiemu::plugins::game_2027
