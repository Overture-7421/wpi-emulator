add_library(wpiemu_plugin_game_2027 STATIC
    src/plugin_info.cpp
    src/config.cpp
    src/april_tags.cpp
    src/field_layout.cpp
    src/match_clock.cpp
    src/game_sounds.cpp
    src/game_values.cpp
    src/game_ui.cpp
    src/zones.cpp
    src/game_state.cpp
    src/game_module.cpp)
add_library(wpiemu::plugin_game_2027 ALIAS wpiemu_plugin_game_2027)
target_include_directories(wpiemu_plugin_game_2027 PUBLIC include)
target_link_libraries(wpiemu_plugin_game_2027 PUBLIC wpiemu_sdk)
wpiemu_target_defaults(wpiemu_plugin_game_2027)
