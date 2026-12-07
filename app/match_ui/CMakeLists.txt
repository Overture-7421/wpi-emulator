# Shared Qt multiplayer IRuntimeHost adapter and HostScene builder used by both wpiemu_app
# (app/common) and standalone wpiemu_client (app/client). Links no IPC, launcher, or WPILib.

set(CMAKE_AUTOUIC OFF)

qt_add_library(wpiemu_app_match_ui STATIC
    match_runtime_adapter.cpp
    match_view_projection.cpp)
target_include_directories(wpiemu_app_match_ui PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(wpiemu_app_match_ui PUBLIC
    wpiemu_match_runtime
    wpiemu_app_ui
    wpiemu_core
    wpiemu_net
    wpiemu_sdk
    Qt6::Core)
wpiemu_target_defaults(wpiemu_app_match_ui)
set_target_properties(wpiemu_app_match_ui PROPERTIES AUTOMOC ON)
