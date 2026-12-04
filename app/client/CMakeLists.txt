# Standalone simplified multiplayer desktop client (wpiemu_client).
# Links SDK, core (for local predictive replica), net, match runtime, runview, ui, and builtin plugins.
# Contains NO robot launcher, NO IPC, NO JVM, and NO WPILib dependency.

set(CMAKE_AUTOUIC OFF)

qt_add_library(wpiemu_app_client STATIC
    remote_runtime_host.cpp
    input_map_dialog.cpp
    client_window.cpp)
target_include_directories(wpiemu_app_client PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(wpiemu_app_client PUBLIC
    wpiemu_app_match_ui
    wpiemu_match_runtime
    wpiemu_app_runview
    wpiemu_app_ui
    wpiemu_core
    wpiemu_net
    wpiemu_sdk
    Qt6::Core Qt6::Gui Qt6::Widgets Qt6::Quick Qt6::Quick3D Qt6::QuickWidgets
    PRIVATE wpiemu_plugins_builtin)
wpiemu_target_defaults(wpiemu_app_client)
set_target_properties(wpiemu_app_client PROPERTIES AUTOMOC ON)

qt_add_executable(wpiemu_client main.cpp)
target_link_libraries(wpiemu_client PRIVATE
    wpiemu_app_client
    wpiemu_plugins_builtin)
if(WIN32)
    target_link_libraries(wpiemu_client PRIVATE winmm)
endif()
target_compile_definitions(wpiemu_client PRIVATE WPIEMU_APP_VERSION="${PROJECT_VERSION}")
wpiemu_target_defaults(wpiemu_client)
set_target_properties(wpiemu_client PROPERTIES WIN32_EXECUTABLE OFF)
wpiemu_qt_deploy_runtime(wpiemu_client)
