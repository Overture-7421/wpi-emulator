# Qt-free multiplayer host & client runtime (no IPC, no launcher, no Qt, no season knowledge).
find_package(Threads REQUIRED)
add_library(wpiemu_match_runtime STATIC
    client_snapshot_compositor.cpp
    multiplayer_host.cpp
    multiplayer_client.cpp)
target_include_directories(wpiemu_match_runtime PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(wpiemu_match_runtime PUBLIC wpiemu_core wpiemu_net wpiemu_sdk Threads::Threads)
wpiemu_target_defaults(wpiemu_match_runtime)

# Qt-free orchestration of one robot run (config -> session -> IPC -> launcher). Linked by the Qt shell
# (RealRuntimeHost) and by the opt-in end-to-end test; contains no widgets and no season knowledge.
add_library(wpiemu_app_host STATIC
    robot_process_host.cpp
    robot_session.cpp
    multiplayer_robot_bridge.cpp)
target_include_directories(wpiemu_app_host PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(wpiemu_app_host PUBLIC wpiemu_match_runtime wpiemu_core wpiemu_ipc wpiemu_net wpiemu_sdk Threads::Threads)
wpiemu_target_defaults(wpiemu_app_host)

# Reusable headless match-runner modules (scenario parsing, drivers, telemetry) for unit tests.
add_library(wpiemu_match_runner_lib STATIC
    match_runner_disturbances.cpp
    match_runner_driver.cpp
    match_runner_scenario.cpp
    match_runner_telemetry.cpp)
target_include_directories(wpiemu_match_runner_lib PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(wpiemu_match_runner_lib PUBLIC wpiemu_app_host)
wpiemu_target_defaults(wpiemu_match_runner_lib)

# Headless CLI match / driveability stress-test runner (Qt-free).
add_executable(wpiemu_matchrunner match_runner.cpp)
target_link_libraries(wpiemu_matchrunner PRIVATE wpiemu_match_runner_lib wpiemu_plugins_builtin wpiemu_seasons_builtin)
if(WIN32)
    target_link_libraries(wpiemu_matchrunner PRIVATE winmm)
endif()
wpiemu_target_defaults(wpiemu_matchrunner)
target_compile_definitions(wpiemu_matchrunner PRIVATE
    "WPIEMU_VERSION=\"${PROJECT_VERSION}\""
    "WPIEMU_RUNNER_BIN_DIR=\"$<TARGET_FILE_DIR:wpiemu_matchrunner>\""
    "WPIEMU_RUNNER_BUILD_EXTENSION_YEAR=${WPIEMU_WPILIB_SEASON}")
if(TARGET halsim_wpiemu)
    add_dependencies(wpiemu_matchrunner halsim_wpiemu)
    target_compile_definitions(wpiemu_matchrunner PRIVATE
        "WPIEMU_RUNNER_BUILD_EXTENSION_PATH=\"$<TARGET_FILE:halsim_wpiemu>\"")
else()
    target_compile_definitions(wpiemu_matchrunner PRIVATE "WPIEMU_RUNNER_BUILD_EXTENSION_PATH=\"\"")
endif()

if(WPIEMU_BUILD_TESTS)
    add_executable(wpiemu_match_runner_tests
        tests/test_match_runner_scenario.cpp
        tests/test_match_runner_units.cpp)
    target_link_libraries(wpiemu_match_runner_tests PRIVATE wpiemu_match_runner_lib)
    wpiemu_doctest_target(wpiemu_match_runner_tests)
    add_test(NAME host.match_runner COMMAND wpiemu_match_runner_tests)

    # Opt-in end-to-end tests with samples/swerve_robot and samples/vision_robot (label e2e).
    add_executable(wpiemu_e2e_tests
        tests/e2e_test.cpp
        tests/e2e_vision_test.cpp)
    target_link_libraries(wpiemu_e2e_tests PRIVATE wpiemu_app_host wpiemu_plugins_builtin wpiemu_seasons_builtin)
    target_compile_definitions(wpiemu_e2e_tests PRIVATE
        "WPIEMU_E2E_DEFAULT_PROJECT=\"${CMAKE_SOURCE_DIR}/samples/swerve_robot/java\""
        "WPIEMU_E2E_VISION_DEFAULT_PROJECT=\"${CMAKE_SOURCE_DIR}/samples/vision_robot/java\"")
    if(TARGET halsim_wpiemu)
        add_dependencies(wpiemu_e2e_tests halsim_wpiemu)
        target_compile_definitions(wpiemu_e2e_tests PRIVATE "WPIEMU_E2E_EXTENSION=\"$<TARGET_FILE:halsim_wpiemu>\"")
    endif()
    wpiemu_doctest_target(wpiemu_e2e_tests)
    add_test(NAME e2e.swerve_sample COMMAND wpiemu_e2e_tests "--test-case=e2e: swerve sample*")
    set_tests_properties(e2e.swerve_sample PROPERTIES LABELS e2e SKIP_RETURN_CODE 77 TIMEOUT 1500)
    add_test(NAME e2e.vision_sample COMMAND wpiemu_e2e_tests "--test-case=e2e: vision sample*")
    set_tests_properties(e2e.vision_sample PROPERTIES LABELS e2e SKIP_RETURN_CODE 77 TIMEOUT 1500)
    # Season probes: every season pack that declares `probes` (a samples folder) gets e2e.season_<year>, e2e.vision_<year>
    # and e2e.vendor_<year>. The tests read their season from the environment (tests/season_probe.h).
    set(_wpiemu_probe_seasons "")
    wpiemu_season_years(_wpiemu_all_seasons)
    foreach(_year IN LISTS _wpiemu_all_seasons)
        file(READ "${CMAKE_SOURCE_DIR}/seasons/${_year}/season.json" _manifest)
        string(JSON _probes_type ERROR_VARIABLE _probes_error TYPE "${_manifest}" probes)
        if(NOT _probes_error AND _probes_type STREQUAL "STRING")
            list(APPEND _wpiemu_probe_seasons "${_year}")
        endif()
    endforeach()
    if(_wpiemu_probe_seasons)
        add_executable(wpiemu_season_e2e_tests tests/e2e_season_test.cpp tests/e2e_vision_season_test.cpp)
        add_dependencies(wpiemu_season_e2e_tests halsim_wpiemu)
        target_link_libraries(wpiemu_season_e2e_tests PRIVATE wpiemu_app_host wpiemu_plugins_builtin wpiemu_seasons_builtin)
        wpiemu_doctest_target(wpiemu_season_e2e_tests)
        add_executable(wpiemu_season_vendor_e2e_tests tests/e2e_vendor_season_test.cpp)
        add_dependencies(wpiemu_season_vendor_e2e_tests halsim_wpiemu)
        target_link_libraries(wpiemu_season_vendor_e2e_tests PRIVATE wpiemu_app_host wpiemu_plugins_builtin wpiemu_seasons_builtin)
        wpiemu_doctest_target(wpiemu_season_vendor_e2e_tests)
        foreach(_year IN LISTS _wpiemu_probe_seasons)
            wpiemu_season_value(_probes "${_year}" probes)
            wpiemu_season_value(_version "${_year}" wpilib version)
            # The build tree's own extension only serves the primary season; other seasons come from the composed install.
            if(_year STREQUAL WPIEMU_WPILIB_SEASON)
                set(_extension "$<TARGET_FILE:halsim_wpiemu>")
            else()
                set(_extension "")
            endif()
            set(_env "WPIEMU_SEASON_YEAR=${_year}" "WPIEMU_SEASON_VERSION=${_version}"
                "WPIEMU_SEASON_SAMPLES=${CMAKE_SOURCE_DIR}/${_probes}" "WPIEMU_SEASON_EXTENSION=${_extension}")
            add_test(NAME e2e.season_${_year} COMMAND wpiemu_season_e2e_tests "--test-case=e2e: season probe*")
            add_test(NAME e2e.vision_${_year} COMMAND wpiemu_season_e2e_tests "--test-case=e2e: season vision*")
            add_test(NAME e2e.vendor_${_year} COMMAND wpiemu_season_vendor_e2e_tests)
            foreach(_probe IN ITEMS season vision vendor)
                if(_probe STREQUAL "vendor")
                    set(_binary "$<TARGET_FILE_DIR:wpiemu_season_vendor_e2e_tests>")
                else()
                    set(_binary "$<TARGET_FILE_DIR:wpiemu_season_e2e_tests>")
                endif()
                set_tests_properties(e2e.${_probe}_${_year} PROPERTIES LABELS e2e SKIP_RETURN_CODE 77 TIMEOUT 1500
                    ENVIRONMENT "${_env};WPIEMU_SEASON_BINARY_DIR=${_binary}")
            endforeach()
        endforeach()
    endif()
endif()