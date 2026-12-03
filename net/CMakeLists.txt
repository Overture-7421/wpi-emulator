# Qt-free multiplayer networking module: UDP sockets, reliable/unreliable channels,
# end-to-end encryption (Monocypher), relay & direct links, state replication, and clock sync.
# Depends ONLY on wpiemu_sdk (and privately on wpiemu_third_party_monocypher + OS socket/CSPRNG libs).

file(GLOB WPIEMU_NET_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

add_library(wpiemu_net STATIC ${WPIEMU_NET_SOURCES})
add_library(wpiemu::net ALIAS wpiemu_net)
target_include_directories(wpiemu_net PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(wpiemu_net
    PUBLIC wpiemu_sdk
    PRIVATE wpiemu_third_party_monocypher)
if(WIN32)
    target_link_libraries(wpiemu_net PRIVATE ws2_32 bcrypt)
endif()
wpiemu_target_defaults(wpiemu_net)

if(WPIEMU_BUILD_TESTS)
    file(GLOB WPIEMU_NET_TEST_SOURCES CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.cpp")
    if(WPIEMU_NET_TEST_SOURCES)
        add_executable(wpiemu_net_tests
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/main.cpp"
            ${WPIEMU_NET_TEST_SOURCES})
        target_link_libraries(wpiemu_net_tests PRIVATE wpiemu_net doctest::doctest)
        target_compile_definitions(wpiemu_net_tests PRIVATE
            WPIEMU_REPO_ROOT="${PROJECT_SOURCE_DIR}")
        wpiemu_target_defaults(wpiemu_net_tests)
        add_test(NAME net.unit_tests COMMAND wpiemu_net_tests)
    endif()
endif()
