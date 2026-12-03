# Install + CPack rules for distributable builds (docs/releasing.md). Included from the root CMakeLists.txt after
# every target exists. Nothing here changes how the build tree is built or tested, except for the Windows icon /
# version resource (.rc) attached to wpiemu_app.
#
# Install layout (relative to the install prefix; the app finds the extension relative to its own location):
#   Windows   bin/wpiemu_app.exe (+ Qt DLLs)   extensions/<year>/halsim_wpiemu.dll   plugins/ qml/ (Qt, via windeployqt)
#   Linux     bin/wpiemu_app   lib/wpiemu/<year>/libhalsim_wpiemu.so   share/{applications,icons,metainfo}
#             (Qt libraries are bundled by linuxdeploy for the AppImage, see packaging/linux/build-appimage.sh)
include_guard(GLOBAL)

option(WPIEMU_DEPLOY_QT "Bundle the Qt runtime (windeployqt) when installing the app" ON)
option(WPIEMU_PACKAGE_WPILIB_RUNTIME
    "Also install the WPILib wpiHal/wpiutil libraries next to the extension (normally not needed: the robot process already loaded them)" OFF)

set(_packaging_dir "${CMAKE_CURRENT_LIST_DIR}/../packaging")
cmake_path(NORMAL_PATH _packaging_dir)
set(WPIEMU_INSTALL_WPILIB_YEAR "${WPIEMU_WPILIB_SEASON}")

# ---- layout ---------------------------------------------------------------------------------------------------------
if(WIN32)
    set(WPIEMU_INSTALL_APP_DIR "bin")
    set(WPIEMU_INSTALL_EXTENSION_DIR "extensions/${WPIEMU_INSTALL_WPILIB_YEAR}")
    set(WPIEMU_INSTALL_DOC_DIR ".")
else()
    set(WPIEMU_INSTALL_APP_DIR "bin")
    set(WPIEMU_INSTALL_EXTENSION_DIR "lib/wpiemu/${WPIEMU_INSTALL_WPILIB_YEAR}")
    set(WPIEMU_INSTALL_DOC_DIR "share/doc/wpi-emulator")
endif()

# ---- the halsim extension (always installed; a stub that fails loudly when built without WPILib) ------------------------
if(TARGET halsim_wpiemu)
    if(UNIX)
        set_target_properties(halsim_wpiemu PROPERTIES INSTALL_RPATH "$ORIGIN")
    endif()
    install(TARGETS halsim_wpiemu
        LIBRARY DESTINATION "${WPIEMU_INSTALL_EXTENSION_DIR}" COMPONENT Runtime
        RUNTIME DESTINATION "${WPIEMU_INSTALL_EXTENSION_DIR}" COMPONENT Runtime)

    if(WPIEMU_PACKAGE_WPILIB_RUNTIME AND TARGET wpiemu_wpilib_hal)
        install(FILES $<TARGET_FILE:wpiemu_wpilib_hal> $<TARGET_FILE:wpiemu_wpilib_wpiutil>
            DESTINATION "${WPIEMU_INSTALL_EXTENSION_DIR}" COMPONENT Runtime)
        foreach(_runtime IN ITEMS wpiemu_wpilib_ntcore wpiemu_wpilib_wpinet wpiemu_wpilib_datalog)
            if(TARGET ${_runtime})
                install(FILES $<TARGET_FILE:${_runtime}> DESTINATION "${WPIEMU_INSTALL_EXTENSION_DIR}" COMPONENT Runtime)
            endif()
        endforeach()
    endif()
endif()

# ---- the application -------------------------------------------------------------------------------------------------
if(TARGET wpiemu_app)
    install(TARGETS wpiemu_app
        RUNTIME DESTINATION "${WPIEMU_INSTALL_APP_DIR}" COMPONENT Runtime)

    if(WIN32)
        enable_language(RC)
        set(WPIEMU_ICON_ICO "${_packaging_dir}/icons/wpiemu.ico")
        configure_file("${_packaging_dir}/windows/wpiemu.rc.in" "${CMAKE_BINARY_DIR}/packaging/wpiemu.rc" @ONLY)
        target_sources(wpiemu_app PRIVATE "${CMAKE_BINARY_DIR}/packaging/wpiemu.rc")
    endif()

    # Qt runtime deployment. Linux is left to linuxdeploy (AppImage).
    # Qt6::Svg is otherwise only visible inside app/ and the deploy-script generator (run here) cannot see it.
    if(WPIEMU_DEPLOY_QT AND WIN32)
        find_package(Qt6 REQUIRED COMPONENTS Svg)
        # The QML files are compiled in as plain resources (no qt_add_qml_module), so the importer scan has nothing to
        # look at: point the deploy tool at the sources instead, so QtQuick / QtQuick3D (+ plugins, shaders) are bundled.
        set(_qml_scan_root "${CMAKE_SOURCE_DIR}/app")
        qt_generate_deploy_app_script(
            TARGET wpiemu_app
            OUTPUT_SCRIPT _wpiemu_qt_deploy_script
            DEPLOY_TOOL_OPTIONS --qmldir "${_qml_scan_root}"
            NO_UNSUPPORTED_PLATFORM_ERROR)
        install(SCRIPT "${_wpiemu_qt_deploy_script}" COMPONENT Runtime)
    endif()
endif()

# ---- headless match runner CLI (shipped alongside the app for automated stress-testing) ------------------------------
if(TARGET wpiemu_matchrunner)
    install(TARGETS wpiemu_matchrunner
        RUNTIME DESTINATION "${WPIEMU_INSTALL_APP_DIR}" COMPONENT Runtime)
endif()

# ---- standalone simplified multiplayer client (no robot process, JVM, or WPILib) -------------------------------------
if(TARGET wpiemu_client)
    install(TARGETS wpiemu_client
        RUNTIME DESTINATION "${WPIEMU_INSTALL_APP_DIR}" COMPONENT Runtime)
    install(TARGETS wpiemu_client
        RUNTIME DESTINATION "${WPIEMU_INSTALL_APP_DIR}" COMPONENT ClientRuntime)

    if(WIN32)
        enable_language(RC)
        set(WPIEMU_ICON_ICO "${_packaging_dir}/icons/wpiemu.ico")
        configure_file("${_packaging_dir}/windows/wpiemu_client.rc.in" "${CMAKE_BINARY_DIR}/packaging/wpiemu_client.rc" @ONLY)
        target_sources(wpiemu_client PRIVATE "${CMAKE_BINARY_DIR}/packaging/wpiemu_client.rc")
    endif()

    if(WPIEMU_DEPLOY_QT AND WIN32)
        find_package(Qt6 REQUIRED COMPONENTS Svg)
        set(_qml_scan_root "${CMAKE_SOURCE_DIR}/app")
        qt_generate_deploy_app_script(
            TARGET wpiemu_client
            OUTPUT_SCRIPT _wpiemu_client_qt_deploy_script
            DEPLOY_TOOL_OPTIONS --qmldir "${_qml_scan_root}"
            NO_UNSUPPORTED_PLATFORM_ERROR)
        install(SCRIPT "${_wpiemu_client_qt_deploy_script}" COMPONENT ClientRuntime)
    endif()
endif()

# ---- C++ runtime for the extension (loaded by the robot's JVM, which may not have loaded the VC++ runtime) -------------
if(WIN32)
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_DESTINATION "${WPIEMU_INSTALL_EXTENSION_DIR}")
    set(CMAKE_INSTALL_SYSTEM_RUNTIME_COMPONENT Runtime)
    include(InstallRequiredSystemLibraries)
    # windeployqt only copies the compiler runtime when run from a VS developer prompt; install it app-local too.
    if(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS)
        install(FILES ${CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS} DESTINATION "${WPIEMU_INSTALL_APP_DIR}" COMPONENT Runtime)
        if(TARGET wpiemu_client)
            install(FILES ${CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS} DESTINATION "${WPIEMU_INSTALL_APP_DIR}" COMPONENT ClientRuntime)
        endif()
    endif()
endif()

# ---- notices and Linux desktop integration -----------------------------------------------------------------------------
install(FILES "${_packaging_dir}/THIRD-PARTY-NOTICES.txt"
    DESTINATION "${WPIEMU_INSTALL_DOC_DIR}" COMPONENT Runtime)
if(TARGET wpiemu_client)
    install(FILES "${_packaging_dir}/THIRD-PARTY-NOTICES.txt"
        DESTINATION "${WPIEMU_INSTALL_DOC_DIR}" COMPONENT ClientRuntime)
endif()

if(UNIX AND NOT WPIEMU_EXTENSION_ONLY)
    install(FILES "${_packaging_dir}/linux/wpiemu.desktop" DESTINATION share/applications COMPONENT Runtime)
    install(FILES "${_packaging_dir}/linux/wpiemu.metainfo.xml" DESTINATION share/metainfo COMPONENT Runtime)
    install(FILES "${_packaging_dir}/icons/wpiemu.svg" DESTINATION share/icons/hicolor/scalable/apps COMPONENT Runtime)
    foreach(_s 16 32 48 64 128 256 512)
        install(FILES "${_packaging_dir}/icons/wpiemu-${_s}.png"
            DESTINATION share/icons/hicolor/${_s}x${_s}/apps RENAME wpiemu.png COMPONENT Runtime)
    endforeach()
    if(TARGET wpiemu_client)
        install(FILES "${_packaging_dir}/linux/wpiemu-client.desktop" DESTINATION share/applications COMPONENT ClientRuntime)
        install(FILES "${_packaging_dir}/icons/wpiemu.svg" DESTINATION share/icons/hicolor/scalable/apps COMPONENT ClientRuntime)
        foreach(_s 16 32 48 64 128 256 512)
            install(FILES "${_packaging_dir}/icons/wpiemu-${_s}.png"
                DESTINATION share/icons/hicolor/${_s}x${_s}/apps RENAME wpiemu.png COMPONENT ClientRuntime)
        endforeach()
    endif()
endif()

# ---- CPack -------------------------------------------------------------------------------------------------------------
set(CPACK_PACKAGE_NAME "WPI Emulator")
set(CPACK_PACKAGE_VENDOR "WPI Emulator contributors")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "${PROJECT_DESCRIPTION}")
set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
set(CPACK_PACKAGE_INSTALL_DIRECTORY "WPI Emulator")
set(CPACK_PACKAGE_CHECKSUM SHA256)

if(EXISTS "${CMAKE_SOURCE_DIR}/LICENSE")
    set(CPACK_RESOURCE_FILE_LICENSE "${CMAKE_SOURCE_DIR}/LICENSE")
endif()

if(WIN32)
    set(_pkg_os "windows")
else()
    set(_pkg_os "linux")
endif()
set(_pkg_arch "${CMAKE_SYSTEM_PROCESSOR}")
string(REPLACE ";" "-" _pkg_arch "${_pkg_arch}")
string(TOLOWER "${_pkg_arch}" _pkg_arch)
string(REPLACE "amd64" "x64" _pkg_arch "${_pkg_arch}")
string(REPLACE "x86_64" "x64" _pkg_arch "${_pkg_arch}")
set(CPACK_PACKAGE_FILE_NAME "wpi-emulator-${PROJECT_VERSION}-${_pkg_os}-${_pkg_arch}")

if(WIN32)
    find_program(WPIEMU_MAKENSIS makensis
        HINTS "C:/Program Files (x86)/NSIS" "C:/Program Files/NSIS" "$ENV{ProgramFiles}/NSIS")
    if(WPIEMU_MAKENSIS)
        set(CPACK_GENERATOR "NSIS;ZIP")
    else()
        set(CPACK_GENERATOR "ZIP")
        message(STATUS "wpiemu: NSIS (makensis) not found; cpack will only produce the portable ZIP")
    endif()
    # NSIS: per-machine 64-bit install, Start-menu + desktop shortcut, replaces an older install in place.
    set(CPACK_NSIS_INSTALL_ROOT "$PROGRAMFILES64")
    set(CPACK_NSIS_PACKAGE_NAME "WPI Emulator")
    set(CPACK_NSIS_DISPLAY_NAME "WPI Emulator ${PROJECT_VERSION}")
    set(CPACK_NSIS_MUI_ICON "${_packaging_dir}/icons/wpiemu.ico")
    set(CPACK_NSIS_MUI_UNIICON "${_packaging_dir}/icons/wpiemu.ico")
    set(CPACK_NSIS_INSTALLED_ICON_NAME "bin\\\\wpiemu_app.exe")
    set(CPACK_NSIS_ENABLE_UNINSTALL_BEFORE_INSTALL ON)
    set(CPACK_NSIS_MODIFY_PATH OFF)
    set(CPACK_NSIS_MANIFEST_DPI_AWARE ON)
    set(CPACK_NSIS_IGNORE_LICENSE_PAGE ON)
    # An update downloaded by the app ends on this page: offer to start the new version (docs/releasing.md).
    set(CPACK_NSIS_MUI_FINISHPAGE_RUN "wpiemu_app.exe")
    if(CPACK_RESOURCE_FILE_LICENSE)
        set(CPACK_NSIS_IGNORE_LICENSE_PAGE OFF)
    endif()
    set(CPACK_PACKAGE_EXECUTABLES "wpiemu_app" "WPI Emulator")
    set(CPACK_CREATE_DESKTOP_LINKS "wpiemu_app")
else()
    set(CPACK_GENERATOR "TGZ")
    set(CPACK_STRIP_FILES ON)
endif()

set(CPACK_INSTALL_CMAKE_PROJECTS "${CMAKE_BINARY_DIR};${PROJECT_NAME};Runtime;/")
include(CPack)

if(TARGET wpiemu_client)
    configure_file("${_packaging_dir}/windows/CPackClientConfig.cmake.in"
        "${CMAKE_BINARY_DIR}/CPackClientConfig.cmake" @ONLY)
endif()
