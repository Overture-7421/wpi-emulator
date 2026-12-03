# Serializes Windows build-tree Qt runtime deployment across executables sharing bin/<Config>/
# so parallel Ninja / MSBuild jobs cannot race inside windeployqt.exe.
if(NOT LOCK_FILE OR NOT WINDEPLOYQT OR NOT TARGET_FILE OR NOT TARGET_DIR)
    message(FATAL_ERROR "WpiEmuDeployQt.cmake: missing required parameters")
endif()

file(LOCK "${LOCK_FILE}" GUARD PROCESS)

execute_process(
    COMMAND "${WINDEPLOYQT}"
        --no-translations
        --no-compiler-runtime
        --no-opengl-sw
        --no-system-d3d-compiler
        --qmldir "${QMLDIR}"
        "${TARGET_FILE}"
    RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "windeployqt failed for ${TARGET_FILE} (exit code ${_rc})")
endif()

if(QOFFSCREEN_DLL AND EXISTS "${QOFFSCREEN_DLL}")
    file(MAKE_DIRECTORY "${TARGET_DIR}/platforms")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${QOFFSCREEN_DLL}" "${TARGET_DIR}/platforms/"
        RESULT_VARIABLE _rc)
    if(NOT _rc EQUAL 0)
        message(FATAL_ERROR "Failed to copy ${QOFFSCREEN_DLL} (exit code ${_rc})")
    endif()
endif()

if(QT_TEST_DLL AND EXISTS "${QT_TEST_DLL}")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${QT_TEST_DLL}" "${TARGET_DIR}"
        RESULT_VARIABLE _rc)
    if(NOT _rc EQUAL 0)
        message(FATAL_ERROR "Failed to copy ${QT_TEST_DLL} (exit code ${_rc})")
    endif()
endif()
