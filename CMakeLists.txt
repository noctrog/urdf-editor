cmake_minimum_required(VERSION 3.22)

project(urdf-editor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)
FetchContent_Declare(
  raylib
  GIT_REPOSITORY https://github.com/raysan5/raylib.git
  GIT_TAG 5.5
)
FetchContent_Declare(
  loguru
  GIT_REPOSITORY https://github.com/emilk/loguru.git
  GIT_TAG 4adaa185883e3c04da25913579c451d3c32cfac1
)
FetchContent_Declare(
  imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.90
)
FetchContent_Declare(
  nfd
  GIT_REPOSITORY https://github.com/btzy/nativefiledialog-extended.git
  GIT_TAG v1.2.1
)
FetchContent_Declare(
  fmt
  GIT_REPOSITORY https://github.com/fmtlib/fmt.git
  GIT_TAG 11.1.3
)
set(ASSIMP_BUILD_ASSIMP_TOOLS OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(ASSIMP_INSTALL OFF CACHE BOOL "" FORCE)
set(ASSIMP_NO_EXPORT ON CACHE BOOL "" FORCE)
set(ASSIMP_WARNINGS_AS_ERRORS OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_ALL_IMPORTERS_BY_DEFAULT OFF CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_COLLADA_IMPORTER ON CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_STL_IMPORTER ON CACHE BOOL "" FORCE)
set(ASSIMP_BUILD_OBJ_IMPORTER ON CACHE BOOL "" FORCE)
# Assimp 5.4.3 can detect system minizip but still include <unzip.h>,
# while some distros install it as <minizip/unzip.h>.
set(ASSIMP_BUILD_MINIZIP ON CACHE BOOL "" FORCE)
set(UNZIP_FOUND OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  assimp
  GIT_REPOSITORY https://github.com/assimp/assimp.git
  GIT_TAG v5.4.3
)
set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
set(JSON_Install OFF CACHE BOOL "" FORCE)
set(NLOHMANN_JSON_FETCH_ARGS
  URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
  URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d
)
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.24")
  list(APPEND NLOHMANN_JSON_FETCH_ARGS DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
endif()
FetchContent_Declare(nlohmann_json ${NLOHMANN_JSON_FETCH_ARGS})
set(LOGURU_WITH_STREAMS TRUE)
FetchContent_MakeAvailable(raylib imgui loguru nfd fmt assimp nlohmann_json)

# Mark third-party dependency headers as SYSTEM so -Wextra/-Wshadow stay strict on first-party code.
foreach(dep_target IN ITEMS raylib loguru fmt assimp nfd nlohmann_json)
    if(TARGET ${dep_target})
        get_target_property(dep_inc ${dep_target} INTERFACE_INCLUDE_DIRECTORIES)
        if(dep_inc)
            set_target_properties(${dep_target} PROPERTIES
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${dep_inc}"
            )
        endif()
    endif()
endforeach()

add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/misc/cpp/imgui_stdlib.cpp
)

target_include_directories(imgui SYSTEM PUBLIC
    ${imgui_SOURCE_DIR}
    ${raylib_SOURCE_DIR}/src/external/glfw/include
)

target_compile_definitions(imgui PUBLIC IMGUI_DEFINE_MATH_OPERATORS)

set(SHADER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/resources/shaders")
set(SHADER_FILES
    "${SHADER_DIR}/lighting.vs"
    "${SHADER_DIR}/lighting.fs"
    "${SHADER_DIR}/outline.vs"
    "${SHADER_DIR}/outline.fs"
)

# Regenerate the embedded header whenever a source shader changes.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${SHADER_FILES})
file(READ "${SHADER_DIR}/lighting.vs" LIGHTING_VERTEX_SHADER_SOURCE)
file(READ "${SHADER_DIR}/lighting.fs" LIGHTING_FRAGMENT_SHADER_SOURCE)
file(READ "${SHADER_DIR}/outline.vs" OUTLINE_VERTEX_SHADER_SOURCE)
file(READ "${SHADER_DIR}/outline.fs" OUTLINE_FRAGMENT_SHADER_SOURCE)
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/embedded_shaders.h.in"
    "${CMAKE_CURRENT_BINARY_DIR}/generated/embedded_shaders.h"
    @ONLY
)

set(AGENT_SKILL_FILE "${CMAKE_CURRENT_SOURCE_DIR}/resources/SKILL.md")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${AGENT_SKILL_FILE}")
file(READ "${AGENT_SKILL_FILE}" AGENT_SKILL_MARKDOWN)
configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/embedded_skill.h.in"
    "${CMAKE_CURRENT_BINARY_DIR}/generated/embedded_skill.h"
    @ONLY
)

option(URDF_EDITOR_WERROR "Treat first-party compiler warnings as errors" OFF)
option(URDF_EDITOR_COVERAGE "Enable gcov coverage instrumentation for urdf_core tests" OFF)

set(FIRST_PARTY_WARNING_FLAGS)
if(MSVC)
    set(FIRST_PARTY_WARNING_FLAGS /W4 /permissive- /external:W0)
    if(URDF_EDITOR_WERROR)
        list(APPEND FIRST_PARTY_WARNING_FLAGS /WX)
    endif()
else()
    set(FIRST_PARTY_WARNING_FLAGS
        -Wall -Wextra -Wshadow -Wfloat-conversion -Wnon-virtual-dtor -Woverloaded-virtual -pedantic
    )
    if(URDF_EDITOR_WERROR)
        list(APPEND FIRST_PARTY_WARNING_FLAGS -Werror)
    endif()
endif()

# Vendored third-party wrappers (compiled separately from first-party warning flags).
add_library(raygizmo STATIC third_party/src/raygizmo.cc)
target_include_directories(raygizmo SYSTEM PUBLIC third_party/include)
target_link_libraries(raygizmo PUBLIC raylib)

add_library(rlimgui STATIC third_party/src/rlImGui.cc)
target_include_directories(rlimgui SYSTEM PUBLIC third_party/include)
target_link_libraries(rlimgui PUBLIC raylib imgui)

# Reuse Assimp's bundled header-only pugixml to avoid ODR and MSVC LNK2005
# conflicts between Assimp's ColladaParser and a separate static pugixml build.
add_library(pugixml_headers INTERFACE)
target_include_directories(pugixml_headers SYSTEM INTERFACE
    ${assimp_SOURCE_DIR}/contrib/pugixml/src
)

# Core URDF data model, I/O, mesh import, validation, and undo/redo commands.
add_library(urdf_core STATIC
    src/agent_ipc.cc
    src/agent_protocol.cc
    src/cli.cc
    src/command.cc
    src/import_mesh.cc
    src/robot.cc
    src/robot_analysis.cc
    src/robot_ops.cc
    src/robot_ops_api.cc
    src/robot_validation.cc
    src/scene_renderer.cc
    src/urdf_export.cc
    src/urdf_parse.cc
    src/xacro.cc
)
target_include_directories(urdf_core
    PUBLIC include
    PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generated
)
target_include_directories(urdf_core SYSTEM PRIVATE
    ${raylib_SOURCE_DIR}/src/external
)
target_link_libraries(urdf_core
    PUBLIC raylib raygizmo loguru fmt
    PRIVATE pugixml_headers assimp nlohmann_json::nlohmann_json
)
target_compile_options(urdf_core PRIVATE ${FIRST_PARTY_WARNING_FLAGS})
if(MSVC)
    target_compile_definitions(urdf_core PUBLIC NOMINMAX _CRT_SECURE_NO_WARNINGS)
endif()

set(APP_SRC_FILES
    src/app.cc
    src/app_agent.cc
    src/app_inspector.cc
    src/app_materials.cc
    src/app_panels.cc
    src/app_viewport.cc
    src/main.cc
)
if(APPLE)
    list(APPEND APP_SRC_FILES src/macos_gestures.m)
endif()
add_executable(${PROJECT_NAME} ${APP_SRC_FILES})

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}/generated
)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
    ${raylib_SOURCE_DIR}/src/external
)
target_link_libraries(${PROJECT_NAME} PRIVATE urdf_core rlimgui imgui nfd nlohmann_json::nlohmann_json)
target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:CXX>:${FIRST_PARTY_WARNING_FLAGS}>)
if(APPLE)
    if(URDF_EDITOR_WERROR)
        target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra -Werror>)
    else()
        target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra>)
    endif()
endif()

# Tests
option(BUILD_TESTING "Build unit tests" ON)
if(BUILD_TESTING)
    enable_testing()

    FetchContent_Declare(
        doctest
        GIT_REPOSITORY https://github.com/doctest/doctest.git
        GIT_TAG v2.4.12
    )
    FetchContent_MakeAvailable(doctest)
    if(TARGET doctest)
        get_target_property(doctest_inc doctest INTERFACE_INCLUDE_DIRECTORIES)
        if(doctest_inc)
            set_target_properties(doctest PROPERTIES
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${doctest_inc}"
            )
        endif()
    endif()

    add_executable(unit_tests
        tests/test_main.cc
        tests/test_urdf_parsing.cc
        tests/test_origin_math.cc
        tests/test_compute_inertia.cc
        tests/test_robot_lifecycle.cc
        tests/test_raygizmo.cc
        tests/test_urdf_errors.cc
        tests/test_commands.cc
        tests/test_import_mesh.cc
        tests/test_editor_utils.cc
        tests/test_mirror_subtree.cc
        tests/test_robot_analysis.cc
        tests/test_xacro.cc
        tests/test_cli.cc
        tests/test_agent_interface.cc
        tests/test_agent_protocol_coverage.cc
        tests/test_robot_ops_api_coverage.cc
        tests/test_agent_ipc.cc
        tests/test_scene_renderer.cc
        tests/test_fuzz_properties.cc
    )
    target_compile_definitions(unit_tests PRIVATE
        URDF_EDITOR_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    target_link_libraries(unit_tests PRIVATE urdf_core pugixml_headers assimp doctest::doctest nlohmann_json::nlohmann_json)
    target_compile_options(unit_tests PRIVATE ${FIRST_PARTY_WARNING_FLAGS})
    if(URDF_EDITOR_COVERAGE AND NOT MSVC)
        set(COVERAGE_FLAGS --coverage -O0)
        if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
            # Avoid GCC bug 68080 negative hit counts when multi-threaded IPC tests update counters.
            list(APPEND COVERAGE_FLAGS -fprofile-update=atomic)
        endif()
        target_compile_options(urdf_core PRIVATE ${COVERAGE_FLAGS})
        target_link_options(urdf_core PUBLIC --coverage)
        target_compile_options(unit_tests PRIVATE ${COVERAGE_FLAGS})
        target_link_options(unit_tests PRIVATE --coverage)
    endif()
    add_test(NAME unit_tests COMMAND unit_tests)
    set_tests_properties(unit_tests PROPERTIES TIMEOUT 60)
endif()
