cmake_minimum_required(VERSION 3.10)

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
  pugixml
  GIT_REPOSITORY https://github.com/zeux/pugixml.git
  GIT_TAG v1.15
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
set(LOGURU_WITH_STREAMS TRUE)
FetchContent_MakeAvailable(raylib imgui pugixml loguru nfd fmt assimp)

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

set(SRC_FILES
    src/app.cc
    src/app_inspector.cc
    src/app_materials.cc
    src/app_viewport.cc
    src/command.cc
    src/import_mesh.cc
    src/main.cc
    src/raygizmo.cc
    src/rlImGui.cc
    src/robot.cc
    src/robot_validation.cc
    src/urdf_io.cc
)
add_executable(${PROJECT_NAME} ${SRC_FILES})

target_include_directories(${PROJECT_NAME} PRIVATE
    include
    ${raylib_SOURCE_DIR}/src/external
    ${CMAKE_CURRENT_BINARY_DIR}/generated
)

target_link_libraries(${PROJECT_NAME} PRIVATE raylib imgui pugixml loguru nfd fmt assimp)

if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /W4)
else()
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wfloat-conversion -pedantic)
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

    add_executable(unit_tests
        tests/test_main.cc
        tests/test_urdf_parsing.cc
        tests/test_origin_math.cc
        tests/test_delete_joint.cc
        tests/test_compute_inertia.cc
        tests/test_transmission.cc
        tests/test_robot_lifecycle.cc
        tests/test_raygizmo.cc
        tests/test_urdf_errors.cc
        tests/test_commands.cc
        tests/test_import_mesh.cc
        tests/test_editor_utils.cc
        tests/test_mirror_subtree.cc
        src/robot.cc
        src/robot_validation.cc
        src/urdf_io.cc
        src/import_mesh.cc
        src/command.cc
        src/raygizmo.cc
    )
    target_include_directories(unit_tests PRIVATE include ${raylib_SOURCE_DIR}/src/external)
    target_compile_definitions(unit_tests PRIVATE
        URDF_EDITOR_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    target_link_libraries(unit_tests PRIVATE doctest::doctest raylib pugixml loguru fmt assimp)
    if(MSVC)
        target_compile_options(unit_tests PRIVATE /W4)
    else()
        target_compile_options(unit_tests PRIVATE -Wall -Wfloat-conversion -pedantic)
    endif()
    add_test(NAME unit_tests COMMAND unit_tests)
endif()
