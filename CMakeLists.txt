cmake_minimum_required(VERSION 3.20)
project(framesim CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

option(FRAMESIM_BUILD_APP "Build the graphical app (fetches raylib and ImGui)" ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set(FRAMESIM_WARNINGS -Wall -Wextra -Wpedantic)
endif()

# Physics core: no graphics dependencies
add_library(framesim_core STATIC src/core/World.cpp)
target_include_directories(framesim_core PUBLIC src)
target_compile_options(framesim_core PRIVATE ${FRAMESIM_WARNINGS})

# Tests
enable_testing()
add_executable(core_tests tests/core_tests.cpp)
target_link_libraries(core_tests PRIVATE framesim_core)
target_compile_options(core_tests PRIVATE ${FRAMESIM_WARNINGS})
add_test(NAME core_tests COMMAND core_tests)

if(FRAMESIM_BUILD_APP)
    # raylib is pinned; imgui and rlImGui track each other at head. Pin both to
    # commits once a working pair is confirmed.
    include(FetchContent)
    set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(raylib
        GIT_REPOSITORY https://github.com/raysan5/raylib.git
        GIT_TAG        5.5
        GIT_SHALLOW    ON)
    FetchContent_Declare(imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG        master
        GIT_SHALLOW    ON)
    FetchContent_Declare(rlimgui
        GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git
        GIT_TAG        main)
    FetchContent_MakeAvailable(raylib imgui rlimgui)

    # ImGui and rlImGui ship no CMake targets; build them as one static library.
    add_library(imgui_rl STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${rlimgui_SOURCE_DIR}/rlImGui.cpp)
    target_include_directories(imgui_rl PUBLIC ${imgui_SOURCE_DIR} ${rlimgui_SOURCE_DIR})
    target_link_libraries(imgui_rl PUBLIC raylib)

    add_executable(framesim
        src/main.cpp
        src/app/Renderer.cpp
        src/app/Panels.cpp)
    target_link_libraries(framesim PRIVATE framesim_core imgui_rl)
    target_compile_options(framesim PRIVATE ${FRAMESIM_WARNINGS})
endif()
