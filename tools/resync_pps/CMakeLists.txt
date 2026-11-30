cmake_minimum_required(VERSION 3.20)
project(resync_pps CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

# --- raylib ---
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES    OFF CACHE BOOL "" FORCE)
FetchContent_Declare(raylib
  GIT_REPOSITORY https://github.com/raysan5/raylib.git
  GIT_TAG        5.5
  GIT_SHALLOW    TRUE)

# --- Dear ImGui (docking branch) ---
FetchContent_Declare(imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG        v1.92.8-docking
  GIT_SHALLOW    TRUE
  SOURCE_SUBDIR  _none_)

# --- rlImGui (raylib backend for ImGui) ---
FetchContent_Declare(rlimgui
  GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git
  GIT_TAG        5c17e70e98ae9f50ca94bdcad0e3b3536b46a203
  SOURCE_SUBDIR  _none_)   # sources only, don't add_subdirectory

FetchContent_MakeAvailable(raylib imgui rlimgui)

add_library(imgui_rl STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/imgui_demo.cpp
  ${rlimgui_SOURCE_DIR}/rlImGui.cpp)
target_include_directories(imgui_rl PUBLIC ${imgui_SOURCE_DIR} ${rlimgui_SOURCE_DIR})
target_compile_definitions(imgui_rl PUBLIC NO_FONT_AWESOME)
target_link_libraries(imgui_rl PUBLIC raylib)

find_package(Threads REQUIRED)

# Analysis core (no UI): frame discovery, JPEG decoding, stripe/PPS timing fit
add_library(resync_core STATIC
  src/frame_set.cpp
  src/image_io.cpp
  src/analysis.cpp)
target_include_directories(resync_core PUBLIC src PRIVATE ${raylib_SOURCE_DIR}/src)  # stb_image.h
target_link_libraries(resync_core PUBLIC Threads::Threads)

add_executable(resync_pps src/main.cpp)
target_link_libraries(resync_pps PRIVATE resync_core imgui_rl raylib)

# Command-line version: resync_pps_cli <cam_dir> [out.csv]
add_executable(resync_pps_cli src/cli.cpp)
target_link_libraries(resync_pps_cli PRIVATE resync_core)
