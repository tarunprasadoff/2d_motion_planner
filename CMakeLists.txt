cmake_minimum_required(VERSION 3.14)
project(motion_planner_2d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ---------- nlohmann/json (header-only) via FetchContent ----------
include(FetchContent)
FetchContent_Declare(
    json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG        v3.11.3
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(json)

# ---------- Library (all planner sources) ----------
add_library(planner_lib
    src/json_parser.cpp
    src/geo_utils.cpp
    src/geometry.cpp
    src/polygon_inflator.cpp
    src/visibility_graph.cpp
    src/planner.cpp
    src/visualizer.cpp
)

target_include_directories(planner_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(planner_lib PUBLIC nlohmann_json::nlohmann_json)

# ---------- Main executable ----------
add_executable(motion_planner src/main.cpp)
target_link_libraries(motion_planner PRIVATE planner_lib)
