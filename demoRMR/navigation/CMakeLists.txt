cmake_minimum_required(VERSION 3.21)

# Also buildable on its own, without Qt, OpenCV, or robot hardware.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(navigation_layers LANGUAGES CXX)
    set(NAVIGATION_STANDALONE ON)
endif()

add_library(navigation_layers STATIC
    types.hpp
    timestamp_converter.hpp timestamp_converter.cpp
    odometry.hpp odometry.cpp
    pose_history.hpp pose_history.cpp
    scan_deskewer.hpp scan_deskewer.cpp
    local_mapper.hpp local_mapper.cpp
    costmap.hpp costmap.cpp
    trajectory_planner.hpp trajectory_planner.cpp
    dwa_controller.hpp dwa_controller.cpp
)
target_include_directories(navigation_layers PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_features(navigation_layers PUBLIC cxx_std_11)
set_target_properties(navigation_layers PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)

option(NAVIGATION_BUILD_TESTS "Build navigation layer tests" ${NAVIGATION_STANDALONE})
if(NAVIGATION_BUILD_TESTS)
    enable_testing()
    add_executable(navigation_tests tests/navigation_tests.cpp)
    target_link_libraries(navigation_tests PRIVATE navigation_layers)
    set_target_properties(navigation_tests PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
    add_test(NAME navigation_layers COMMAND navigation_tests)
    add_executable(mapper_tests tests/mapper_tests.cpp)
    target_link_libraries(mapper_tests PRIVATE navigation_layers)
    set_target_properties(mapper_tests PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
    add_test(NAME rolling_mapper COMMAND mapper_tests)
    add_executable(costmap_tests tests/costmap_tests.cpp)
    target_link_libraries(costmap_tests PRIVATE navigation_layers)
    set_target_properties(costmap_tests PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
    add_test(NAME costmap_inflation COMMAND costmap_tests)
    add_executable(planner_tests tests/planner_tests.cpp)
    target_link_libraries(planner_tests PRIVATE navigation_layers)
    set_target_properties(planner_tests PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
    add_test(NAME trajectory_planner COMMAND planner_tests)
    add_executable(dwa_tests tests/dwa_tests.cpp)
    target_link_libraries(dwa_tests PRIVATE navigation_layers)
    set_target_properties(dwa_tests PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
    add_test(NAME dwa_controller COMMAND dwa_tests)
endif()
