# Headless build of the JOB line-of-sight benchmarks (replication add-on).
# Compiles only the freeNav-base sources the LOS benchmarks need (no Qt, Pangolin,
# OpenCV, g2o, CGAL, kahypar, GLUT/OpenGL) and wraps the upstream test programs.
cmake_minimum_required(VERSION 3.10)
project(JOB_headless CXX)
get_filename_component(JOB_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
# same flags as upstream CMakeLists.txt
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Os -std=c++17 -w")
add_definitions(-DCOMPILEDWITHC17 -DENABLE_LOG)
find_package(Eigen3 REQUIRED)
find_package(octomap REQUIRED)
find_package(Boost REQUIRED)
include_directories(${JOB_ROOT} ${EIGEN3_INCLUDE_DIRS} ${OCTOMAP_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})
set(FN ${JOB_ROOT}/freeNav-base)
add_library(freenav_core STATIC
  ${FN}/basic_elements/point.cpp
  ${FN}/basic_elements/fraction_imported.cpp
  ${FN}/dependencies/environment.cpp
  ${FN}/dependencies/self_sorted_queue.cpp
  ${FN}/dependencies/massive_test_interfaces.cpp
  ${FN}/dependencies/path_planning_interface.cpp
  ${FN}/dependencies/2d_grid/text_map_loader.cpp
  ${FN}/dependencies/3d_textmap/voxel_loader.cpp
  ${FN}/dependencies/3d_octomap/octomap_loader.cpp
  ${FN}/dependencies/massive_scene_loader/ScenarioLoader2D.cpp
  ${FN}/dependencies/massive_scene_loader/ScenarioLoader3D.cpp)
target_link_libraries(freenav_core ${OCTOMAP_LIBRARIES} pthread)

add_executable(job_bench_3d job_bench_3d.cpp)
target_link_libraries(job_bench_3d freenav_core)
add_executable(job_bench_random job_bench_random.cpp)
target_link_libraries(job_bench_random freenav_core)
add_executable(job_planner_2d job_planner_2d.cpp)
target_link_libraries(job_planner_2d freenav_core)
