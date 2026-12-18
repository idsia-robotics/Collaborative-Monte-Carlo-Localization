# Standalone (ROS-free) two-robot simulation driver for the cmcl ncore library.
cmake_minimum_required(VERSION 3.16.0)
project(cmcl_sim CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_FLAGS "-O3 -Wall ${CMAKE_CXX_FLAGS}")

set(NCORE_DIR "/ros_ws/src/cmcl/cmcl_ros/ncore" CACHE PATH "ncore source dir (built in ./build)")

find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization system filesystem)
find_package(nlohmann_json 3.2.0 REQUIRED)
find_package(Armadillo REQUIRED)
find_package(LAPACK REQUIRED)
find_package(Python COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 REQUIRED)

add_executable(cmcl_sim cmcl_sim.cpp)
target_include_directories(cmcl_sim PRIVATE ${NCORE_DIR}/include ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS} ${ARMADILLO_INCLUDE_DIRS})
target_link_libraries(cmcl_sim ${NCORE_DIR}/build/lib/libNCORE.a ${OpenCV_LIBS}
  nlohmann_json::nlohmann_json ${Boost_LIBRARIES} ${ARMADILLO_LIBRARIES} ${LAPACK_LIBRARIES}
  pybind11::embed OpenMP::OpenMP_CXX)
