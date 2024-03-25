
cmake_minimum_required(VERSION 3.0.2)
project(A*)
set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
  sensor_msgs
  roscpp
  pcl_ros
)
find_package(PythonLibs REQUIRED)

include_directories(
  include
  #/home/nikita/Libraries/matplotlib-cpp/
  /home/nikita/Libraries/numpy/numpy/_core/include/numpy/
  lib
  ${PYTHON_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
)

add_library(algorithm_lib STATIC src/algorithm.cpp)

add_executable(rrt_node src/algorithm_node.cpp)

target_link_libraries(rrt_node algorithm_lib ${PYTHON_LIBRARIES} ${catkin_LIBRARIES})
