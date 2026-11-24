cmake_minimum_required(VERSION 3.10)
project(ORB_SLAM2)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_definitions(COMPILEDWITHC11)
add_compile_options(-Wall -march=native)

find_package(catkin REQUIRED COMPONENTS
  roscpp sensor_msgs cv_bridge message_filters image_transport tf)
catkin_package(CATKIN_DEPENDS
  roscpp sensor_msgs cv_bridge message_filters image_transport tf)

get_filename_component(ORB_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
list(APPEND CMAKE_MODULE_PATH "${ORB_ROOT}/cmake_modules")
include(FindOpenCVCompat)
find_package(Eigen3 3.1.0 REQUIRED)
find_package(Pangolin REQUIRED)

include_directories(
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${ORB_ROOT}" "${ORB_ROOT}/include"
  ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR} ${Pangolin_INCLUDE_DIRS})

set(ORB_LIBS
  "${ORB_ROOT}/lib/libORB_SLAM2.so"
  "${ORB_ROOT}/Thirdparty/DBoW2/lib/libDBoW2.so"
  "${ORB_ROOT}/Thirdparty/g2o/lib/libg2o.so"
  ${catkin_LIBRARIES} ${OpenCV_LIBS} ${Pangolin_LIBRARIES})

# Preserve the original rosrun ORB_SLAM2 <node> entry points.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
foreach(node Mono Stereo RGBD)
  string(TOLOWER "${node}" source)
  add_executable(${node} "src/ros_${source}.cc")
  target_link_libraries(${node} ${ORB_LIBS})
endforeach()
add_executable(MonoAR src/AR/ros_mono_ar.cc src/AR/ViewerAR.cc)
target_link_libraries(MonoAR ${ORB_LIBS})
