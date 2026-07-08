cmake_minimum_required(VERSION 3.8)
project(m_detector)

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-O3 -fexceptions)

if(UNIX AND EXISTS "/usr/bin/python3" AND NOT DEFINED Python3_EXECUTABLE)
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH
      "Python3 interpreter used by ament/cmake helpers")
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)")
  include(ProcessorCount)
  ProcessorCount(N)
  message(STATUS "Processor number: ${N}")
  if(N GREATER 5)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=4)
  elseif(N GREATER 3)
    math(EXPR PROC_NUM "${N} - 2")
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=${PROC_NUM})
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(TBB REQUIRED)
find_package(OpenMP QUIET)

if(OpenMP_CXX_FOUND)
  add_compile_options(${OpenMP_CXX_FLAGS})
endif()

add_definitions(-DLIVOX_ENABLED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(dynfilter_ros2
  src/dynfilter_with_odom_ros2.cpp
  src/DynObjFilter.cpp
  src/DynObjCluster.cpp
)

ament_target_dependencies(dynfilter_ros2
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  pcl_conversions
  pcl_ros
  tf2
  tf2_eigen
  tf2_geometry_msgs
)

target_link_libraries(dynfilter_ros2
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  TBB::tbb
)

if(OpenMP_CXX_FOUND)
  target_link_libraries(dynfilter_ros2 OpenMP::OpenMP_CXX)
endif()

add_executable(display_prediction_ros2
  src/display_prediction_ros2.cpp
)

ament_target_dependencies(display_prediction_ros2
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  pcl_conversions
  pcl_ros
  tf2
  tf2_eigen
  tf2_geometry_msgs
  livox_ros_driver2
)

target_link_libraries(display_prediction_ros2
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  TBB::tbb
)

if(OpenMP_CXX_FOUND)
  target_link_libraries(display_prediction_ros2 OpenMP::OpenMP_CXX)
endif()

install(TARGETS dynfilter_ros2 display_prediction_ros2
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()