cmake_minimum_required(VERSION 3.0.2)
project(fast_calib)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  pcl_ros
  pcl_conversions
  geometry_msgs
  cv_bridge
  image_transport
  std_srvs
)

find_package(rosbag REQUIRED)
find_package(PCL 1.10 REQUIRED)
find_package(OpenCV REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs pcl_conversions pcl_ros cv_bridge image_transport std_srvs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

set(CMAKE_BUILD_TYPE Release)

if (CMAKE_BUILD_TYPE STREQUAL "Release")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
endif()

add_executable(fast_calib src/main.cpp)

target_link_libraries(fast_calib
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(multi_fast_calib src/multi_scene.cpp)
target_link_libraries(multi_fast_calib
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(fast_calib_online src/online_main.cpp)
target_link_libraries(fast_calib_online
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(fast_calib_bag_detect src/bag_detect.cpp)
target_compile_options(fast_calib_bag_detect PRIVATE -O1)
target_include_directories(fast_calib_bag_detect PRIVATE ${rosbag_INCLUDE_DIRS})
target_link_libraries(fast_calib_bag_detect ${rosbag_LIBRARIES} ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  add_executable(auto_board_test EXCLUDE_FROM_ALL tests/auto_board_test.cpp)
  target_compile_options(auto_board_test PRIVATE -O1)
  target_link_libraries(auto_board_test ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
  add_executable(bag_detector_eval EXCLUDE_FROM_ALL src/bag_detect.cpp)
  target_compile_options(bag_detector_eval PRIVATE -O1)
  target_include_directories(bag_detector_eval PRIVATE ${rosbag_INCLUDE_DIRS})
  target_link_libraries(bag_detector_eval
    ${rosbag_LIBRARIES} ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

  add_executable(hole_detector_test EXCLUDE_FROM_ALL tests/hole_detector_test.cpp)
  target_link_libraries(hole_detector_test ${OpenCV_LIBRARIES})
  add_test(NAME hole_detector_geometry COMMAND hole_detector_test)

  add_executable(scan_ring_edges_test EXCLUDE_FROM_ALL tests/scan_ring_edges_test.cpp)
  target_link_libraries(scan_ring_edges_test
    ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
  add_test(NAME hole_detector_scan_rings COMMAND scan_ring_edges_test)

  add_executable(lidar_detector_replay EXCLUDE_FROM_ALL tests/lidar_detector_replay.cpp)
  target_link_libraries(lidar_detector_replay
    ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})
endif()
