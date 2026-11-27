cmake_minimum_required(VERSION 3.8)
project(trov)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED) 
find_package(robot_state_publisher REQUIRED)
#find_package(joint_state_publisher REQUIRED)
find_package(xacro REQUIRED)
find_package(nav2_common REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)



# Include directories
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

link_directories(
  ${PCL_LIBRARY_DIRS}
)

add_definitions(
  ${PCL_DEFINITIONS}
)

# ============================================
# livox_to_pointcloud2 relay node
#   Livox CustomMsg (/livox/lidar) -> PointCloud2 (/livox/points)
# ============================================
add_executable(livox_to_pointcloud2 src/livox_to_pointcloud2.cpp)
ament_target_dependencies(livox_to_pointcloud2
  rclcpp
  sensor_msgs
  livox_ros_driver2
)
install(TARGETS livox_to_pointcloud2
  DESTINATION lib/${PROJECT_NAME}
)


# ============================================
# Install Python Scripts
# ============================================

install(PROGRAMS
  scripts/lio_odom_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)



install(PROGRAMS
  scripts/delivery_runner_outdoor.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/outdoor_waypoints_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/outdoor_waypoints_follower.py
  DESTINATION lib/${PROJECT_NAME}
)



# ============================================
# Install targets
# ============================================


# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)



# Install URDF/xacro files
install(DIRECTORY
  description
  DESTINATION share/${PROJECT_NAME}/
)

# Install world files
install(DIRECTORY
  worlds
  DESTINATION share/${PROJECT_NAME}/
)

# Install rviz
install(DIRECTORY
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  maps
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  scripts
  DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY
  behavior_trees
  DESTINATION share/${PROJECT_NAME}/
)

# Install routes directory
install(DIRECTORY
  routes
  DESTINATION share/${PROJECT_NAME}/
)

# ============================================
# Testing
# ============================================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
