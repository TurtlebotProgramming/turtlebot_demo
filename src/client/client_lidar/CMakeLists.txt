cmake_minimum_required(VERSION 3.8)
project(hyun_lidar)


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
)


add_executable(a_star
  src/a_star.cpp
)

ament_target_dependencies(a_star
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
)
target_link_libraries(a_star
  
  tf2_ros::tf2_ros
)
install(TARGETS a_star
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(controller
  src/controller.cpp
)

ament_target_dependencies(controller
  rclcpp
  rclcpp_lifecycle
  lifecycle_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS controller
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(hyun_lidar_node
  src/hyun_lidar.cpp
  src/hyun_lidar_node.cpp
)

ament_target_dependencies(hyun_lidar_node
  rclcpp
  rclcpp_lifecycle
  lifecycle_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(hyun_lidar_node
  
  tf2_ros::tf2_ros
)

install(TARGETS hyun_lidar_node
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(hyun_mapping
  src/hyun_mapping.cpp
)

ament_target_dependencies(hyun_mapping
  rclcpp
  nav_msgs
)

target_link_libraries(hyun_mapping
  ${OpenCV_LIBRARIES}
  yaml-cpp
)

install(TARGETS hyun_mapping
  DESTINATION lib/${PROJECT_NAME}
)



add_executable(goal_position_publisher
  src/goalposepub.cpp
)

# 노드이름임 cpp 파일 이름 아님
ament_target_dependencies(goal_position_publisher    
  rclcpp
  geometry_msgs
)


install(TARGETS goal_position_publisher
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(initial_pose_publisher
  src/initialposepub.cpp
)

ament_target_dependencies(initial_pose_publisher 
  rclcpp
  geometry_msgs
)

install(TARGETS
  initial_pose_publisher
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(map_loader
  src/map_loader.cpp
)

ament_target_dependencies(map_loader
  rclcpp
  nav_msgs
)

target_link_libraries(map_loader
  ${OpenCV_LIBRARIES}
  yaml-cpp
)

install(TARGETS map_loader
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(odom_converter_node src/odom_converter.cpp)


ament_target_dependencies(odom_converter_node
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS
  odom_converter_node
  DESTINATION lib/${PROJECT_NAME}
)


install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


ament_package()

