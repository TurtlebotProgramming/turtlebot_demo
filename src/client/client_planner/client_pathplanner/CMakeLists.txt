cmake_minimum_required(VERSION 3.8)
project(client_pathplanner)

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

# A* 경로 계획 노드
add_executable(a_star
  src/a_star.cpp
)
ament_target_dependencies(a_star
  rclcpp
  nav_msgs
  geometry_msgs
)
install(TARGETS a_star
  DESTINATION lib/${PROJECT_NAME}
)

# Pure Pursuit 주행 제어 노드
add_executable(controller
  src/purepursuit_controller.cpp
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

# 지도 저장 노드
add_executable(client_mapping
  src/client_mapping.cpp
)
ament_target_dependencies(client_mapping
  rclcpp
  nav_msgs
)
target_link_libraries(client_mapping
  ${OpenCV_LIBRARIES}
  yaml-cpp
)
install(TARGETS client_mapping
  DESTINATION lib/${PROJECT_NAME}
)

# 지도 불러오기 노드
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

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(DIRECTORY maps   DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
