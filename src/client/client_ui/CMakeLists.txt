cmake_minimum_required(VERSION 3.8)
project(client_ui)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui)
set(CMAKE_AUTORCC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(turtlebot_interfaces REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

include_directories(
  include
  ${CMAKE_CURRENT_BINARY_DIR}
)

add_executable(client_ui_node
  src/main.cpp
  src/main_window.cpp
  src/qnode.cpp
  ui/mainwindow.ui
)

target_link_libraries(client_ui_node
  Qt5::Widgets
)

ament_target_dependencies(client_ui_node
  rclcpp
  turtlebot_interfaces
)

install(TARGETS client_ui_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
