cmake_minimum_required(VERSION 3.22)
project(slam_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

# ── 键盘控制节点：发 /cmd_vel 让机器人在 Gazebo 里走动 ──
add_executable(keyboard_vel_cmd src/keyboard_vel_cmd.cpp)
target_link_libraries(keyboard_vel_cmd rclcpp::rclcpp geometry_msgs::geometry_msgs)

install(
  TARGETS 
  keyboard_vel_cmd
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY
  launch 
  rviz 
  urdf 
  models 
  meshes 
  worlds
  maps
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
