cmake_minimum_required(VERSION 3.22)
project(nav_pkg)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# ── C++ 节点：多航点巡逻（发航点名字给 wp_navi_server，等导航结果）──
add_executable(waypoint_navigation src/waypoint_navigation.cpp)
ament_target_dependencies(waypoint_navigation
  rclcpp
  std_msgs
)

install(TARGETS waypoint_navigation
  DESTINATION lib/${PROJECT_NAME}
)

# ── 场景资源 / 地图参数 / RViz / 航点文件 ──
install(DIRECTORY
  launch
  config
  rviz
  worlds
  urdf
  models
  meshes
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
