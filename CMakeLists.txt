cmake_minimum_required(VERSION 3.8)
project(robot_car_2) # 确认你的包名是 robot_car_2

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 1. 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)


add_executable(goal_pose_navigation src/goal_pose_navigation.cpp)
ament_target_dependencies(goal_pose_navigation
  rclcpp
  rclcpp_action
  geometry_msgs
  nav2_msgs
)
install(TARGETS goal_pose_navigation DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/voice_control.py
  scripts/gesture_control.py
  scripts/better_gesture.py
  DESTINATION lib/${PROJECT_NAME}
)
# 4. 安装其他资源目录
install(
  DIRECTORY config launch meshes urdf world rviz map model scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
