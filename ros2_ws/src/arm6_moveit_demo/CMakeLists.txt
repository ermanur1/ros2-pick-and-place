cmake_minimum_required(VERSION 3.8)
project(arm6_moveit_demo)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wno-deprecated-declarations)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(pick_place_moveit src/pick_place_moveit.cpp)
target_compile_features(pick_place_moveit PUBLIC cxx_std_17)
# Modern CMake targets: works on Jazzy and on Lyrical, where
# ament_target_dependencies() was removed.
target_link_libraries(pick_place_moveit
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_move_group_interface
  moveit_ros_planning_interface::moveit_planning_scene_interface
  ${moveit_msgs_TARGETS}
  ${shape_msgs_TARGETS}
  ${geometry_msgs_TARGETS})

install(TARGETS pick_place_moveit DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
