cmake_minimum_required(VERSION 3.8)
project(ros2_motion_primitives)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(motion_primitives_msgs REQUIRED)
find_package(control_toolbox REQUIRED)

include_directories(include)

add_executable(motion_primitives
  src/motion_primitives.cpp 
  src/motion_primitives_node.cpp
)

ament_target_dependencies(motion_primitives
  rclcpp
  rclcpp_lifecycle
  nav_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  motion_primitives_msgs
  control_toolbox
)

install(TARGETS
  motion_primitives
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
