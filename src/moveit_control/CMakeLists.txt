cmake_minimum_required(VERSION 3.8)
project(moveit_control)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(hello_mvt src/hello_moveit.cpp)
ament_target_dependencies(hello_mvt rclcpp moveit_ros_planning_interface)

add_executable(welder_cont src/WelderArmPlanner.cpp)
ament_target_dependencies(welder_cont rclcpp moveit_ros_planning_interface)

add_executable(named_targ src/namedPositions.cpp)
ament_target_dependencies(named_targ rclcpp moveit_ros_planning_interface)

install(
	TARGETS
	hello_mvt
	welder_cont
named_targ 
	DESTINATION
	lib/${PROJECT_NAME}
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
