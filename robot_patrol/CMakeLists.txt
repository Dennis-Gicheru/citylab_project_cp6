cmake_minimum_required(VERSION 3.8)
project(robot_patrol)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Find the required packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Generate the interface
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/GetDirection.srv"
  "action/GoToPose.action"
  DEPENDENCIES sensor_msgs geometry_msgs action_msgs
)

# 2. Add the executables
add_executable(patrol_with_service_node src/patrol.cpp)
add_executable(direction_service_node src/direction_service.cpp)
add_executable(test_service_node src/test_service.cpp)
add_executable(go_to_pose_action_node src/go_to_pose_action.cpp)

# 3. Add dependencies (External packages only!)
ament_target_dependencies(patrol_with_service_node 
  rclcpp 
  sensor_msgs 
  geometry_msgs
)

ament_target_dependencies(direction_service_node 
  rclcpp 
  sensor_msgs 
)

ament_target_dependencies(test_service_node
  rclcpp
  sensor_msgs
)

ament_target_dependencies(go_to_pose_action_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
 
)
# 4. Link the interface type support to ALL nodes
# This allows them to use the headers from GetDirection.srv
rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")

target_link_libraries(patrol_with_service_node "${cpp_typesupport_target}")
target_link_libraries(direction_service_node "${cpp_typesupport_target}")
target_link_libraries(test_service_node "${cpp_typesupport_target}")
target_link_libraries(go_to_pose_action_node "${cpp_typesupport_target}")


# 5. Install the executables
install(TARGETS
  patrol_with_service_node
  direction_service_node
  test_service_node
  go_to_pose_action_node
  DESTINATION lib/${PROJECT_NAME}
)


# 6. Install the launch and rviz files
install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()