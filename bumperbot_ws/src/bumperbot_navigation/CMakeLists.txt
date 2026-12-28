cmake_minimum_required(VERSION 3.8)
project(bumperbot_navigation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(bumperbot_msgs REQUIRED)

add_library(follow_target_bt_node SHARED
  src/follow_target_action.cpp
)

target_include_directories(follow_target_bt_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(follow_target_bt_node
  rclcpp
  rclcpp_action
  nav2_behavior_tree
  behaviortree_cpp_v3
  bumperbot_msgs
)

# Required so bt_navigator can dlopen BT_REGISTER_NODES at runtime
target_compile_definitions(follow_target_bt_node PRIVATE BT_PLUGIN_EXPORT)

install(TARGETS follow_target_bt_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  config launch behaviour_tree
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(follow_target_bt_node)
ament_export_dependencies(
  rclcpp
  rclcpp_action
  nav2_behavior_tree
  behaviortree_cpp_v3
  bumperbot_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()