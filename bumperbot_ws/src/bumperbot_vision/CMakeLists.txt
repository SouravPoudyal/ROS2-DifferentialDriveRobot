cmake_minimum_required(VERSION 3.8)
project(bumperbot_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_geometry REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2 REQUIRED)
find_package(bumperbot_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(target_follower_action_server
  src/target_follower_action_server.cpp
)
target_include_directories(target_follower_action_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(target_follower_action_server
  rclcpp
  rclcpp_action
  geometry_msgs
  vision_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  bumperbot_msgs
  sensor_msgs
)

add_executable(lidar_camera_projection src/lidar_camera_projection.cpp)
ament_target_dependencies(lidar_camera_projection
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  image_geometry
  tf2_ros
  tf2_geometry_msgs
  message_filters
)
target_link_libraries(lidar_camera_projection ${OpenCV_LIBS})

if(EXISTS "/usr/local/lib/libonnxruntime.so")
  add_executable(yolo_opencv_dnn_node src/yolo_opencv_dnn_node.cpp)
  target_include_directories(yolo_opencv_dnn_node PRIVATE /usr/local/include/onnxruntime)
  ament_target_dependencies(yolo_opencv_dnn_node
    rclcpp
    sensor_msgs
    vision_msgs
    cv_bridge
  )
  target_link_libraries(yolo_opencv_dnn_node ${OpenCV_LIBS} /usr/local/lib/libonnxruntime.so)
  install(TARGETS yolo_opencv_dnn_node DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "libonnxruntime.so not found in /usr/local/lib — skipping yolo_opencv_dnn_node")
endif()

add_executable(detection_lidar_fusion src/detection_lidar_fusion.cpp)
ament_target_dependencies(detection_lidar_fusion
  rclcpp
  sensor_msgs
  geometry_msgs
  vision_msgs
  visualization_msgs
  image_geometry
  tf2_ros
  tf2_geometry_msgs
  message_filters
)
target_link_libraries(detection_lidar_fusion ${OpenCV_LIBS})

install(TARGETS
  detection_lidar_fusion
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  lidar_camera_projection
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  target_follower_action_server
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/yolo_ultralytics_node.py
  scripts/bytetrack_node.py
  scripts/dynamic_obstacle_predictor.py
  scripts/target_follower.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
