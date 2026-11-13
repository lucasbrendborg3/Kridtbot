cmake_minimum_required(VERSION 3.5)
project(kridtbot)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find dependencies

include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${trajectory_msgs_INCLUDE_DIRS}
)

add_executable(linear_position_pub nodes/linear_position_pub.cpp)
add_executable(FKtest nodes/FKtest.cpp)
add_executable(switch_controller nodes/SwitchController.cpp)


ament_target_dependencies(linear_position_pub
  rclcpp
  sensor_msgs
  std_msgs
)

ament_target_dependencies(FKtest rclcpp std_msgs)

ament_target_dependencies(switch_controller
  rclcpp
  sensor_msgs
  std_msgs
  controller_manager_msgs
)

install(TARGETS 
  linear_position_pub 
  FKtest
  switch_controller
  DESTINATION lib/${PROJECT_NAME}
)

# Suspension homing/calibration: ros2 run kridtbot calibrate_suspension
install(PROGRAMS scripts/calibrate_suspension.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME calibrate_suspension
)



if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


# depthai_ros_driver takes the NN blob only from the json's "model" block (zoo "path" = model_name is
# the blob's absolute path) and json files get no launch substitutions. So the path is filled in at
# build time from this machine's install prefix; every clone gets a path that is right for itself.
# The weed detector blob (see models/README.md). Changing the model: put the new blob in models/, update
# this name, the input size in config/nn/weeds_yolo11n.json.in and the preview size in config/camera_nn.yaml.
set(WEEDS_BLOB_NAME "weeds_yolo11n_640_openvino_2022.1_5shave.blob")
set(WEEDS_BLOB_PATH "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/models/${WEEDS_BLOB_NAME}")
set(BLOB_PATH ${WEEDS_BLOB_PATH})
configure_file(config/nn/weeds_yolo11n.json.in ${CMAKE_CURRENT_BINARY_DIR}/weeds_yolo11n.json @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/weeds_yolo11n.json
  DESTINATION share/${PROJECT_NAME}/config/nn
)

install(
  DIRECTORY config description launch worlds meshes nodes models
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.in" EXCLUDE
)


ament_package()
