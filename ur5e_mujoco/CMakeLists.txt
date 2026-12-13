cmake_minimum_required(VERSION 3.16)
project(ur5e_mujoco)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(mujoco_ros2_control_plugins REQUIRED)
find_package(mujoco_vendor REQUIRED)

# mujoco_ros2_control plugins: magnet (counterpart of Gazebo DetachableJoint) and conveyor + feeder
add_library(ur5e_mujoco_magnet SHARED src/magnet_plugin.cpp src/conveyor_plugin.cpp)
target_compile_features(ur5e_mujoco_magnet PUBLIC cxx_std_17)
target_link_libraries(ur5e_mujoco_magnet PUBLIC
  mujoco_ros2_control_plugins::mujoco_ros2_control_plugins
  mujoco::mujoco
  pluginlib::pluginlib
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
)
pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins magnet_plugin.xml)

install(TARGETS ur5e_mujoco_magnet
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY mjcf urdf config launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
