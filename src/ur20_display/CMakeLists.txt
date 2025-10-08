cmake_minimum_required(VERSION 3.8)
project(ur20_display)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(rviz_visual_tools REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(ur20_state_node src/ur20_state_node.cpp)
ament_target_dependencies(ur20_state_node rclcpp sensor_msgs tf2_ros tf2_eigen rviz_visual_tools)
target_link_libraries(ur20_state_node Eigen3::Eigen)

install(TARGETS ur20_state_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})

ament_package()
