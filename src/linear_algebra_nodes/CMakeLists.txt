cmake_minimum_required(VERSION 3.8)
project(linear_algebra_nodes)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(linear_algebra_service REQUIRED)
find_package(linear_algebra_service REQUIRED)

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
find_package(geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(linear_algebra_service REQUIRED)
find_package(linear_algebra_service REQUIRED)
add_executable(lsq_server src/lsq_server.cpp)
ament_target_dependencies(lsq_server rclcpp geometry_msgs linear_algebra_service)
target_link_libraries(lsq_server Eigen3::Eigen)
add_executable(lsq_client src/lsq_client.cpp)
ament_target_dependencies(lsq_client rclcpp geometry_msgs linear_algebra_service)
target_link_libraries(lsq_client yaml-cpp Eigen3::Eigen)
install(TARGETS lsq_server lsq_client
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)
