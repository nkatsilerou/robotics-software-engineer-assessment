cmake_minimum_required(VERSION 3.8)
project(linear_algebra_service)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate the service interface BEFORE ament_package()
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ComputeLSQ.srv"
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()