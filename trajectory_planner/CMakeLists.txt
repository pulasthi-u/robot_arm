cmake_minimum_required(VERSION 3.8)
project(trajectory_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(planner src/planner.cpp)

target_link_libraries(planner
  rclcpp::rclcpp
  Eigen3::Eigen
)

ament_target_dependencies(planner
  geometry_msgs
  interfaces
)

install(TARGETS planner
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(Eigen3)

ament_package()
