cmake_minimum_required(VERSION 3.8)
project(task_space_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(kinematics REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(controller_interface REQUIRED)
# find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(task_space_controller SHARED
  src/task_space_controller.cpp
)

target_include_directories(task_space_controller
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(task_space_controller
    kinematics::kinematics
    rclcpp::rclcpp
    realtime_tools::realtime_tools
    controller_interface::controller_interface
    # hardware_interface::hardware_interface
    pluginlib::pluginlib
)

target_link_libraries(task_space_controller
    Eigen3::Eigen
)

ament_target_dependencies(task_space_controller
  geometry_msgs
  interfaces
)

install(
  TARGETS task_space_controller
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_export_dependencies(Eigen3)

pluginlib_export_plugin_description_file(controller_interface plugins.xml)

ament_package()
