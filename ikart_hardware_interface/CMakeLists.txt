cmake_minimum_required(VERSION 3.8)
project(ikart_hardware_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

# Create hardware interface library
add_library(ikart_hardware_interface SHARED
  src/ikart_system_hardware.cpp
)

target_include_directories(ikart_hardware_interface PRIVATE
  include
)

target_link_libraries(ikart_hardware_interface
  hardware_interface::hardware_interface
  rclcpp::rclcpp
)

# Export plugin description
pluginlib_export_plugin_description_file(hardware_interface ikart_hardware.xml)

# Install
install(
  TARGETS ikart_hardware_interface
  EXPORT export_ikart_hardware_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  PROGRAMS scripts/ikart_debug_back_forth.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_ikart_hardware_interface)
ament_package()
