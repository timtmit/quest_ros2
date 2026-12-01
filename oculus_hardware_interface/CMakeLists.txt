cmake_minimum_required(VERSION 3.16)
project(oculus_hardware_interface)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# C++ ADB reader of the Quest, from the oculus_reader submodule (third_party/, hidden from colcon by
# COLCON_IGNORE: its root setup.py would make colcon see a python package and skip the C++ part).
# Built as a static library inside this plugin. Missing? git submodule update --init
set(OCULUS_READER_CPP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/oculus_reader/oculus_reader/oculus_reader_cpp)
if(NOT EXISTS ${OCULUS_READER_CPP_DIR}/CMakeLists.txt)
  message(FATAL_ERROR "oculus_reader submodule missing: run 'git submodule update --init' in quest_ros2")
endif()
add_subdirectory(${OCULUS_READER_CPP_DIR} oculus_reader_driver EXCLUDE_FROM_ALL)

add_library(${PROJECT_NAME} SHARED
  src/oculus_hardware_interface.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# PRIVATE: static library linked into the plugin, nothing to export
target_link_libraries(${PROJECT_NAME} PRIVATE
  oculus_reader_driver
)

ament_target_dependencies(${PROJECT_NAME} PUBLIC
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(hardware_interface oculus_hardware_interface.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()