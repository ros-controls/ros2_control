cmake_minimum_required(VERSION 3.16)
project(ros2_control_test_assets LANGUAGES CXX)

# Not all symbols are marked for export, so without this MSVC fails to link against them
# (same as export_windows_symbols() of ros2_control_cmake in later distros)
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

find_package(ament_cmake REQUIRED)

add_library(ros2_control_test_assets INTERFACE)
target_compile_features(ros2_control_test_assets INTERFACE cxx_std_17)
target_include_directories(ros2_control_test_assets INTERFACE
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/ros2_control_test_assets>
)

install(
  FILES urdf/test_hardware_components.urdf
  DESTINATION share/ros2_control_test_assets/urdf
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS ros2_control_test_assets
  EXPORT export_ros2_control_test_assets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES
  DESTINATION include
)

ament_export_targets(export_ros2_control_test_assets HAS_LIBRARY_TARGET)
ament_package()
