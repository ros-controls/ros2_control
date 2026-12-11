cmake_minimum_required(VERSION 3.16)
project(controller_interface LANGUAGES CXX)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
export_windows_symbols()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  fmt
  hardware_interface
  joint_limits
  lifecycle_msgs
  pal_statistics
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gen_version_h REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
# only needed at build time, so it is not exported to downstream packages
find_package(generate_parameter_library REQUIRED)

generate_parameter_library(controller_interface_parameters
  src/controller_interface_parameters.yaml
)

add_library(controller_interface SHARED
  src/controller_interface_base.cpp
  src/controller_interface.cpp
  src/chainable_controller_interface.cpp
)
target_include_directories(controller_interface PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/controller_interface>
  ${pal_statistics_INCLUDE_DIRS}
)
target_link_libraries(controller_interface PUBLIC
                      controller_interface_parameters
                      hardware_interface::hardware_interface
                      joint_limits::joint_limits
                      ${lifecycle_msgs_TARGETS}
                      rclcpp::rclcpp
                      rclcpp_lifecycle::rclcpp_lifecycle
                      realtime_tools::realtime_tools
                      ${pal_statistics_LIBRARIES}
                      fmt::fmt)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)

  ament_add_gmock(test_controller_interface test/test_controller_interface.cpp)
  target_link_libraries(test_controller_interface
    controller_interface
  )

  ament_add_gmock(test_controller_with_options test/test_controller_with_options.cpp)
  target_link_libraries(test_controller_with_options
    controller_interface
  )
  target_compile_definitions(
    test_controller_with_options
    PRIVATE PARAMETERS_FILE_PATH="${CMAKE_CURRENT_LIST_DIR}/test/")

  ament_add_gmock(test_chainable_controller_interface test/test_chainable_controller_interface.cpp)
  target_link_libraries(test_chainable_controller_interface
    controller_interface
    hardware_interface::hardware_interface
  )

  ament_add_gmock(test_semantic_component_interface test/test_semantic_component_interface.cpp)
  target_link_libraries(test_semantic_component_interface
    controller_interface
    hardware_interface::hardware_interface
  )

  ament_add_gmock(test_force_torque_sensor test/test_force_torque_sensor.cpp)
  target_link_libraries(test_force_torque_sensor
    controller_interface
    hardware_interface::hardware_interface
    ${geometry_msgs_TARGETS}
  )

  ament_add_gmock(test_imu_sensor test/test_imu_sensor.cpp)
  target_link_libraries(test_imu_sensor
    controller_interface
    hardware_interface::hardware_interface
    ${sensor_msgs_TARGETS}
  )

  ament_add_gmock(test_magnetic_field_sensor test/test_magnetic_field_sensor.cpp)
  target_link_libraries(test_magnetic_field_sensor
    controller_interface
    hardware_interface::hardware_interface
    ${sensor_msgs_TARGETS}
  )

  ament_add_gmock(test_pose_sensor test/test_pose_sensor.cpp)
  target_link_libraries(test_pose_sensor
    controller_interface
    hardware_interface::hardware_interface
    ${geometry_msgs_TARGETS}
  )

  ament_add_gmock(test_gps_sensor test/test_gps_sensor.cpp)
  target_link_libraries(test_gps_sensor
    controller_interface
    hardware_interface::hardware_interface
    ${sensor_msgs_TARGETS}
  )

  ament_add_gmock(test_range_sensor test/test_range_sensor.cpp)
  target_link_libraries(test_range_sensor
    controller_interface
    hardware_interface::hardware_interface
    ${sensor_msgs_TARGETS}
  )

  # Semantic component command interface tests

  ament_add_gmock(test_semantic_component_command_interface
    test/test_semantic_component_command_interface.cpp
  )
  target_link_libraries(test_semantic_component_command_interface
    controller_interface
    hardware_interface::hardware_interface
    ${geometry_msgs_TARGETS}
  )

  ament_add_gmock(test_led_rgb_device test/test_led_rgb_device.cpp)
  target_link_libraries(test_led_rgb_device
    controller_interface
    hardware_interface::hardware_interface
    ${std_msgs_TARGETS}
  )

  ament_add_gmock(test_controller_tf_prefix test/test_controller_tf_prefix.cpp)
  target_link_libraries(test_controller_tf_prefix
    controller_interface
  )

  ament_add_gmock(test_test_utils test/test_test_utils.cpp)
  target_link_libraries(test_test_utils
    controller_interface
  )
endif()

install(
  DIRECTORY include/
  DESTINATION include/controller_interface
)
install(TARGETS controller_interface controller_interface_parameters
  EXPORT export_controller_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_controller_interface HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
# message packages used only by the header-only semantic_components
ament_export_dependencies(geometry_msgs sensor_msgs std_msgs)
ament_package()
ament_generate_version_header(${PROJECT_NAME})
