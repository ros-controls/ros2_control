// Copyright (c) 2021 PickNik, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Denis Stogl

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gmock/gmock.h"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "hardware_interface/types/lifecycle_state_names.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "mock_components/generic_system.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

namespace
{
const auto TIME = rclcpp::Time(0);
const auto PERIOD_SEC = 0.1;                                     // 0.1 seconds for easier math
const auto PERIOD = rclcpp::Duration::from_seconds(PERIOD_SEC);  // 0.1 seconds for easier math
const auto COMPARE_DELTA = 0.0001;
}  // namespace

class TestGenericSystem : public ::testing::Test
{
public:
  void test_generic_system_with_mimic_joint(std::string & urdf, const std::string & component_name);
  void test_generic_system_with_mock_sensor_commands(
    std::string & urdf, const std::string & component_name);
  void test_generic_system_with_mock_gpio_commands(
    std::string & urdf, const std::string & component_name, const bool data_type_bool = false);

protected:
  void SetUp() override
  {
    hw_sys_2dof_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position">
        <param name="initial_value">1.57</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <state_interface name="position">
        <param name="initial_value">0.7854</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_asymmetric_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="velocity">
        <param name="initial_value">1.57</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="acceleration"/>
      <state_interface name="position">
        <param name="initial_value">0.7854</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_standard_interfaces_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group</group>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_with_gpio_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group</group>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">1.55</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.1</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">0.65</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.2</param>
      </state_interface>
    </joint>
    <gpio name="voltage_output">
      <command_interface name="voltage"/>
      <state_interface name="voltage">
        <param name="initial_value">0.5</param>
      </state_interface>
    </gpio>
  </ros2_control>
)";

    hw_sys_2dof_with_sensor_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <sensor name="tcp_force_sensor">
      <state_interface name="fx"/>
      <state_interface name="fy"/>
      <state_interface name="tx"/>
      <state_interface name="ty"/>
      <param name="frame_id">kuka_tcp</param>
    </sensor>
  </ros2_control>
)";

    hw_sys_2dof_with_sensor_mock_command_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="mock_sensor_commands">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <sensor name="tcp_force_sensor">
      <state_interface name="fx"/>
      <state_interface name="fy"/>
      <state_interface name="tx"/>
      <state_interface name="ty"/>
      <param name="frame_id">kuka_tcp</param>
    </sensor>
  </ros2_control>
)";

    hw_sys_2dof_with_sensor_mock_command_True_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="mock_sensor_commands">True</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <sensor name="tcp_force_sensor">
      <state_interface name="fx"/>
      <state_interface name="fy"/>
      <state_interface name="tx"/>
      <state_interface name="ty"/>
      <param name="frame_id">kuka_tcp</param>
    </sensor>
  </ros2_control>
)";

    hw_sys_2dof_with_mimic_joint_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">1.57</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint2" mimic="true">
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_standard_interfaces_with_offset_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="position_state_following_offset">-3</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_missing_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group</group>
      <param name="position_state_following_offset">-3</param>
      <param name="custom_interface_with_following_offset">actual_position</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="position_state_following_offset">-3</param>
      <param name="custom_interface_with_following_offset">actual_position</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
      <state_interface name="actual_position"/>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
      <state_interface name="actual_position"/>
    </joint>
  </ros2_control>
)";

    valid_urdf_ros2_control_system_robot_with_gpio_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group</group>
      <param name="example_param_write_for_sec">2</param>
      <param name="example_param_read_for_sec">2</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <gpio name="flange_analog_IOs">
      <command_interface name="analog_output1" data_type="double"/>
      <state_interface name="analog_output1"/>
      <state_interface name="analog_input1"/>
      <state_interface name="analog_input2"/>
    </gpio>
    <gpio name="flange_vacuum">
      <command_interface name="vacuum"/>
      <state_interface name="vacuum" data_type="double"/>
    </gpio>
  </ros2_control>
)";

    valid_urdf_ros2_control_system_robot_with_gpio_mock_command_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="mock_gpio_commands">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <gpio name="flange_analog_IOs">
      <command_interface name="analog_output1" data_type="double"/>
      <state_interface name="analog_output1"/>
      <state_interface name="analog_input1"/>
      <state_interface name="analog_input2"/>
    </gpio>
    <gpio name="flange_vacuum">
      <command_interface name="vacuum"/>
      <state_interface name="vacuum" data_type="double"/>
    </gpio>
  </ros2_control>
)";

    valid_urdf_ros2_control_system_robot_with_gpio_bool_mock_command_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="mock_gpio_commands">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <gpio name="flange_analog_IOs">
      <command_interface name="analog_output1" data_type="double"/>
      <state_interface name="analog_output1"/>
      <state_interface name="analog_input1"/>
      <state_interface name="analog_input2"/>
    </gpio>
    <gpio name="flange_vacuum">
      <command_interface name="vacuum" data_type="bool"/>
      <state_interface name="vacuum" data_type="bool"/>
    </gpio>
  </ros2_control>
)";

    valid_urdf_ros2_control_system_robot_with_gpio_mock_command_True_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="mock_gpio_commands">True</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity">
        <param name="initial_value">0.0</param>
      </state_interface>
    </joint>
    <gpio name="flange_analog_IOs">
      <command_interface name="analog_output1" data_type="double"/>
      <state_interface name="analog_output1"/>
      <state_interface name="analog_input1"/>
      <state_interface name="analog_input2"/>
    </gpio>
    <gpio name="flange_vacuum">
      <command_interface name="vacuum"/>
      <state_interface name="vacuum" data_type="double"/>
    </gpio>
  </ros2_control>
)";

    sensor_with_initial_value_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
    </hardware>
    <sensor name="force_sensor">
      <state_interface name="force.x">
        <param name="initial_value">0.0</param>
      </state_interface>
      <state_interface name="force.y">
        <param name="initial_value">0.0</param>
      </state_interface>
      <state_interface name="force.z">
        <param name="initial_value">0.0</param>
      </state_interface>
    </sensor>
  </ros2_control>
)";

    gpio_with_initial_value_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
    </hardware>
    <gpio name="sample_io">
      <state_interface name="output_1">
        <param name="initial_value">1</param>
      </state_interface>
    </gpio>
  </ros2_control>
)";

    // joint 1: position & velocity & effort control
    // joint 2: velocity & acceleration control
    hw_sys_2dof_calc_dyn_standard_interfaces_with_different_control_modes_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="calculate_dynamics">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <command_interface name="effort"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity"/>
      <state_interface name="acceleration"/>
    </joint>
    <joint name="joint2">
      <command_interface name="velocity"/>
      <command_interface name="acceleration"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity"/>
      <state_interface name="acceleration"/>
    </joint>
    <gpio name="flange_vacuum">
      <command_interface name="vacuum"/>
      <state_interface name="vacuum" data_type="double"/>
    </gpio>
  </ros2_control>
)";

    hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="calculate_dynamics">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_w_offset_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="position_state_following_offset">-3</param>
      <param name="calculate_dynamics">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="calculate_dynamics">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_w_offset_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="position_state_following_offset">-3</param>
      <param name="calculate_dynamics">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
    </joint>
    <joint name="joint2">
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
    </joint>
  </ros2_control>
)";

    hw_sys_3dof_calc_dyn_standard_interfaces_with_different_control_modes_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="calculate_dynamics">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity"/>
      <state_interface name="acceleration"/>
    </joint>
    <joint name="joint2">
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity"/>
      <state_interface name="acceleration"/>
    </joint>
    <joint name="joint3">
      <command_interface name="acceleration"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity"/>
      <state_interface name="acceleration"/>
    </joint>
    <gpio name="flange_vacuum">
      <command_interface name="vacuum"/>
      <state_interface name="vacuum" data_type="double"/>
    </gpio>
  </ros2_control>
)";

    disabled_commands_ =
      R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="disable_commands">True</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_standard_interfaces_with_same_hardware_group_ =
      R"(
  <ros2_control name="MockHardwareSystem1" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group</group>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
  <ros2_control name="MockHardwareSystem2" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group</group>
    </hardware>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
)";

    hw_sys_2dof_standard_interfaces_with_two_diff_hw_groups_ =
      R"(
  <ros2_control name="MockHardwareSystem1" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group 1</group>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
  <ros2_control name="MockHardwareSystem2" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <group>Hardware Group 2</group>
    </hardware>
    <joint name="joint2">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
)";

    INITIALIZE_ROS2_CONTROL_INTROSPECTION_REGISTRY(
      node_, hardware_interface::DEFAULT_INTROSPECTION_TOPIC,
      hardware_interface::DEFAULT_REGISTRY_KEY);
  }

  void TearDown() override { node_.reset(); }

  std::string hw_sys_2dof_;
  std::string hw_sys_2dof_asymmetric_;
  std::string hw_sys_2dof_standard_interfaces_;
  std::string hw_sys_2dof_with_gpio_;
  std::string hw_sys_2dof_with_sensor_;
  std::string hw_sys_2dof_with_sensor_mock_command_;
  std::string hw_sys_2dof_with_sensor_mock_command_True_;
  std::string hw_sys_2dof_with_mimic_joint_;
  std::string hw_sys_2dof_standard_interfaces_with_offset_;
  std::string hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_;
  std::string hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_missing_;
  std::string valid_urdf_ros2_control_system_robot_with_gpio_;
  std::string valid_urdf_ros2_control_system_robot_with_gpio_mock_command_;
  std::string valid_urdf_ros2_control_system_robot_with_gpio_bool_mock_command_;
  std::string valid_urdf_ros2_control_system_robot_with_gpio_mock_command_True_;
  std::string sensor_with_initial_value_;
  std::string gpio_with_initial_value_;
  std::string hw_sys_2dof_calc_dyn_standard_interfaces_with_different_control_modes_;
  std::string hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_;
  std::string hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_w_offset_;
  std::string hw_sys_2dof_standard_interfaces_with_velocity_control_mode_;
  std::string hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_;
  std::string hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_w_offset_;
  std::string hw_sys_3dof_calc_dyn_standard_interfaces_with_different_control_modes_;
  std::string disabled_commands_;
  std::string hw_sys_2dof_standard_interfaces_with_same_hardware_group_;
  std::string hw_sys_2dof_standard_interfaces_with_two_diff_hw_groups_;
  rclcpp::Node::SharedPtr node_ = std::make_shared<rclcpp::Node>("TestGenericSystem");
};

// Forward declaration
namespace hardware_interface
{
class ResourceStorage;
}

class TestableResourceManager : public hardware_interface::ResourceManager
{
public:
  explicit TestableResourceManager(rclcpp::Node::SharedPtr node)
  : hardware_interface::ResourceManager(
      node->get_node_clock_interface(), node->get_node_logging_interface())
  {
  }

  explicit TestableResourceManager(
    rclcpp::Node::SharedPtr node, const std::string & urdf, bool activate_all = false,
    unsigned int cm_update_rate = 100)
  : hardware_interface::ResourceManager(
      urdf, node->get_node_clock_interface(), node->get_node_logging_interface(), activate_all,
      cm_update_rate)
  {
  }
};

void set_components_state(
  TestableResourceManager & rm, const std::vector<std::string> & components, const uint8_t state_id,
  const std::string & state_name)
{
  for (const auto & component : components)
  {
    rclcpp_lifecycle::State state(state_id, state_name);
    rm.set_component_state(component, state);
  }
}

auto configure_components = [](
                              TestableResourceManager & rm,
                              const std::vector<std::string> & components = {"GenericSystem2dof"})
{
  set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
};

auto activate_components = [](
                             TestableResourceManager & rm,
                             const std::vector<std::string> & components = {"GenericSystem2dof"})
{
  set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    hardware_interface::lifecycle_state_names::ACTIVE);
};

auto deactivate_components = [](
                               TestableResourceManager & rm,
                               const std::vector<std::string> & components = {"GenericSystem2dof"})
{
  set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
};

TEST_F(TestGenericSystem, load_generic_system_2dof)
{
  auto urdf =
    ros2_control_test_assets::urdf_head + hw_sys_2dof_ + ros2_control_test_assets::urdf_tail;
  ASSERT_NO_THROW(TestableResourceManager rm(node_, urdf));
}

// Test inspired by hardware_interface/test_resource_manager.cpp
TEST_F(TestGenericSystem, generic_system_2dof_symmetric_interfaces)
{
  auto urdf =
    ros2_control_test_assets::urdf_head + hw_sys_2dof_ + ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(2u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");

  ASSERT_EQ(1.57, j1p_s.get_optional().value());
  ASSERT_EQ(0.7854, j2p_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));
}

// Test inspired by hardware_interface/test_resource_manager.cpp
TEST_F(TestGenericSystem, generic_system_2dof_asymmetric_interfaces)
{
  auto urdf = ros2_control_test_assets::urdf_head + hw_sys_2dof_asymmetric_ +
              ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(2u, rm.state_interface_keys().size());
  EXPECT_FALSE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_FALSE(rm.state_interface_exists("joint1/acceleration"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_FALSE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_FALSE(rm.state_interface_exists("joint2/acceleration"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_FALSE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_FALSE(rm.command_interface_exists("joint1/acceleration"));
  EXPECT_FALSE(rm.command_interface_exists("joint2/position"));
  EXPECT_FALSE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/acceleration"));

  // Check initial values
  ASSERT_ANY_THROW(rm.claim_state_interface("joint1/position"));
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  ASSERT_ANY_THROW(rm.claim_state_interface("joint1/acceleration"));
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  ASSERT_ANY_THROW(rm.claim_state_interface("joint2/velocity"));
  ASSERT_ANY_THROW(rm.claim_state_interface("joint2/acceleration"));

  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  ASSERT_ANY_THROW(rm.claim_command_interface("joint1/velocity"));
  ASSERT_ANY_THROW(rm.claim_command_interface("joint1/acceleration"));
  ASSERT_ANY_THROW(rm.claim_command_interface("joint2/position"));
  ASSERT_ANY_THROW(rm.claim_command_interface("joint2/position"));
  hardware_interface::LoanedCommandInterface j2a_c =
    rm.claim_command_interface("joint2/acceleration");

  ASSERT_EQ(1.57, j1v_s.get_optional().value());
  ASSERT_EQ(0.7854, j2p_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2a_c.get_optional().value()));
}

void generic_system_functional_test(
  const std::string & urdf, const std::string component_name = "GenericSystem2dof",
  const double offset = 0)
{
  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_generic_system");
  TestableResourceManager rm(node, urdf);
  // check is hardware is configured
  auto status_map = rm.get_components_status();
  ASSERT_EQ(
    status_map[component_name].state.label(),
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  EXPECT_EQ(status_map[component_name].rw_rate, 100u);
  configure_components(rm, {component_name});
  status_map = rm.get_components_status();
  ASSERT_EQ(
    status_map[component_name].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
  EXPECT_EQ(status_map[component_name].rw_rate, 100u);
  activate_components(rm, {component_name});
  status_map = rm.get_components_status();
  ASSERT_EQ(
    status_map[component_name].state.label(), hardware_interface::lifecycle_state_names::ACTIVE);
  EXPECT_EQ(status_map[component_name].rw_rate, 100u);

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j2v_c = rm.claim_command_interface("joint2/velocity");

  EXPECT_EQ(3.45 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78 + offset, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(j1p_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j1v_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j2p_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j2v_c.get_optional().value()));

  // read() does not change values until commands are set (i.e, isfinite())
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78 + offset, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(j1p_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j1v_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j2p_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j2v_c.get_optional().value()));

  // write() does not change values until commands are set (i.e, isfinite())
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78 + offset, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(j1p_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j1v_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j2p_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(j2v_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j1v_c.set_value(0.22));
  ASSERT_TRUE(j2p_c.set_value(0.33));
  ASSERT_TRUE(j2v_c.set_value(0.44));

  // State values should not be changed
  EXPECT_EQ(3.45 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78 + offset, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());
  EXPECT_EQ(0.22, j1v_c.get_optional().value());
  EXPECT_EQ(0.33, j2p_c.get_optional().value());
  EXPECT_EQ(0.44, j2v_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78 + offset, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());
  EXPECT_EQ(0.22, j1v_c.get_optional().value());
  EXPECT_EQ(0.33, j2p_c.get_optional().value());
  EXPECT_EQ(0.44, j2v_c.get_optional().value());

  // read() mirrors commands + offset to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(0.11 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(0.22, j1v_s.get_optional().value());
  EXPECT_EQ(0.33 + offset, j2p_s.get_optional().value());
  EXPECT_EQ(0.44, j2v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());
  EXPECT_EQ(0.22, j1v_c.get_optional().value());
  EXPECT_EQ(0.33, j2p_c.get_optional().value());
  EXPECT_EQ(0.44, j2v_c.get_optional().value());

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.55));
  ASSERT_TRUE(j1v_c.set_value(0.66));
  ASSERT_TRUE(j2p_c.set_value(0.77));
  ASSERT_TRUE(j2v_c.set_value(0.88));

  // state values should not be changed
  EXPECT_EQ(0.11 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(0.22, j1v_s.get_optional().value());
  EXPECT_EQ(0.33 + offset, j2p_s.get_optional().value());
  EXPECT_EQ(0.44, j2v_s.get_optional().value());
  EXPECT_EQ(0.55, j1p_c.get_optional().value());
  EXPECT_EQ(0.66, j1v_c.get_optional().value());
  EXPECT_EQ(0.77, j2p_c.get_optional().value());
  EXPECT_EQ(0.88, j2v_c.get_optional().value());

  deactivate_components(rm, {component_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[component_name].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
}

void generic_system_error_group_test(
  const std::string & urdf, const std::string component_prefix, bool validate_same_group)
{
  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("test_generic_system");
  TestableResourceManager rm(node, urdf, false, 200u);
  const std::string component1 = component_prefix + "1";
  const std::string component2 = component_prefix + "2";
  // check is hardware is configured
  auto status_map = rm.get_components_status();
  for (auto component : {component1, component2})
  {
    ASSERT_EQ(
      status_map[component].state.label(), hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(status_map[component].rw_rate, 200u);
    configure_components(rm, {component});
    status_map = rm.get_components_status();
    ASSERT_EQ(
      status_map[component].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(status_map[component].rw_rate, 200u);
    activate_components(rm, {component});
    status_map = rm.get_components_status();
    ASSERT_EQ(
      status_map[component].state.label(), hardware_interface::lifecycle_state_names::ACTIVE);
    EXPECT_EQ(status_map[component].rw_rate, 200u);
  }

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j2v_c = rm.claim_command_interface("joint2/velocity");

  // State interfaces without initial value are set to zero
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j1v_c.set_value(0.22));
  ASSERT_TRUE(j2p_c.set_value(0.33));
  ASSERT_TRUE(j2v_c.set_value(0.44));

  // State values should not be changed
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());
  EXPECT_EQ(0.22, j1v_c.get_optional().value());
  EXPECT_EQ(0.33, j2p_c.get_optional().value());
  EXPECT_EQ(0.44, j2v_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());
  EXPECT_EQ(0.22, j1v_c.get_optional().value());
  EXPECT_EQ(0.33, j2p_c.get_optional().value());
  EXPECT_EQ(0.44, j2v_c.get_optional().value());

  // read() mirrors commands to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(0.11, j1p_s.get_optional().value());
  EXPECT_EQ(0.22, j1v_s.get_optional().value());
  EXPECT_EQ(0.33, j2p_s.get_optional().value());
  EXPECT_EQ(0.44, j2v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());
  EXPECT_EQ(0.22, j1v_c.get_optional().value());
  EXPECT_EQ(0.33, j2p_c.get_optional().value());
  EXPECT_EQ(0.44, j2v_c.get_optional().value());

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.55));
  ASSERT_TRUE(j1v_c.set_value(0.66));
  ASSERT_TRUE(j2p_c.set_value(0.77));
  ASSERT_TRUE(j2v_c.set_value(0.88));

  // state values should not be changed
  EXPECT_EQ(0.11, j1p_s.get_optional().value());
  EXPECT_EQ(0.22, j1v_s.get_optional().value());
  EXPECT_EQ(0.33, j2p_s.get_optional().value());
  EXPECT_EQ(0.44, j2v_s.get_optional().value());
  EXPECT_EQ(0.55, j1p_c.get_optional().value());
  EXPECT_EQ(0.66, j1v_c.get_optional().value());
  EXPECT_EQ(0.77, j2p_c.get_optional().value());
  EXPECT_EQ(0.88, j2v_c.get_optional().value());

  // Error testing
  ASSERT_TRUE(j1p_c.set_value(std::numeric_limits<double>::infinity()));
  ASSERT_TRUE(j1v_c.set_value(std::numeric_limits<double>::infinity()));
  // read() should now bring error in the first component
  auto read_result = rm.read(TIME, PERIOD);
  EXPECT_EQ(read_result.result, hardware_interface::return_type::ERROR);
  if (validate_same_group)
  {
    // If they belong to the same group, show the error in all hardware components of same group
    EXPECT_THAT(read_result.failed_hardware_names, ::testing::ElementsAre(component1, component2));
  }
  else
  {
    // If they don't belong to the same group, show the error in only that hardware component
    EXPECT_THAT(read_result.failed_hardware_names, ::testing::ElementsAre(component1));
  }

  // Check initial values
  ASSERT_FALSE(rm.state_interface_is_available("joint1/position"));
  ASSERT_FALSE(rm.state_interface_is_available("joint1/velocity"));
  ASSERT_FALSE(rm.command_interface_is_available("joint1/position"));
  ASSERT_FALSE(rm.command_interface_is_available("joint1/velocity"));

  if (validate_same_group)
  {
    ASSERT_FALSE(rm.state_interface_is_available("joint2/position"));
    ASSERT_FALSE(rm.state_interface_is_available("joint2/velocity"));
    ASSERT_FALSE(rm.command_interface_is_available("joint2/position"));
    ASSERT_FALSE(rm.command_interface_is_available("joint2/velocity"));
  }
  else
  {
    ASSERT_TRUE(rm.state_interface_is_available("joint2/position"));
    ASSERT_TRUE(rm.state_interface_is_available("joint2/velocity"));
    ASSERT_TRUE(rm.command_interface_is_available("joint2/position"));
    ASSERT_TRUE(rm.command_interface_is_available("joint2/velocity"));
  }

  // Error should be recoverable only after reactivating the hardware component
  ASSERT_TRUE(j1p_c.set_value(0.0));
  ASSERT_TRUE(j1v_c.set_value(0.0));
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::ERROR);

  // Now it should be recoverable
  deactivate_components(rm, {component1});
  activate_components(rm, {component1});
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);

  deactivate_components(rm, {component1, component2});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[component1].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
  EXPECT_EQ(
    status_map[component2].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
}

TEST_F(TestGenericSystem, generic_system_2dof_functionality)
{
  auto urdf = ros2_control_test_assets::urdf_head + hw_sys_2dof_standard_interfaces_ +
              ros2_control_test_assets::urdf_tail;

  generic_system_functional_test(urdf, {"MockHardwareSystem"});
}

TEST_F(TestGenericSystem, generic_system_2dof_error_propagation_different_group)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_standard_interfaces_with_two_diff_hw_groups_ +
              ros2_control_test_assets::urdf_tail;

  generic_system_error_group_test(urdf, {"MockHardwareSystem"}, false);
}

TEST_F(TestGenericSystem, generic_system_2dof_error_propagation_same_group)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_standard_interfaces_with_same_hardware_group_ +
              ros2_control_test_assets::urdf_tail;

  generic_system_error_group_test(urdf, {"MockHardwareSystem"}, true);
}

TEST_F(TestGenericSystem, generic_system_2dof_other_interfaces)
{
  auto urdf = ros2_control_test_assets::urdf_head + hw_sys_2dof_with_gpio_ +
              ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(5u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("voltage_output/voltage"));

  ASSERT_EQ(5u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("voltage_output/voltage"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedStateInterface vo_s =
    rm.claim_state_interface("voltage_output/voltage");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");
  hardware_interface::LoanedCommandInterface vo_c =
    rm.claim_command_interface("voltage_output/voltage");

  ASSERT_EQ(1.55, j1p_s.get_optional().value());
  ASSERT_EQ(0.1, j1v_s.get_optional().value());
  ASSERT_EQ(0.65, j2p_s.get_optional().value());
  ASSERT_EQ(0.2, j2v_s.get_optional().value());
  ASSERT_EQ(0.5, vo_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(vo_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j2p_c.set_value(0.33));
  ASSERT_TRUE(vo_c.set_value(0.99));

  // State values should not be changed
  ASSERT_EQ(1.55, j1p_s.get_optional().value());
  ASSERT_EQ(0.1, j1v_s.get_optional().value());
  ASSERT_EQ(0.65, j2p_s.get_optional().value());
  ASSERT_EQ(0.2, j2v_s.get_optional().value());
  ASSERT_EQ(0.5, vo_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(0.99, vo_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(1.55, j1p_s.get_optional().value());
  ASSERT_EQ(0.1, j1v_s.get_optional().value());
  ASSERT_EQ(0.65, j2p_s.get_optional().value());
  ASSERT_EQ(0.2, j2v_s.get_optional().value());
  ASSERT_EQ(0.5, vo_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(0.99, vo_c.get_optional().value());

  // read() mirrors commands to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(0.11, j1p_s.get_optional().value());
  ASSERT_EQ(0.1, j1v_s.get_optional().value());
  ASSERT_EQ(0.33, j2p_s.get_optional().value());
  ASSERT_EQ(0.99, vo_s.get_optional().value());
  ASSERT_EQ(0.2, j2v_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(0.99, vo_c.get_optional().value());
}

TEST_F(TestGenericSystem, generic_system_2dof_sensor)
{
  auto urdf = ros2_control_test_assets::urdf_head + hw_sys_2dof_with_sensor_ +
              ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(8u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/fx"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/fy"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/tx"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/ty"));

  ASSERT_EQ(4u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_FALSE(rm.command_interface_exists("tcp_force_sensor/fx"));
  EXPECT_FALSE(rm.command_interface_exists("tcp_force_sensor/fy"));
  EXPECT_FALSE(rm.command_interface_exists("tcp_force_sensor/tx"));
  EXPECT_FALSE(rm.command_interface_exists("tcp_force_sensor/ty"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedStateInterface sfx_s = rm.claim_state_interface("tcp_force_sensor/fx");
  hardware_interface::LoanedStateInterface sfy_s = rm.claim_state_interface("tcp_force_sensor/fy");
  hardware_interface::LoanedStateInterface stx_s = rm.claim_state_interface("tcp_force_sensor/tx");
  hardware_interface::LoanedStateInterface sty_s = rm.claim_state_interface("tcp_force_sensor/ty");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");
  EXPECT_ANY_THROW(rm.claim_command_interface("tcp_force_sensor/fx"));
  EXPECT_ANY_THROW(rm.claim_command_interface("tcp_force_sensor/fy"));
  EXPECT_ANY_THROW(rm.claim_command_interface("tcp_force_sensor/tx"));
  EXPECT_ANY_THROW(rm.claim_command_interface("tcp_force_sensor/ty"));

  // State interfaces without initial value are set to nan
  EXPECT_EQ(0.0, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(sfx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_s.get_optional().value()));
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j2p_c.set_value(0.33));

  // State values should not be changed
  EXPECT_EQ(0.0, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(sfx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_s.get_optional().value()));
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(0.0, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(sfx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_s.get_optional().value()));
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());

  // read() mirrors commands to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(0.11, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  ASSERT_EQ(0.33, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(sfx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_s.get_optional().value()));
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
}

void TestGenericSystem::test_generic_system_with_mock_sensor_commands(
  std::string & urdf, const std::string & component_name)
{
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {component_name});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(8u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/fx"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/fy"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/tx"));
  EXPECT_TRUE(rm.state_interface_exists("tcp_force_sensor/ty"));

  ASSERT_EQ(8u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("tcp_force_sensor/fx"));
  EXPECT_TRUE(rm.command_interface_exists("tcp_force_sensor/fy"));
  EXPECT_TRUE(rm.command_interface_exists("tcp_force_sensor/tx"));
  EXPECT_TRUE(rm.command_interface_exists("tcp_force_sensor/ty"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedStateInterface sfx_s = rm.claim_state_interface("tcp_force_sensor/fx");
  hardware_interface::LoanedStateInterface sfy_s = rm.claim_state_interface("tcp_force_sensor/fy");
  hardware_interface::LoanedStateInterface stx_s = rm.claim_state_interface("tcp_force_sensor/tx");
  hardware_interface::LoanedStateInterface sty_s = rm.claim_state_interface("tcp_force_sensor/ty");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");
  hardware_interface::LoanedCommandInterface sfx_c =
    rm.claim_command_interface("tcp_force_sensor/fx");
  hardware_interface::LoanedCommandInterface sfy_c =
    rm.claim_command_interface("tcp_force_sensor/fy");
  hardware_interface::LoanedCommandInterface stx_c =
    rm.claim_command_interface("tcp_force_sensor/tx");
  hardware_interface::LoanedCommandInterface sty_c =
    rm.claim_command_interface("tcp_force_sensor/ty");

  // State interfaces without initial value are set to nan, except for joint interfaces
  EXPECT_EQ(0.0, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(sfx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_s.get_optional().value()));
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfx_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j2p_c.set_value(0.33));
  ASSERT_TRUE(sfx_c.set_value(1.11));
  ASSERT_TRUE(sfy_c.set_value(2.22));
  ASSERT_TRUE(stx_c.set_value(3.33));
  ASSERT_TRUE(sty_c.set_value(4.44));

  // State values should not be changed
  EXPECT_EQ(0.0, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(sfx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_s.get_optional().value()));
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(1.11, sfx_c.get_optional().value());
  ASSERT_EQ(2.22, sfy_c.get_optional().value());
  ASSERT_EQ(3.33, stx_c.get_optional().value());
  ASSERT_EQ(4.44, sty_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(0.0, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(sfx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sfy_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(stx_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(sty_s.get_optional().value()));
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(1.11, sfx_c.get_optional().value());
  ASSERT_EQ(2.22, sfy_c.get_optional().value());
  ASSERT_EQ(3.33, stx_c.get_optional().value());
  ASSERT_EQ(4.44, sty_c.get_optional().value());

  // read() mirrors commands to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(0.11, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  ASSERT_EQ(0.33, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_EQ(1.11, sfx_s.get_optional().value());
  ASSERT_EQ(2.22, sfy_s.get_optional().value());
  ASSERT_EQ(3.33, stx_s.get_optional().value());
  ASSERT_EQ(4.44, sty_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(1.11, sfx_c.get_optional().value());
  ASSERT_EQ(2.22, sfy_c.get_optional().value());
  ASSERT_EQ(3.33, stx_c.get_optional().value());
  ASSERT_EQ(4.44, sty_c.get_optional().value());
}

TEST_F(TestGenericSystem, generic_system_2dof_sensor_mock_command)
{
  auto urdf = ros2_control_test_assets::urdf_head + hw_sys_2dof_with_sensor_mock_command_ +
              ros2_control_test_assets::urdf_tail;

  test_generic_system_with_mock_sensor_commands(urdf, "MockHardwareSystem");
}

TEST_F(TestGenericSystem, generic_system_2dof_sensor_mock_command_True)
{
  auto urdf = ros2_control_test_assets::urdf_head + hw_sys_2dof_with_sensor_mock_command_True_ +
              ros2_control_test_assets::urdf_tail;

  test_generic_system_with_mock_sensor_commands(urdf, "MockHardwareSystem");
}

void TestGenericSystem::test_generic_system_with_mimic_joint(
  std::string & urdf, const std::string & component_name)
{
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {component_name});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(4u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");

  // State interfaces without initial value are set to zero
  EXPECT_EQ(1.57, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j1v_c.set_value(0.05));

  // State values should not be changed
  ASSERT_EQ(1.57, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.05, j1v_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(1.57, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.05, j1v_c.get_optional().value());

  // read() mirrors commands to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(0.11, j1p_s.get_optional().value());
  ASSERT_EQ(0.05, j1v_s.get_optional().value());
  ASSERT_EQ(-0.22, j2p_s.get_optional().value());
  ASSERT_EQ(-0.1, j2v_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.05, j1v_c.get_optional().value());
}

TEST_F(TestGenericSystem, hw_sys_2dof_with_mimic_joint)
{
  auto urdf = ros2_control_test_assets::urdf_head_mimic + hw_sys_2dof_with_mimic_joint_ +
              ros2_control_test_assets::urdf_tail;

  test_generic_system_with_mimic_joint(urdf, "MockHardwareSystem");
}

TEST_F(TestGenericSystem, generic_system_2dof_functionality_with_offset)
{
  auto urdf = ros2_control_test_assets::urdf_head + hw_sys_2dof_standard_interfaces_with_offset_ +
              ros2_control_test_assets::urdf_tail;

  generic_system_functional_test(urdf, "MockHardwareSystem", -3);
}

TEST_F(TestGenericSystem, generic_system_2dof_functionality_with_offset_custom_interface_missing)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_missing_ +
              ros2_control_test_assets::urdf_tail;

  // custom interface is missing so offset will not be applied
  generic_system_functional_test(urdf, "MockHardwareSystem", 0.0);
}

TEST_F(TestGenericSystem, generic_system_2dof_functionality_with_offset_custom_interface)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_ +
              ros2_control_test_assets::urdf_tail;

  const double offset = -3;

  TestableResourceManager rm(node_, urdf);

  const std::string hardware_name = "MockHardwareSystem";

  // check is hardware is configured
  auto status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[hardware_name].state.label(),
    hardware_interface::lifecycle_state_names::UNCONFIGURED);

  configure_components(rm, {hardware_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[hardware_name].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
  activate_components(rm, {hardware_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[hardware_name].state.label(), hardware_interface::lifecycle_state_names::ACTIVE);

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j2v_c = rm.claim_command_interface("joint2/velocity");

  // set default value of custom state interfaces to anything first
  hardware_interface::LoanedStateInterface c_j1p_s =
    rm.claim_state_interface("joint1/actual_position");
  hardware_interface::LoanedStateInterface c_j2p_s =
    rm.claim_state_interface("joint2/actual_position");

  ASSERT_EQ(3.45, j1p_s.get_optional().value());
  ASSERT_EQ(0.0, j1v_s.get_optional().value());
  ASSERT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j1v_c.set_value(0.22));
  ASSERT_TRUE(j2p_c.set_value(0.33));
  ASSERT_TRUE(j2v_c.set_value(0.44));

  // State values should not be changed
  ASSERT_EQ(3.45, j1p_s.get_optional().value());
  ASSERT_EQ(0.0, j1v_s.get_optional().value());
  ASSERT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.22, j1v_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(0.44, j2v_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(3.45, j1p_s.get_optional().value());
  ASSERT_EQ(0.0, j1v_s.get_optional().value());
  ASSERT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_EQ(0.0, j2v_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.22, j1v_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(0.44, j2v_c.get_optional().value());

  // read() mirrors commands + offset to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(0.11, j1p_s.get_optional().value());
  ASSERT_EQ(0.11 + offset, c_j1p_s.get_optional().value());
  ASSERT_EQ(0.22, j1v_s.get_optional().value());
  ASSERT_EQ(0.33, j2p_s.get_optional().value());
  ASSERT_EQ(0.33 + offset, c_j2p_s.get_optional().value());
  ASSERT_EQ(0.44, j2v_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(0.22, j1v_c.get_optional().value());
  ASSERT_EQ(0.33, j2p_c.get_optional().value());
  ASSERT_EQ(0.44, j2v_c.get_optional().value());

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.55));
  ASSERT_TRUE(j1v_c.set_value(0.66));
  ASSERT_TRUE(j2p_c.set_value(0.77));
  ASSERT_TRUE(j2v_c.set_value(0.88));

  // state values should not be changed
  ASSERT_EQ(0.11, j1p_s.get_optional().value());
  ASSERT_EQ(0.11 + offset, c_j1p_s.get_optional().value());
  ASSERT_EQ(0.22, j1v_s.get_optional().value());
  ASSERT_EQ(0.33, j2p_s.get_optional().value());
  ASSERT_EQ(0.33 + offset, c_j2p_s.get_optional().value());
  ASSERT_EQ(0.44, j2v_s.get_optional().value());
  ASSERT_EQ(0.55, j1p_c.get_optional().value());
  ASSERT_EQ(0.66, j1v_c.get_optional().value());
  ASSERT_EQ(0.77, j2p_c.get_optional().value());
  ASSERT_EQ(0.88, j2v_c.get_optional().value());

  deactivate_components(rm, {hardware_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[hardware_name].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
}

TEST_F(TestGenericSystem, valid_urdf_ros2_control_system_robot_with_gpio)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              valid_urdf_ros2_control_system_robot_with_gpio_ + ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);

  const std::string hardware_name = "MockHardwareSystem";

  // check is hardware is started
  auto status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[hardware_name].state.label(),
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  configure_components(rm, {hardware_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[hardware_name].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
  activate_components(rm, {hardware_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[hardware_name].state.label(), hardware_interface::lifecycle_state_names::ACTIVE);

  ASSERT_EQ(8u, rm.state_interface_keys().size());
  ASSERT_EQ(6u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("flange_analog_IOs/analog_output1"));
  EXPECT_TRUE(rm.state_interface_exists("flange_analog_IOs/analog_input1"));
  EXPECT_TRUE(rm.state_interface_exists("flange_analog_IOs/analog_input2"));
  EXPECT_TRUE(rm.state_interface_exists("flange_vacuum/vacuum"));

  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("flange_analog_IOs/analog_output1"));
  EXPECT_TRUE(rm.command_interface_exists("flange_vacuum/vacuum"));

  // Check initial values
  hardware_interface::LoanedStateInterface gpio1_a_o1_s =
    rm.claim_state_interface("flange_analog_IOs/analog_output1");
  hardware_interface::LoanedStateInterface gpio1_a_i1_s =
    rm.claim_state_interface("flange_analog_IOs/analog_input1");
  hardware_interface::LoanedStateInterface gpio1_a_o2_s =
    rm.claim_state_interface("flange_analog_IOs/analog_input2");
  hardware_interface::LoanedStateInterface gpio2_vac_s =
    rm.claim_state_interface("flange_vacuum/vacuum");
  hardware_interface::LoanedCommandInterface gpio1_a_o1_c =
    rm.claim_command_interface("flange_analog_IOs/analog_output1");
  hardware_interface::LoanedCommandInterface gpio2_vac_c =
    rm.claim_command_interface("flange_vacuum/vacuum");

  // State interfaces without initial value are set to nan
  ASSERT_TRUE(std::isnan(gpio1_a_o1_s.get_optional().value()));
  ASSERT_TRUE(std::isnan(gpio2_vac_s.get_optional().value()));
  ASSERT_TRUE(std::isnan(gpio1_a_o1_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(gpio2_vac_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(gpio1_a_o1_c.set_value(0.111));
  ASSERT_TRUE(gpio2_vac_c.set_value(0.222));

  // State values should not be changed
  ASSERT_TRUE(std::isnan(gpio1_a_o1_s.get_optional().value()));
  ASSERT_TRUE(std::isnan(gpio2_vac_s.get_optional().value()));
  ASSERT_EQ(0.111, gpio1_a_o1_c.get_optional().value());
  ASSERT_EQ(0.222, gpio2_vac_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_TRUE(std::isnan(gpio1_a_o1_s.get_optional().value()));
  ASSERT_TRUE(std::isnan(gpio2_vac_s.get_optional().value()));
  ASSERT_EQ(0.111, gpio1_a_o1_c.get_optional().value());
  ASSERT_EQ(0.222, gpio2_vac_c.get_optional().value());

  // read() mirrors commands + offset to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(0.111, gpio1_a_o1_s.get_optional().value());
  ASSERT_EQ(0.222, gpio2_vac_s.get_optional().value());
  ASSERT_EQ(0.111, gpio1_a_o1_c.get_optional().value());
  ASSERT_EQ(0.222, gpio2_vac_c.get_optional().value());

  // set some new values in commands
  ASSERT_TRUE(gpio1_a_o1_c.set_value(0.333));
  ASSERT_TRUE(gpio2_vac_c.set_value(0.444));

  // state values should not be changed
  ASSERT_EQ(0.111, gpio1_a_o1_s.get_optional().value());
  ASSERT_EQ(0.222, gpio2_vac_s.get_optional().value());
  ASSERT_EQ(0.333, gpio1_a_o1_c.get_optional().value());
  ASSERT_EQ(0.444, gpio2_vac_c.get_optional().value());

  // check other functionalities are working well
  generic_system_functional_test(urdf, hardware_name);
}

void TestGenericSystem::test_generic_system_with_mock_gpio_commands(
  std::string & urdf, const std::string & component_name, const bool data_type_bool)
{
  TestableResourceManager rm(node_, urdf);

  // check is hardware is started
  auto status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[component_name].state.label(),
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  configure_components(rm, {component_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[component_name].state.label(), hardware_interface::lifecycle_state_names::INACTIVE);
  activate_components(rm, {component_name});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map[component_name].state.label(), hardware_interface::lifecycle_state_names::ACTIVE);

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(8u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("flange_analog_IOs/analog_output1"));
  EXPECT_TRUE(rm.state_interface_exists("flange_analog_IOs/analog_input1"));
  EXPECT_TRUE(rm.state_interface_exists("flange_analog_IOs/analog_input2"));
  EXPECT_TRUE(rm.state_interface_exists("flange_vacuum/vacuum"));

  ASSERT_EQ(8u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("flange_analog_IOs/analog_output1"));
  EXPECT_TRUE(rm.command_interface_exists("flange_analog_IOs/analog_input1"));
  EXPECT_TRUE(rm.command_interface_exists("flange_analog_IOs/analog_input2"));
  EXPECT_TRUE(rm.command_interface_exists("flange_vacuum/vacuum"));

  // Check initial values
  hardware_interface::LoanedStateInterface gpio1_a_o1_s =
    rm.claim_state_interface("flange_analog_IOs/analog_output1");
  hardware_interface::LoanedStateInterface gpio1_a_i1_s =
    rm.claim_state_interface("flange_analog_IOs/analog_input1");
  hardware_interface::LoanedStateInterface gpio1_a_o2_s =
    rm.claim_state_interface("flange_analog_IOs/analog_input2");
  hardware_interface::LoanedStateInterface gpio2_vac_s =
    rm.claim_state_interface("flange_vacuum/vacuum");
  hardware_interface::LoanedCommandInterface gpio1_a_o1_c =
    rm.claim_command_interface("flange_analog_IOs/analog_output1");
  hardware_interface::LoanedCommandInterface gpio1_a_i1_c =
    rm.claim_command_interface("flange_analog_IOs/analog_input1");
  hardware_interface::LoanedCommandInterface gpio1_a_i2_c =
    rm.claim_command_interface("flange_analog_IOs/analog_input2");
  hardware_interface::LoanedCommandInterface gpio2_vac_c =
    rm.claim_command_interface("flange_vacuum/vacuum");

  EXPECT_TRUE(std::isnan(gpio1_a_o1_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_i1_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_o2_s.get_optional().value()));
  if (data_type_bool)
  {
    // for bool data type initial value is false
    EXPECT_FALSE(gpio2_vac_s.get_optional<bool>().value());
    EXPECT_FALSE(gpio2_vac_c.get_optional<bool>().value());
  }
  else
  {
    EXPECT_TRUE(std::isnan(gpio2_vac_s.get_optional().value()));
    EXPECT_TRUE(std::isnan(gpio2_vac_c.get_optional().value()));
  }
  EXPECT_TRUE(std::isnan(gpio1_a_o1_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_i1_c.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_i2_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(gpio1_a_o1_c.set_value(0.11));
  ASSERT_TRUE(gpio1_a_i1_c.set_value(0.33));
  ASSERT_TRUE(gpio1_a_i2_c.set_value(1.11));
  if (data_type_bool)
  {
    ASSERT_TRUE(gpio2_vac_c.set_value(true));
  }
  else
  {
    ASSERT_TRUE(gpio2_vac_c.set_value(2.22));
  }

  // State values should not be changed
  EXPECT_TRUE(std::isnan(gpio1_a_o1_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_i1_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_o2_s.get_optional().value()));
  if (data_type_bool)
  {
    EXPECT_FALSE(gpio2_vac_s.get_optional<bool>().value());
    EXPECT_TRUE(gpio2_vac_c.get_optional<bool>().value());
  }
  else
  {
    EXPECT_TRUE(std::isnan(gpio2_vac_s.get_optional().value()));
    ASSERT_EQ(2.22, gpio2_vac_c.get_optional().value());
  }
  ASSERT_EQ(0.11, gpio1_a_o1_c.get_optional().value());
  ASSERT_EQ(0.33, gpio1_a_i1_c.get_optional().value());
  ASSERT_EQ(1.11, gpio1_a_i2_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_TRUE(std::isnan(gpio1_a_o1_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_i1_s.get_optional().value()));
  EXPECT_TRUE(std::isnan(gpio1_a_o2_s.get_optional().value()));
  if (data_type_bool)
  {
    // for bool data type initial value is false
    EXPECT_FALSE(gpio2_vac_s.get_optional<bool>().value());
    EXPECT_TRUE(gpio2_vac_c.get_optional<bool>().value());
  }
  else
  {
    EXPECT_TRUE(std::isnan(gpio2_vac_s.get_optional().value()));
    ASSERT_EQ(2.22, gpio2_vac_c.get_optional().value());
  }
  ASSERT_EQ(0.11, gpio1_a_o1_c.get_optional().value());
  ASSERT_EQ(0.33, gpio1_a_i1_c.get_optional().value());
  ASSERT_EQ(1.11, gpio1_a_i2_c.get_optional().value());

  // read() mirrors commands to states
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  ASSERT_EQ(0.11, gpio1_a_o1_s.get_optional().value());
  ASSERT_EQ(0.33, gpio1_a_i1_s.get_optional().value());
  ASSERT_EQ(1.11, gpio1_a_o2_s.get_optional().value());
  if (data_type_bool)
  {
    EXPECT_TRUE(gpio2_vac_s.get_optional<bool>().value());
    EXPECT_TRUE(gpio2_vac_c.get_optional<bool>().value());
  }
  else
  {
    ASSERT_EQ(2.22, gpio2_vac_s.get_optional().value());
    ASSERT_EQ(2.22, gpio2_vac_c.get_optional().value());
  }
  ASSERT_EQ(0.11, gpio1_a_o1_c.get_optional().value());
  ASSERT_EQ(0.33, gpio1_a_i1_c.get_optional().value());
  ASSERT_EQ(1.11, gpio1_a_i2_c.get_optional().value());
}

TEST_F(TestGenericSystem, valid_urdf_ros2_control_system_robot_with_gpio_mock_command)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              valid_urdf_ros2_control_system_robot_with_gpio_mock_command_ +
              ros2_control_test_assets::urdf_tail;

  test_generic_system_with_mock_gpio_commands(urdf, "MockHardwareSystem");
}

TEST_F(TestGenericSystem, valid_urdf_ros2_control_system_robot_with_gpio_bool_mock_command)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              valid_urdf_ros2_control_system_robot_with_gpio_bool_mock_command_ +
              ros2_control_test_assets::urdf_tail;

  test_generic_system_with_mock_gpio_commands(urdf, "MockHardwareSystem", true);
}

TEST_F(TestGenericSystem, valid_urdf_ros2_control_system_robot_with_gpio_mock_command_True)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              valid_urdf_ros2_control_system_robot_with_gpio_mock_command_True_ +
              ros2_control_test_assets::urdf_tail;

  test_generic_system_with_mock_gpio_commands(urdf, "MockHardwareSystem");
}

TEST_F(TestGenericSystem, sensor_with_initial_value)
{
  auto urdf = ros2_control_test_assets::urdf_head + sensor_with_initial_value_ +
              ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(3u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("force_sensor/force.x"));
  EXPECT_TRUE(rm.state_interface_exists("force_sensor/force.y"));
  EXPECT_TRUE(rm.state_interface_exists("force_sensor/force.z"));

  // Check initial values
  hardware_interface::LoanedStateInterface force_x_s =
    rm.claim_state_interface("force_sensor/force.x");
  hardware_interface::LoanedStateInterface force_y_s =
    rm.claim_state_interface("force_sensor/force.y");
  hardware_interface::LoanedStateInterface force_z_s =
    rm.claim_state_interface("force_sensor/force.z");

  ASSERT_EQ(0.0, force_x_s.get_optional().value());
  ASSERT_EQ(0.0, force_y_s.get_optional().value());
  ASSERT_EQ(0.0, force_z_s.get_optional().value());
}

TEST_F(TestGenericSystem, gpio_with_initial_value)
{
  auto urdf = ros2_control_test_assets::urdf_head + gpio_with_initial_value_ +
              ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(1u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("sample_io/output_1"));

  // Check initial values
  hardware_interface::LoanedStateInterface state = rm.claim_state_interface("sample_io/output_1");

  ASSERT_EQ(1, state.get_optional().value());
}

TEST_F(TestGenericSystem, simple_dynamics_pos_vel_acc_control_modes_interfaces)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_calc_dyn_standard_interfaces_with_different_control_modes_ +
              ros2_control_test_assets::urdf_tail;

  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(7u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/acceleration"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/acceleration"));
  EXPECT_TRUE(rm.state_interface_exists("flange_vacuum/vacuum"));

  ASSERT_EQ(6u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/effort"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/acceleration"));
  EXPECT_TRUE(rm.command_interface_exists("flange_vacuum/vacuum"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j1a_s = rm.claim_state_interface("joint1/acceleration");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedStateInterface j2v_s = rm.claim_state_interface("joint2/velocity");
  hardware_interface::LoanedStateInterface j2a_s = rm.claim_state_interface("joint2/acceleration");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j1e_c = rm.claim_command_interface("joint1/effort");
  hardware_interface::LoanedCommandInterface j2v_c = rm.claim_command_interface("joint2/velocity");
  hardware_interface::LoanedCommandInterface j2a_c =
    rm.claim_command_interface("joint2/acceleration");

  // State interfaces without initial value are set to zero
  double j1p = 3.45;
  double j2p = 2.78;
  EXPECT_EQ(j1p, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j1a_s.get_optional().value());
  EXPECT_EQ(j2p, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.0, j2a_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j1e_c.get_optional().value()));  // not used in this test
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2a_c.get_optional().value()));

  // Test error management in prepare mode switch
  ASSERT_EQ(  // joint1 interface does not exist
    rm.prepare_command_mode_switch({"joint1/unknown", "joint2/acceleration"}, {}), false);
  ASSERT_EQ(  // joint1 has non 'position', 'velocity', or 'acceleration' interface
    rm.prepare_command_mode_switch({"joint1/effort", "joint2/acceleration"}, {}), false);
  ASSERT_EQ(  // joint2 has two interfaces
    rm.prepare_command_mode_switch({"joint1/position", "joint2/velocity", "joint2/acceleration"},
      {}), false);

  // switch controller mode as controller manager is doing - gpio itf 'vacuum' will be ignored
  ASSERT_EQ(
    rm.prepare_command_mode_switch(
      {"joint1/position", "joint2/acceleration", "flange_vacuum/vacuum"}, {}),
    true);
  ASSERT_EQ(
    rm.perform_command_mode_switch(
      {"joint1/position", "joint2/acceleration", "flange_vacuum/vacuum"}, {}),
    true);

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j2a_c.set_value(3.5));

  // State values should not be changed
  EXPECT_EQ(j1p, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j1a_s.get_optional().value());
  EXPECT_EQ(j2p, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.0, j2a_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));
  ASSERT_EQ(3.5, j2a_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(j1p, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j1a_s.get_optional().value());
  EXPECT_EQ(j2p, j2p_s.get_optional().value());
  EXPECT_EQ(0.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.0, j2a_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));
  ASSERT_EQ(3.5, j2a_c.get_optional().value());

  // read() mirrors commands to states and calculate dynamics
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(j1p = 0.11, j1p_s.get_optional().value());
  double j1v = (j1p - 3.45) / PERIOD_SEC;
  EXPECT_NEAR(j1v, j1v_s.get_optional().value(), COMPARE_DELTA);
  double j1a = (j1v - 0.0) / PERIOD_SEC;
  EXPECT_NEAR(j1a, j1a_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(3.5, j2a_s.get_optional().value());
  double j2v = 0.0 + 3.5 * PERIOD_SEC;
  EXPECT_NEAR(j2v, j2v_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(j2p += j2v * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));
  ASSERT_EQ(3.5, j2a_c.get_optional().value());

  // read() mirrors commands to states and calculate dynamics
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(j1p, j1p_s.get_optional().value());
  const double j1v_old = j1v;
  EXPECT_EQ(j1v = 0.0, j1v_s.get_optional().value());
  EXPECT_NEAR(j1a = (j1v - j1v_old) / PERIOD_SEC, j1a_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(3.5, j2a_s.get_optional().value());
  EXPECT_NEAR(j2v += 3.5 * PERIOD_SEC, j2v_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(j2p += j2v * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));
  ASSERT_EQ(3.5, j2a_c.get_optional().value());

  // read() mirrors commands to states and calculate dynamics
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(j1p, j1p_s.get_optional().value());
  EXPECT_EQ(j1v, j1v_s.get_optional().value());
  EXPECT_EQ(j1a = 0.0, j1a_s.get_optional().value());
  EXPECT_EQ(3.5, j2a_s.get_optional().value());
  EXPECT_NEAR(j2v += 3.5 * PERIOD_SEC, j2v_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(j2p += j2v * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));
  ASSERT_EQ(3.5, j2a_c.get_optional().value());

  // switch controller mode as controller manager is doing
  ASSERT_EQ(rm.prepare_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}), true);
  ASSERT_EQ(rm.perform_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}), true);

  // set some new values in commands
  ASSERT_TRUE(j1v_c.set_value(0.5));
  ASSERT_TRUE(j2v_c.set_value(2.0));

  // State values should not be changed
  EXPECT_EQ(j1p, j1p_s.get_optional().value());
  EXPECT_EQ(j1v, j1v_s.get_optional().value());
  EXPECT_EQ(j1a, j1a_s.get_optional().value());
  EXPECT_NEAR(j2p, j2p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(j2v, j2v_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(3.5, j2a_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());  // is not cleared, but not used anymore
  ASSERT_EQ(0.5, j1v_c.get_optional().value());
  ASSERT_EQ(2.0, j2v_c.get_optional().value());
  ASSERT_EQ(3.5, j2a_c.get_optional().value());  // is not cleared, but not used anymore

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(j1p, j1p_s.get_optional().value());
  EXPECT_EQ(j1v, j1v_s.get_optional().value());
  EXPECT_EQ(j1a, j1a_s.get_optional().value());
  EXPECT_NEAR(j2p, j2p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(j2v, j2v_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(3.5, j2a_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());  // is not cleared, but not used anymore
  ASSERT_EQ(0.5, j1v_c.get_optional().value());
  ASSERT_EQ(2.0, j2v_c.get_optional().value());
  ASSERT_EQ(3.5, j2a_c.get_optional().value());  // is not cleared, but not used anymore

  // read() mirrors commands to states and calculate dynamics (both velocity mode)
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(j1p += 0.5 * PERIOD_SEC, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(0.5, j1v_s.get_optional().value());
  EXPECT_EQ((0.5 - j1v) / PERIOD_SEC, j1a_s.get_optional().value());
  EXPECT_NEAR(j2p += 2.0 * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(2.0, j2v_s.get_optional().value());
  EXPECT_NEAR((2.0 - j2v) / PERIOD_SEC, j2a_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());  // is not cleared, but not used anymore
  ASSERT_EQ(0.5, j1v_c.get_optional().value());
  ASSERT_EQ(2.0, j2v_c.get_optional().value());
  ASSERT_EQ(3.5, j2a_c.get_optional().value());  // is not cleared, but not used anymore

  // read() mirrors commands to states and calculate dynamics (both velocity mode)
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(j1p += 0.5 * PERIOD_SEC, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(0.5, j1v_s.get_optional().value());
  EXPECT_EQ(0.0, j1a_s.get_optional().value());
  EXPECT_NEAR(j2p += 2.0 * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_EQ(2.0, j2v_s.get_optional().value());
  EXPECT_EQ(0.0, j2a_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());  // is not cleared, but not used anymore
  ASSERT_EQ(0.5, j1v_c.get_optional().value());
  ASSERT_EQ(2.0, j2v_c.get_optional().value());
  ASSERT_EQ(3.5, j2a_c.get_optional().value());  // is not cleared, but not used anymore
}

TEST_F(TestGenericSystem, simple_dynamics_pos_control_modes_interfaces)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_ +
              ros2_control_test_assets::urdf_tail;

  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(2u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");

  // State interfaces without initial value are set to nan
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));

  // switch controller mode as controller manager is doing
  ASSERT_EQ(rm.prepare_command_mode_switch({"joint1/position", "joint2/position"}, {}), true);
  ASSERT_EQ(rm.perform_command_mode_switch({"joint1/position", "joint2/position"}, {}), true);

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j2p_c.set_value(3.5));

  // State values should not be changed
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // read() mirrors commands to states, no dynamics to calculate actually
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(0.11, j1p_s.get_optional().value());
  EXPECT_EQ(3.5, j2p_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // read() mirrors commands to states again, no dynamics to calculate actually
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(0.11, j1p_s.get_optional().value());
  EXPECT_EQ(3.5, j2p_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // read() mirrors commands to states again, no dynamics to calculate actually
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(0.11, j1p_s.get_optional().value());
  EXPECT_EQ(3.5, j2p_s.get_optional().value());
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());
}

TEST_F(TestGenericSystem, simple_dynamics_pos_control_modes_interfaces_w_offset)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_w_offset_ +
              ros2_control_test_assets::urdf_tail;
  constexpr double offset = -3.0;

  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(2u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/position"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");
  hardware_interface::LoanedCommandInterface j2p_c = rm.claim_command_interface("joint2/position");

  // State interfaces without initial value are set to nan
  EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_TRUE(std::isnan(j1p_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2p_c.get_optional().value()));

  // switch controller mode as controller manager is doing
  ASSERT_EQ(rm.prepare_command_mode_switch({"joint1/position", "joint2/position"}, {}), true);
  ASSERT_EQ(rm.perform_command_mode_switch({"joint1/position", "joint2/position"}, {}), true);

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));
  ASSERT_TRUE(j2p_c.set_value(3.5));

  // State values should not be changed
  EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // read() mirrors commands to states, no dynamics to calculate actually
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(0.11 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(3.5 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // read() mirrors commands to states again, no dynamics to calculate actually
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(0.11 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(3.5 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());

  // read() mirrors commands to states again, no dynamics to calculate actually
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(0.11 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(3.5 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1p_c.get_optional().value());
  ASSERT_EQ(3.5, j2p_c.get_optional().value());
}

TEST_F(TestGenericSystem, simple_dynamics_vel_control_modes_interfaces)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_ +
              ros2_control_test_assets::urdf_tail;

  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(2u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j2v_c = rm.claim_command_interface("joint2/velocity");

  // State interfaces without initial value are set to nan
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));

  // switch controller mode as controller manager is doing
  ASSERT_EQ(rm.prepare_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}), true);
  ASSERT_EQ(rm.perform_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}), true);

  // set some new values in commands
  ASSERT_TRUE(j1v_c.set_value(0.11));
  ASSERT_TRUE(j2v_c.set_value(3.5));

  // State values should not be changed
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(2.78, j2p_s.get_optional().value());
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // read() mirrors commands to states and integrates positions
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + 0.11 * PERIOD_SEC, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + 3.5 * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // read() mirrors commands to states again and integrates positions
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + 0.11 * 2 * PERIOD_SEC, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + 3.5 * 2 * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // read() mirrors commands to states again and integrates positions
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + 0.11 * 3 * PERIOD_SEC, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + 3.5 * 3 * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());
}

TEST_F(TestGenericSystem, simple_dynamics_vel_control_modes_interfaces_with_offset)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_w_offset_ +
              ros2_control_test_assets::urdf_tail;
  constexpr double offset = -3.0;

  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(2u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));

  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j2v_c = rm.claim_command_interface("joint2/velocity");

  // State interfaces without initial value are set to nan
  EXPECT_EQ(3.45 + offset, j1p_s.get_optional().value());
  EXPECT_EQ(2.78 + offset, j2p_s.get_optional().value());
  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));

  // switch controller mode as controller manager is doing
  ASSERT_EQ(rm.prepare_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}), true);
  ASSERT_EQ(rm.perform_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}), true);

  // set some new values in commands
  ASSERT_TRUE(j1v_c.set_value(0.11));
  ASSERT_TRUE(j2v_c.set_value(3.5));

  // State values should not be changed
  EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // read() mirrors commands to states and integrates positions
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + 0.11 * PERIOD_SEC + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + 3.5 * PERIOD_SEC + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // read() mirrors commands to states again and integrates positions
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + 0.11 * 2 * PERIOD_SEC + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + 3.5 * 2 * PERIOD_SEC + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());

  // read() mirrors commands to states again and integrates positions
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + 0.11 * 3 * PERIOD_SEC + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + 3.5 * 3 * PERIOD_SEC + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  ASSERT_EQ(0.11, j1v_c.get_optional().value());
  ASSERT_EQ(3.5, j2v_c.get_optional().value());
}

TEST_F(TestGenericSystem, simple_dynamics_vel_control_modes_interfaces_with_offset_before_command)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_w_offset_ +
              ros2_control_test_assets::urdf_tail;
  constexpr double offset = -3.0;

  TestableResourceManager rm(node_, urdf);
  activate_components(rm, {"MockHardwareSystem"});

  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j1v_c = rm.claim_command_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j2v_c = rm.claim_command_interface("joint2/velocity");

  ASSERT_TRUE(std::isnan(j1v_c.get_optional().value()));
  ASSERT_TRUE(std::isnan(j2v_c.get_optional().value()));

  ASSERT_TRUE(rm.prepare_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}));
  ASSERT_TRUE(rm.perform_command_mode_switch({"joint1/velocity", "joint2/velocity"}, {}));

  // Uninitialized (NaN) velocity commands must not drift position by the following offset
  for (int i = 0; i < 5; ++i)
  {
    ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
    EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
    EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  }

  ASSERT_TRUE(j1v_c.set_value(0.0));
  ASSERT_TRUE(j2v_c.set_value(-0.5));
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 - 0.5 * PERIOD_SEC + offset, j2p_s.get_optional().value(), COMPARE_DELTA);

  // Non-finite commands after motion must not drift or re-apply offset
  ASSERT_TRUE(j1v_c.set_value(std::numeric_limits<double>::quiet_NaN()));
  ASSERT_TRUE(j2v_c.set_value(std::numeric_limits<double>::infinity()));
  const double j1p_frozen = j1p_s.get_optional().value();
  const double j2p_frozen = j2p_s.get_optional().value();
  for (int i = 0; i < 5; ++i)
  {
    ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
    EXPECT_NEAR(j1p_frozen, j1p_s.get_optional().value(), COMPARE_DELTA);
    EXPECT_NEAR(j2p_frozen, j2p_s.get_optional().value(), COMPARE_DELTA);
  }

  // Finite command after non-finite freeze resumes normal integration from frozen position
  ASSERT_TRUE(j2v_c.set_value(0.5));
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(j1p_frozen, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(j2p_frozen + 0.5 * PERIOD_SEC, j2p_s.get_optional().value(), COMPARE_DELTA);
}

TEST_F(TestGenericSystem, simple_dynamics_acc_control_modes_interfaces_with_offset_before_command)
{
  const std::string hw_acc_offset =
    R"(
  <ros2_control name="MockHardwareSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="position_state_following_offset">-3</param>
      <param name="calculate_dynamics">true</param>
    </hardware>
    <joint name="joint1">
      <command_interface name="acceleration"/>
      <state_interface name="position">
        <param name="initial_value">3.45</param>
      </state_interface>
      <state_interface name="velocity"/>
      <state_interface name="acceleration"/>
    </joint>
    <joint name="joint2">
      <command_interface name="acceleration"/>
      <state_interface name="position">
        <param name="initial_value">2.78</param>
      </state_interface>
    </joint>
  </ros2_control>
)";
  auto urdf =
    ros2_control_test_assets::urdf_head + hw_acc_offset + ros2_control_test_assets::urdf_tail;
  constexpr double offset = -3.0;

  TestableResourceManager rm(node_, urdf);
  activate_components(rm, {"MockHardwareSystem"});

  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedStateInterface j2p_s = rm.claim_state_interface("joint2/position");
  hardware_interface::LoanedCommandInterface j1a_c =
    rm.claim_command_interface("joint1/acceleration");
  hardware_interface::LoanedCommandInterface j2a_c =
    rm.claim_command_interface("joint2/acceleration");

  ASSERT_TRUE(rm.prepare_command_mode_switch({"joint1/acceleration", "joint2/acceleration"}, {}));
  ASSERT_TRUE(rm.perform_command_mode_switch({"joint1/acceleration", "joint2/acceleration"}, {}));

  for (int i = 0; i < 5; ++i)
  {
    ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
    EXPECT_NEAR(3.45 + offset, j1p_s.get_optional().value(), COMPARE_DELTA);
    EXPECT_NEAR(0.0, j1v_s.get_optional().value(), COMPARE_DELTA);
    EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
  }

  ASSERT_TRUE(j1a_c.set_value(2.0));
  ASSERT_TRUE(j2a_c.set_value(std::numeric_limits<double>::infinity()));
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(2.0 * PERIOD_SEC, j1v_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(
    3.45 + offset + (2.0 * PERIOD_SEC) * PERIOD_SEC, j1p_s.get_optional().value(), COMPARE_DELTA);
  EXPECT_NEAR(2.78 + offset, j2p_s.get_optional().value(), COMPARE_DELTA);
}

TEST_F(TestGenericSystem, disabled_commands_flag_is_active)
{
  auto urdf =
    ros2_control_test_assets::urdf_head + disabled_commands_ + ros2_control_test_assets::urdf_tail;
  TestableResourceManager rm(node_, urdf);
  // Activate components to get all interfaces available
  activate_components(rm, {"MockHardwareSystem"});

  // Check interfaces
  EXPECT_EQ(1u, rm.system_components_size());
  ASSERT_EQ(2u, rm.state_interface_keys().size());
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));

  ASSERT_EQ(2u, rm.command_interface_keys().size());
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint1/velocity"));
  // Check initial values
  hardware_interface::LoanedStateInterface j1p_s = rm.claim_state_interface("joint1/position");
  hardware_interface::LoanedStateInterface j1v_s = rm.claim_state_interface("joint1/velocity");
  hardware_interface::LoanedCommandInterface j1p_c = rm.claim_command_interface("joint1/position");

  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_TRUE(std::isnan(j1p_c.get_optional().value()));

  // set some new values in commands
  ASSERT_TRUE(j1p_c.set_value(0.11));

  // State values should not be changed
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());

  // write() does not change values
  ASSERT_EQ(rm.write(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());

  // read() also does not change values
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_EQ(3.45, j1p_s.get_optional().value());
  EXPECT_EQ(0.0, j1v_s.get_optional().value());
  EXPECT_EQ(0.11, j1p_c.get_optional().value());
}

class TestGenericSystemJointNames : public TestGenericSystem,
                                    public ::testing::WithParamInterface<std::string>
{
};

TEST_P(TestGenericSystemJointNames, command_mode_switch_matches_complete_joint_name)
{
  auto urdf = ros2_control_test_assets::urdf_head +
              hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_ +
              ros2_control_test_assets::urdf_tail;
  const std::string original_name = "joint2";
  const auto & joint_name = GetParam();
  size_t pos = 0;
  while ((pos = urdf.find(original_name, pos)) != std::string::npos)
  {
    urdf.replace(pos, original_name.size(), joint_name);
    pos += joint_name.size();
  }

  TestableResourceManager rm(node_, urdf);
  activate_components(rm, {"MockHardwareSystem"});
  auto position = rm.claim_state_interface(joint_name + "/position");
  auto velocity_command = rm.claim_command_interface(joint_name + "/velocity");
  const double initial_position = position.get_optional().value();

  const std::vector<std::string> start_interfaces = {joint_name + "/velocity"};
  EXPECT_TRUE(rm.prepare_command_mode_switch(start_interfaces, {}));
  EXPECT_TRUE(rm.perform_command_mode_switch(start_interfaces, {}));
  ASSERT_TRUE(velocity_command.set_value(1.0));
  ASSERT_EQ(rm.read(TIME, PERIOD).result, hardware_interface::return_type::OK);
  EXPECT_NEAR(initial_position + PERIOD_SEC, position.get_optional().value(), COMPARE_DELTA);
}

INSTANTIATE_TEST_SUITE_P(
  OverlappingNames, TestGenericSystemJointNames,
  ::testing::Values("joint10", "prefix_joint1", "controller/joint1"));

TEST_F(TestGenericSystem, prepare_command_mode_switch_works_with_all_example_tags)
{
  auto check_prepare_command_mode_switch =
    [&](
      const std::string & urdf, const std::string & urdf_head = ros2_control_test_assets::urdf_head)
  {
    TestableResourceManager rm(node_, urdf_head + urdf + ros2_control_test_assets::urdf_tail);
    rclcpp_lifecycle::State state(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
    rm.set_component_state("MockHardwareSystem", state);
    auto start_interfaces = rm.command_interface_keys();
    std::vector<std::string> stop_interfaces;
    return rm.prepare_command_mode_switch(start_interfaces, stop_interfaces);
  };

  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_));
  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_asymmetric_));
  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_standard_interfaces_));
  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_with_gpio_));
  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_with_sensor_));
  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_with_sensor_mock_command_));
  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_with_sensor_mock_command_True_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    hw_sys_2dof_with_mimic_joint_, ros2_control_test_assets::urdf_head_mimic));
  ASSERT_TRUE(check_prepare_command_mode_switch(hw_sys_2dof_standard_interfaces_with_offset_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_missing_));
  ASSERT_TRUE(check_prepare_command_mode_switch(valid_urdf_ros2_control_system_robot_with_gpio_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    valid_urdf_ros2_control_system_robot_with_gpio_mock_command_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    valid_urdf_ros2_control_system_robot_with_gpio_bool_mock_command_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    valid_urdf_ros2_control_system_robot_with_gpio_mock_command_True_));
  ASSERT_TRUE(check_prepare_command_mode_switch(sensor_with_initial_value_));
  ASSERT_TRUE(check_prepare_command_mode_switch(gpio_with_initial_value_));

  ASSERT_FALSE(check_prepare_command_mode_switch(
    hw_sys_2dof_calc_dyn_standard_interfaces_with_different_control_modes_));

  ASSERT_TRUE(check_prepare_command_mode_switch(
    hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_));
  ASSERT_TRUE(check_prepare_command_mode_switch(
    hw_sys_3dof_calc_dyn_standard_interfaces_with_different_control_modes_));
  ASSERT_TRUE(check_prepare_command_mode_switch(disabled_commands_));
}

TEST_F(TestGenericSystem, perform_command_mode_switch_works_with_all_example_tags)
{
  auto check_perform_command_mode_switch =
    [&](
      const std::string & urdf, const std::string & urdf_head = ros2_control_test_assets::urdf_head)
  {
    TestableResourceManager rm(node_, urdf_head + urdf + ros2_control_test_assets::urdf_tail);
    rclcpp_lifecycle::State state(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active");
    rm.set_component_state("MockHardwareSystem", state);
    auto start_interfaces = rm.command_interface_keys();
    std::vector<std::string> stop_interfaces;
    return rm.perform_command_mode_switch(start_interfaces, stop_interfaces);
  };

  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_));
  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_asymmetric_));
  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_standard_interfaces_));
  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_with_gpio_));
  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_with_sensor_));
  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_with_sensor_mock_command_));
  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_with_sensor_mock_command_True_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    hw_sys_2dof_with_mimic_joint_, ros2_control_test_assets::urdf_head_mimic));
  ASSERT_TRUE(check_perform_command_mode_switch(hw_sys_2dof_standard_interfaces_with_offset_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    hw_sys_2dof_standard_interfaces_with_custom_interface_for_offset_missing_));
  ASSERT_TRUE(check_perform_command_mode_switch(valid_urdf_ros2_control_system_robot_with_gpio_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    valid_urdf_ros2_control_system_robot_with_gpio_mock_command_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    valid_urdf_ros2_control_system_robot_with_gpio_bool_mock_command_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    valid_urdf_ros2_control_system_robot_with_gpio_mock_command_True_));
  ASSERT_TRUE(check_perform_command_mode_switch(sensor_with_initial_value_));
  ASSERT_TRUE(check_perform_command_mode_switch(gpio_with_initial_value_));

  ASSERT_TRUE(check_perform_command_mode_switch(
    hw_sys_2dof_calc_dyn_with_position_control_mode_position_state_only_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    hw_sys_2dof_calc_dyn_with_velocity_control_mode_position_state_only_));
  ASSERT_TRUE(check_perform_command_mode_switch(
    hw_sys_3dof_calc_dyn_standard_interfaces_with_different_control_modes_));
  ASSERT_TRUE(check_perform_command_mode_switch(disabled_commands_));
}

namespace
{
/// Return the duration of 10 read() calls of a GenericSystem with the given async parameters.
std::chrono::nanoseconds measure_ten_reads(bool is_async, const std::string & scheduling_policy)
{
  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info.name = "MockHardwareSystem";
  params.hardware_info.type = "system";
  params.hardware_info.rw_rate = 100;
  params.hardware_info.is_async = is_async;
  params.hardware_info.async_params.scheduling_policy = scheduling_policy;

  mock_components::GenericSystem system;
  EXPECT_EQ(system.on_init(params), hardware_interface::CallbackReturn::SUCCESS);

  const auto period = rclcpp::Duration::from_seconds(0.01);
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 10; ++i)
  {
    EXPECT_EQ(system.read(rclcpp::Time(0), period), hardware_interface::return_type::OK);
  }
  return std::chrono::steady_clock::now() - start;
}
}  // namespace

TEST(TestGenericSystemSelfPaced, self_paced_read_waits_one_period)
{
  // The first read() returns at once, the next nine wait one period (10 ms) each
  EXPECT_GE(measure_ten_reads(true, "self_paced"), std::chrono::milliseconds(85));
}

TEST(TestGenericSystemSelfPaced, read_does_not_wait_without_self_paced_policy)
{
  EXPECT_LT(measure_ten_reads(false, "self_paced"), std::chrono::milliseconds(50));
  EXPECT_LT(measure_ten_reads(true, "detached"), std::chrono::milliseconds(50));
  EXPECT_LT(measure_ten_reads(true, "synchronized"), std::chrono::milliseconds(50));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleMock(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
