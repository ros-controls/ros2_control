// Copyright 2020 Open Source Robotics Foundation, Inc.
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

// Authors: Karsten Knese, Denis Stogl

#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#include "test_resource_manager.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "hardware_interface/actuator_interface.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/helpers.hpp"
#include "hardware_interface/introspection.hpp"
#include "hardware_interface/types/hardware_component_params.hpp"
#include "hardware_interface/types/lifecycle_state_names.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp/version.h"
#include "rclcpp_lifecycle/state.hpp"
#include "ros2_control_test_assets/descriptions.hpp"
#include "ros2_control_test_assets/test_hardware_interface_constants.hpp"

using ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES;
using ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_NAME;
using ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_PLUGIN_NAME;
using ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES;
using ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_TYPE;
using ros2_control_test_assets::TEST_SENSOR_HARDWARE_COMMAND_INTERFACES;
using ros2_control_test_assets::TEST_SENSOR_HARDWARE_NAME;
using ros2_control_test_assets::TEST_SENSOR_HARDWARE_PLUGIN_NAME;
using ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES;
using ros2_control_test_assets::TEST_SENSOR_HARDWARE_TYPE;
using ros2_control_test_assets::TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES;
using ros2_control_test_assets::TEST_SYSTEM_HARDWARE_NAME;
using ros2_control_test_assets::TEST_SYSTEM_HARDWARE_PLUGIN_NAME;
using ros2_control_test_assets::TEST_SYSTEM_HARDWARE_STATE_INTERFACES;
using ros2_control_test_assets::TEST_SYSTEM_HARDWARE_TYPE;
using testing::SizeIs;

namespace
{
#if ROS2_CONTROL_STRICT_TIMING_TESTS
constexpr bool kStrictTimingTests = true;
#else
constexpr bool kStrictTimingTests = false;
#endif

constexpr double kRelaxedTimingLowerBoundFactor = 0.8;
constexpr double kRelaxedTimingUpperBoundFactor = 1.2;
constexpr double kRelaxedExecutionTimeUpperBoundFactor = 1.2;

double timing_lower_bound(const double strict_value)
{
  return kStrictTimingTests ? strict_value : strict_value * kRelaxedTimingLowerBoundFactor;
}

double timing_upper_bound(const double strict_value)
{
  return kStrictTimingTests ? strict_value : strict_value * kRelaxedTimingUpperBoundFactor;
}

double execution_time_upper_bound(const double strict_value)
{
  return kStrictTimingTests ? strict_value : strict_value * kRelaxedExecutionTimeUpperBoundFactor;
}
}  // namespace

auto configure_components =
  [](TestableResourceManager & rm, const std::vector<std::string> & components = {})
{
  return set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
};

auto activate_components =
  [](TestableResourceManager & rm, const std::vector<std::string> & components = {})
{
  return set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    hardware_interface::lifecycle_state_names::ACTIVE);
};

auto deactivate_components =
  [](TestableResourceManager & rm, const std::vector<std::string> & components = {})
{
  return set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
};

auto cleanup_components =
  [](TestableResourceManager & rm, const std::vector<std::string> & components = {})
{
  return set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
};

auto shutdown_components =
  [](TestableResourceManager & rm, const std::vector<std::string> & components = {})
{
  return set_components_state(
    rm, components, lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED,
    hardware_interface::lifecycle_state_names::FINALIZED);
};

TEST_F(ResourceManagerTest, initialization_empty)
{
  ASSERT_ANY_THROW(TestableResourceManager rm(node_, ""););
}

TEST_F(ResourceManagerTest, initialization_with_urdf)
{
  ASSERT_NO_THROW(TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf););
}

TEST_F(ResourceManagerTest, post_initialization_with_urdf)
{
  TestableResourceManager rm(node_);
  hardware_interface::ResourceManagerParams rm_params;
  rm_params.robot_description = ros2_control_test_assets::minimal_robot_urdf;
  rm_params.update_rate = 100;
  ASSERT_NO_THROW(rm.load_and_initialize_components(rm_params));
}

void test_load_and_initialized_components_failure(const std::string & urdf)
{
  rclcpp::Node node = rclcpp::Node("TestableResourceManager");
  TestableResourceManager rm(node);
  hardware_interface::ResourceManagerParams rm_params;
  rm_params.robot_description = urdf;
  rm_params.update_rate = 100;
  ASSERT_NO_THROW(rm.load_and_initialize_components(rm_params));

  ASSERT_FALSE(rm.are_components_initialized());

  // resource manager should also not have any components
  EXPECT_EQ(rm.actuator_components_size(), 0);
  EXPECT_EQ(rm.sensor_components_size(), 0);
  EXPECT_EQ(rm.system_components_size(), 0);

  // test actuator
  EXPECT_FALSE(rm.state_interface_exists("joint1/position"));
  EXPECT_FALSE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_FALSE(rm.command_interface_exists("joint1/position"));
  EXPECT_FALSE(rm.command_interface_exists("joint1/max_velocity"));

  // test sensor
  EXPECT_FALSE(rm.state_interface_exists("sensor1/velocity"));

  // test system
  EXPECT_FALSE(rm.state_interface_exists("joint2/position"));
  EXPECT_FALSE(rm.state_interface_exists("joint2/velocity"));
  EXPECT_FALSE(rm.state_interface_exists("joint2/acceleration"));
  EXPECT_FALSE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_FALSE(rm.command_interface_exists("joint2/max_acceleration"));
  EXPECT_FALSE(rm.state_interface_exists("joint3/position"));
  EXPECT_FALSE(rm.state_interface_exists("joint3/velocity"));
  EXPECT_FALSE(rm.state_interface_exists("joint3/acceleration"));
  EXPECT_FALSE(rm.command_interface_exists("joint3/velocity"));
  EXPECT_FALSE(rm.command_interface_exists("joint3/max_acceleration"));
}

TEST_F(ResourceManagerTest, test_uninitializable_hardware)
{
  SCOPED_TRACE("test_uninitializable_hardware_no_validation");
  // If the the hardware can not be initialized and load_and_initialize_components didn't try to
  // validate the interfaces, the interface should not show up
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_uninitializable_robot_urdf);
}

TEST_F(ResourceManagerTest, initialization_with_urdf_and_manual_validation)
{
  // we validate the results manually
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf, false);

  EXPECT_EQ(1u, rm.actuator_components_size());
  EXPECT_EQ(1u, rm.sensor_components_size());
  EXPECT_EQ(1u, rm.system_components_size());

  auto state_interface_keys = rm.state_interface_keys();
  ASSERT_THAT(state_interface_keys, SizeIs(11));
  EXPECT_TRUE(rm.state_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("sensor1/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("joint2/position"));
  EXPECT_TRUE(rm.state_interface_exists("joint3/position"));

  auto command_interface_keys = rm.command_interface_keys();
  ASSERT_THAT(command_interface_keys, SizeIs(6));
  EXPECT_TRUE(rm.command_interface_exists("joint1/position"));
  EXPECT_TRUE(rm.command_interface_exists("joint2/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("joint3/velocity"));
}

TEST_F(ResourceManagerTest, expect_validation_failure_if_not_all_interfaces_are_exported)
{
  SCOPED_TRACE("missing state keys");
  // missing state keys
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_missing_state_keys_urdf);

  SCOPED_TRACE("missing command keys");
  // missing command keys
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_missing_command_keys_urdf);
}

TEST_F(ResourceManagerTest, expect_validation_failure_if_gpio_state_interface_is_not_exported)
{
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_missing_gpio_state_keys_urdf);
}

TEST_F(ResourceManagerTest, expect_validation_failure_if_gpio_command_interface_is_not_exported)
{
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_missing_gpio_command_keys_urdf);
}

TEST_F(ResourceManagerTest, initialization_with_urdf_unclaimed)
{
  // we validate the results manually
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);

  auto command_interface_keys = rm.command_interface_keys();
  for (const auto & key : command_interface_keys)
  {
    EXPECT_FALSE(rm.command_interface_is_claimed(key));
  }
  // state interfaces don't have to be locked, hence any arbitrary key
  // should return false.
  auto state_interface_keys = rm.state_interface_keys();
  for (const auto & key : state_interface_keys)
  {
    EXPECT_FALSE(rm.command_interface_is_claimed(key));
  }
}

TEST_F(ResourceManagerTest, no_load_and_initialize_components_function_called)
{
  TestableResourceManager rm(node_);
  ASSERT_FALSE(rm.are_components_initialized());
}

TEST_F(
  ResourceManagerTest, expect_load_and_initialize_to_fail_when_a_hw_component_plugin_does_not_exist)
{
  SCOPED_TRACE("Actuator plugin does not exist");
  // Actuator
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_not_existing_actuator_plugin);

  SCOPED_TRACE("Sensor plugin does not exist");
  // Sensor
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_not_existing_sensors_plugin);

  SCOPED_TRACE("System plugin does not exist");
  // System
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_not_existing_system_plugin);
}

TEST_F(ResourceManagerTest, expect_load_and_initialize_to_fail_when_there_are_dupplicate_of_hw_comp)
{
  SCOPED_TRACE("Duplicated components");
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_duplicated_component);
}

TEST_F(
  ResourceManagerTest, expect_load_and_initialize_to_fail_when_a_hw_component_initialization_fails)
{
  SCOPED_TRACE("Actuator initialization fails");
  // Actuator
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_actuator_initialization_error);

  SCOPED_TRACE("Sensor initialization fails");
  // Sensor
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_sensor_initialization_error);

  SCOPED_TRACE("System initialization fails");
  // System
  test_load_and_initialized_components_failure(
    ros2_control_test_assets::minimal_robot_system_initialization_error);
}

TEST_F(ResourceManagerTest, failed_load_unregisters_interfaces_from_introspection)
{
  auto node = std::make_shared<rclcpp::Node>("introspection_test_node");
  INITIALIZE_ROS2_CONTROL_INTROSPECTION_REGISTRY(
    node, hardware_interface::DEFAULT_INTROSPECTION_TOPIC,
    hardware_interface::DEFAULT_REGISTRY_KEY);
  const auto registry = pal_statistics::getRegistry(hardware_interface::DEFAULT_REGISTRY_KEY);
  ASSERT_NE(registry, nullptr);

  const auto count_registered_interfaces = [&registry]()
  {
    const auto statistics = registry->createMsg().statistics;
    return std::count_if(
      statistics.begin(), statistics.end(),
      [](const auto & statistic)
      {
        return statistic.name.rfind("state_interface.", 0) == 0 ||
               statistic.name.rfind("command_interface.", 0) == 0;
      });
  };

  hardware_interface::ResourceManagerParams rm_params;
  rm_params.update_rate = 100;
  TestableResourceManager rm(*node);

  // In all of these the loading fails after the interfaces of other components were imported
  for (const auto & [description, urdf] : std::vector<std::pair<std::string, std::string>>{
         {"missing plugin", ros2_control_test_assets::minimal_robot_not_existing_system_plugin},
         {"duplicated component", ros2_control_test_assets::minimal_robot_duplicated_component},
         {"initialization error",
          ros2_control_test_assets::minimal_robot_system_initialization_error}})
  {
    SCOPED_TRACE(description);
    rm_params.robot_description = urdf;
    ASSERT_FALSE(rm.load_and_initialize_components(rm_params));
    ASSERT_EQ(count_registered_interfaces(), 0);
  }

  rm_params.robot_description = ros2_control_test_assets::minimal_robot_urdf;
  ASSERT_TRUE(rm.load_and_initialize_components(rm_params));
  EXPECT_GT(count_registered_interfaces(), 0);

  CLEAR_ALL_ROS2_CONTROL_INTROSPECTION_REGISTRIES();
}

TEST_F(ResourceManagerTest, load_and_initialize_components_called_if_urdf_is_valid)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);
  ASSERT_TRUE(rm.are_components_initialized());
}

TEST_F(ResourceManagerTest, load_and_initialize_components_called_if_async_urdf_is_valid)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_async_robot_urdf);
  ASSERT_TRUE(rm.are_components_initialized());
}

TEST_F(ResourceManagerTest, resource_claiming)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);
  // Activate components to get all interfaces available
  activate_components(rm);

  {
    const auto key = "joint1/position";
    EXPECT_TRUE(rm.command_interface_is_available(key));
    EXPECT_FALSE(rm.command_interface_is_claimed(key));

    {
      auto position_command_interface = rm.claim_command_interface(key);
      EXPECT_TRUE(rm.command_interface_is_available(key));
      EXPECT_TRUE(rm.command_interface_is_claimed(key));
      {
        EXPECT_ANY_THROW(rm.claim_command_interface(key));
        EXPECT_TRUE(rm.command_interface_is_available(key));
      }
    }
    EXPECT_TRUE(rm.command_interface_is_available(key));
    EXPECT_FALSE(rm.command_interface_is_claimed(key));
  }

  // command interfaces can only be claimed once
  for (const auto & key :
       {"joint1/position", "joint1/position", "joint1/position", "joint2/velocity",
        "joint3/velocity"})
  {
    {
      auto interface = rm.claim_command_interface(key);
      EXPECT_TRUE(rm.command_interface_is_available(key));
      EXPECT_TRUE(rm.command_interface_is_claimed(key));
      {
        EXPECT_ANY_THROW(rm.claim_command_interface(key));
        EXPECT_TRUE(rm.command_interface_is_available(key));
      }
    }
    EXPECT_TRUE(rm.command_interface_is_available(key));
    EXPECT_FALSE(rm.command_interface_is_claimed(key));
  }

  // TODO(destogl): This claim test is not true.... can not be...
  // state interfaces can be claimed multiple times
  for (const auto & key :
       {"joint1/position", "joint1/velocity", "sensor1/velocity", "joint2/position",
        "joint3/position"})
  {
    {
      EXPECT_TRUE(rm.state_interface_is_available(key));
      auto interface = rm.claim_state_interface(key);
      {
        EXPECT_TRUE(rm.state_interface_is_available(key));
        EXPECT_NO_THROW(rm.claim_state_interface(key));
      }
    }
  }

  std::vector<hardware_interface::LoanedCommandInterface> interfaces;
  const auto interface_names = {"joint1/position", "joint2/velocity", "joint3/velocity"};
  for (const auto & key : interface_names)
  {
    EXPECT_TRUE(rm.command_interface_is_available(key));
    interfaces.emplace_back(rm.claim_command_interface(key));
  }
  for (const auto & key : interface_names)
  {
    EXPECT_TRUE(rm.command_interface_is_available(key));
    EXPECT_TRUE(rm.command_interface_is_claimed(key));
  }
  interfaces.clear();
  for (const auto & key : interface_names)
  {
    EXPECT_TRUE(rm.command_interface_is_available(key));
    EXPECT_FALSE(rm.command_interface_is_claimed(key));
  }
}

TEST_F(ResourceManagerTest, resource_claiming_with_alias)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);
  activate_components(rm);

  const std::string key = "joint1/position";
  {
    auto loan = rm.claim_command_interface(key, "joint1/effort");
    EXPECT_EQ(loan.get_name(), "joint1/effort");
    EXPECT_EQ(loan.get_interface_name(), "effort");
    EXPECT_EQ(loan.get_handle_name(), key);
    // the claim is tracked on the real interface, not on the alias
    EXPECT_TRUE(rm.command_interface_is_claimed(key));
    EXPECT_ANY_THROW(rm.claim_command_interface(key));
  }
  EXPECT_FALSE(rm.command_interface_is_claimed(key));

  auto state_loan = rm.claim_state_interface(key, "joint1/effort");
  EXPECT_EQ(state_loan.get_name(), "joint1/effort");
  EXPECT_EQ(state_loan.get_handle_name(), key);
}

class ExternalComponent : public hardware_interface::ActuatorInterface
{
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> on_export_state_interfaces()
    override
  {
    std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_interfaces;
    state_interface_ = std::make_shared<hardware_interface::StateInterface>(
      "external_joint", "external_state_interface");
    state_interfaces.emplace_back(state_interface_);
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_command_interfaces()
    override
  {
    std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces;
    command_interface_ = std::make_shared<hardware_interface::CommandInterface>(
      "external_joint", "external_command_interface");
    command_interfaces.emplace_back(command_interface_);

    return command_interfaces;
  }

  hardware_interface::return_type read(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    return hardware_interface::return_type::OK;
  }

  hardware_interface::StateInterface::SharedPtr state_interface_;
  hardware_interface::CommandInterface::SharedPtr command_interface_;
};

TEST_F(ResourceManagerTest, post_initialization_add_components)
{
  // we validate the results manually
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);
  // Activate components to get all interfaces available
  activate_components(rm);

  EXPECT_EQ(1u, rm.actuator_components_size());
  EXPECT_EQ(1u, rm.sensor_components_size());
  EXPECT_EQ(1u, rm.system_components_size());

  ASSERT_THAT(rm.state_interface_keys(), SizeIs(11));
  ASSERT_THAT(rm.command_interface_keys(), SizeIs(6));

  hardware_interface::HardwareInfo external_component_hw_info;
  external_component_hw_info.name = "ExternalComponent";
  external_component_hw_info.type = "actuator";
  external_component_hw_info.is_async = false;
  hardware_interface::HardwareComponentParams params;
  params.hardware_info = external_component_hw_info;
  rm.import_component(std::make_unique<ExternalComponent>(), params);
  EXPECT_EQ(2u, rm.actuator_components_size());

  ASSERT_THAT(rm.state_interface_keys(), SizeIs(12));
  EXPECT_TRUE(rm.state_interface_exists("external_joint/external_state_interface"));
  ASSERT_THAT(rm.command_interface_keys(), SizeIs(7));
  EXPECT_TRUE(rm.command_interface_exists("external_joint/external_command_interface"));

  auto status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map["ExternalComponent"].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  configure_components(rm, {"ExternalComponent"});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map["ExternalComponent"].state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  activate_components(rm, {"ExternalComponent"});
  status_map = rm.get_components_status();
  EXPECT_EQ(
    status_map["ExternalComponent"].state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  EXPECT_NO_THROW(rm.claim_state_interface("external_joint/external_state_interface"));
  EXPECT_NO_THROW(rm.claim_command_interface("external_joint/external_command_interface"));
}

TEST_F(ResourceManagerTest, default_prepare_perform_switch)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);
  // Activate components to get all interfaces available
  activate_components(rm);

  // Default behavior for empty key lists, e.g., when a Broadcaster is activated
  EXPECT_TRUE(rm.prepare_command_mode_switch({}, {}));
  EXPECT_TRUE(rm.perform_command_mode_switch({}, {}));
}

TEST_F(ResourceManagerTest, resource_status)
{
  TestableResourceManager rm(
    node_, ros2_control_test_assets::minimal_robot_urdf_with_different_hw_rw_rate);

  auto status_map = rm.get_components_status();

  // name
  EXPECT_EQ(status_map[TEST_ACTUATOR_HARDWARE_NAME].name, TEST_ACTUATOR_HARDWARE_NAME);
  EXPECT_EQ(status_map[TEST_SENSOR_HARDWARE_NAME].name, TEST_SENSOR_HARDWARE_NAME);
  EXPECT_EQ(status_map[TEST_SYSTEM_HARDWARE_NAME].name, TEST_SYSTEM_HARDWARE_NAME);
  // type
  EXPECT_EQ(status_map[TEST_ACTUATOR_HARDWARE_NAME].type, TEST_ACTUATOR_HARDWARE_TYPE);
  EXPECT_EQ(status_map[TEST_SENSOR_HARDWARE_NAME].type, TEST_SENSOR_HARDWARE_TYPE);
  EXPECT_EQ(status_map[TEST_SYSTEM_HARDWARE_NAME].type, TEST_SYSTEM_HARDWARE_TYPE);
  // read/write_rate
  EXPECT_EQ(status_map[TEST_ACTUATOR_HARDWARE_NAME].rw_rate, 50u);
  EXPECT_EQ(status_map[TEST_SENSOR_HARDWARE_NAME].rw_rate, 20u);
  EXPECT_EQ(status_map[TEST_SYSTEM_HARDWARE_NAME].rw_rate, 25u);
  // plugin_name
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].plugin_name, TEST_ACTUATOR_HARDWARE_PLUGIN_NAME);
  EXPECT_EQ(status_map[TEST_SENSOR_HARDWARE_NAME].plugin_name, TEST_SENSOR_HARDWARE_PLUGIN_NAME);
  EXPECT_EQ(status_map[TEST_SYSTEM_HARDWARE_NAME].plugin_name, TEST_SYSTEM_HARDWARE_PLUGIN_NAME);
  // state
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
    hardware_interface::lifecycle_state_names::UNCONFIGURED);

  auto check_interfaces = [](
                            const std::vector<std::string> & registered_interfaces,
                            const std::vector<std::string> & interface_names)
  {
    for (const std::string & interface : interface_names)
    {
      auto it = std::find(registered_interfaces.begin(), registered_interfaces.end(), interface);
      EXPECT_NE(it, registered_interfaces.end());
    }
  };

  check_interfaces(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].command_interfaces,
    TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES);
  EXPECT_TRUE(status_map[TEST_SENSOR_HARDWARE_NAME].command_interfaces.empty());
  check_interfaces(
    status_map[TEST_SYSTEM_HARDWARE_NAME].command_interfaces,
    TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES);

  check_interfaces(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state_interfaces,
    TEST_ACTUATOR_HARDWARE_STATE_INTERFACES);
  EXPECT_NE(
    std::find(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state_interfaces.begin(),
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state_interfaces.end(),
      "joint1/some_unlisted_interface"),
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state_interfaces.end());
  check_interfaces(
    status_map[TEST_SENSOR_HARDWARE_NAME].state_interfaces, TEST_SENSOR_HARDWARE_STATE_INTERFACES);
  check_interfaces(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state_interfaces, TEST_SYSTEM_HARDWARE_STATE_INTERFACES);
}

TEST_F(ResourceManagerTest, lifecycle_all_resources)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);

  // All resources start as UNCONFIGURED
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
  }

  ASSERT_THAT(configure_components(rm), ::testing::Each(hardware_interface::return_type::OK));
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
  }

  ASSERT_THAT(activate_components(rm), ::testing::Each(hardware_interface::return_type::OK));
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
  }

  ASSERT_THAT(deactivate_components(rm), ::testing::Each(hardware_interface::return_type::OK));
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
  }

  ASSERT_THAT(cleanup_components(rm), ::testing::Each(hardware_interface::return_type::OK));
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
  }

  ASSERT_THAT(shutdown_components(rm), ::testing::Each(hardware_interface::return_type::OK));
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
  }
}

void expect_all_components_finalized(TestableResourceManager & rm)
{
  for (const auto & [name, status] : rm.get_components_status())
  {
    EXPECT_EQ(status.state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED) << name;
  }
}

// https://github.com/ros-controls/ros2_control/issues/3809
TEST_F(ResourceManagerTest, shutdown_during_load_and_initialize_components)
{
  TestableResourceManager rm(node_);
  std::string urdf = ros2_control_test_assets::minimal_robot_urdf;
  const std::string plugin_tag = "<plugin>test_system</plugin>";
  urdf.replace(
    urdf.find(plugin_tag), plugin_tag.size(),
    plugin_tag + "<param name=\"sleep_on_init\">500</param>");
  hardware_interface::ResourceManagerParams rm_params;
  rm_params.robot_description = urdf;
  rm_params.update_rate = 100;

  auto load_future = std::async(
    std::launch::async,
    [&rm, &rm_params]() { return rm.load_and_initialize_components(rm_params); });

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (rm.resources_lock_.try_lock())
  {
    rm.resources_lock_.unlock();
    ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "Loading did not start";
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  auto shutdown_future =
    std::async(std::launch::async, [&rm]() { return rm.shutdown_components(); });

  ASSERT_EQ(load_future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  ASSERT_EQ(shutdown_future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  EXPECT_TRUE(load_future.get());
  EXPECT_TRUE(shutdown_future.get());
  ASSERT_EQ(rm.get_components_status().size(), 3u);
  expect_all_components_finalized(rm);
}

// https://github.com/ros-controls/ros2_control/issues/3809
TEST_F(ResourceManagerTest, shutdown_lock_order_matches_load)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);

  rm.resources_lock_.lock();
  auto shutdown_future =
    std::async(std::launch::async, [&rm]() { return rm.shutdown_components(); });

  // no ASSERT_* while holding resources_lock_: the future's destructor would deadlock
  bool resource_interfaces_lock_taken_by_shutdown = false;
  const auto probe_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
  while (std::chrono::steady_clock::now() < probe_end &&
         !resource_interfaces_lock_taken_by_shutdown)
  {
    if (rm.resource_interfaces_lock_.try_lock())
    {
      rm.resource_interfaces_lock_.unlock();
    }
    else
    {
      resource_interfaces_lock_taken_by_shutdown = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_FALSE(resource_interfaces_lock_taken_by_shutdown)
    << "shutdown_components() takes resource_interfaces_lock_ before resources_lock_";
  EXPECT_EQ(shutdown_future.wait_for(std::chrono::seconds(0)), std::future_status::timeout);
  rm.resources_lock_.unlock();

  ASSERT_EQ(shutdown_future.wait_for(std::chrono::seconds(10)), std::future_status::ready);
  EXPECT_TRUE(shutdown_future.get());
  expect_all_components_finalized(rm);
}

TEST_F(ResourceManagerTest, lifecycle_individual_resources)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);

  // All resources start as UNCONFIGURED
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
  }

  configure_components(rm, {TEST_ACTUATOR_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
  }

  activate_components(rm, {TEST_ACTUATOR_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
  }

  configure_components(rm, {TEST_SENSOR_HARDWARE_NAME, TEST_SYSTEM_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
  }

  activate_components(rm, {TEST_SENSOR_HARDWARE_NAME, TEST_SYSTEM_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
  }

  deactivate_components(rm, {TEST_ACTUATOR_HARDWARE_NAME, TEST_SENSOR_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
  }

  cleanup_components(rm, {TEST_SENSOR_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::INACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::ACTIVE);
  }

  shutdown_components(rm, {TEST_ACTUATOR_HARDWARE_NAME, TEST_SYSTEM_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::UNCONFIGURED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
  }

  shutdown_components(rm, {TEST_SENSOR_HARDWARE_NAME});
  {
    auto status_map = rm.get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.label(),
      hardware_interface::lifecycle_state_names::FINALIZED);
  }
}

TEST_F(ResourceManagerTest, has_active_components)
{
  TestableResourceManager empty_rm(node_);
  EXPECT_FALSE(empty_rm.has_active_components());

  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);
  // all components start UNCONFIGURED
  EXPECT_FALSE(rm.has_active_components());

  using lifecycle_msgs::msg::State;
  namespace names = hardware_interface::lifecycle_state_names;
  ASSERT_THAT(
    set_components_state(
      rm, {TEST_SENSOR_HARDWARE_NAME}, State::PRIMARY_STATE_INACTIVE, names::INACTIVE),
    ::testing::Each(hardware_interface::return_type::OK));
  // write() is not called while INACTIVE, so an INACTIVE component does not count
  EXPECT_FALSE(rm.has_active_components());

  ASSERT_THAT(
    set_components_state(
      rm, {TEST_SENSOR_HARDWARE_NAME}, State::PRIMARY_STATE_ACTIVE, names::ACTIVE),
    ::testing::Each(hardware_interface::return_type::OK));
  EXPECT_TRUE(rm.has_active_components());

  ASSERT_THAT(
    set_components_state(
      rm, {TEST_SENSOR_HARDWARE_NAME}, State::PRIMARY_STATE_INACTIVE, names::INACTIVE),
    ::testing::Each(hardware_interface::return_type::OK));
  EXPECT_FALSE(rm.has_active_components());
}

TEST_F(ResourceManagerTest, resource_availability_and_claiming_in_lifecycle)
{
  using std::placeholders::_1;
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);

  auto check_interfaces =
    [](const std::vector<std::string> & interface_names, auto check_method, bool expected_result)
  {
    for (const auto & interface : interface_names)
    {
      EXPECT_EQ(check_method(interface), expected_result);
    }
  };

  auto check_interface_claiming = [&](
                                    const std::vector<std::string> & state_interface_names,
                                    const std::vector<std::string> & command_interface_names,
                                    bool expected_result)
  {
    std::vector<hardware_interface::LoanedStateInterface> states;
    std::vector<hardware_interface::LoanedCommandInterface> commands;

    if (expected_result)
    {
      for (const auto & key : state_interface_names)
      {
        EXPECT_NO_THROW(states.emplace_back(rm.claim_state_interface(key)));
      }
      for (const auto & key : command_interface_names)
      {
        EXPECT_NO_THROW(commands.emplace_back(rm.claim_command_interface(key)));
      }
    }
    else
    {
      for (const auto & key : state_interface_names)
      {
        EXPECT_ANY_THROW(states.emplace_back(rm.claim_state_interface(key)));
      }
      for (const auto & key : command_interface_names)
      {
        EXPECT_ANY_THROW(commands.emplace_back(rm.claim_command_interface(key)));
      }
    }

    check_interfaces(
      command_interface_names,
      std::bind(&TestableResourceManager::command_interface_is_claimed, &rm, _1), expected_result);
  };

  // All resources start as UNCONFIGURED - All interfaces are imported but not
  // available
  {
    check_interfaces(
      TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_exists, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), false);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), false);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
  }

  // Nothing can be claimed
  {
    check_interface_claiming(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES, TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES, false);
    check_interface_claiming(TEST_SENSOR_HARDWARE_STATE_INTERFACES, {}, false);
    check_interface_claiming(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES, false);
  }

  // When actuator is configured all interfaces become available
  configure_components(rm, {TEST_ACTUATOR_HARDWARE_NAME});
  {
    check_interfaces(
      {"joint1/position"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      {"joint1/max_velocity"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), false);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
  }

  // Can claim Actuator's interfaces
  {
    check_interface_claiming({}, {"joint1/position"}, true);
    check_interface_claiming(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES, {"joint1/max_velocity"}, true);
    check_interface_claiming(TEST_SENSOR_HARDWARE_STATE_INTERFACES, {}, false);
    check_interface_claiming(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES, false);
  }

  // When actuator is activated all state- and command- interfaces become
  // available
  activate_components(rm, {TEST_ACTUATOR_HARDWARE_NAME});
  {
    check_interfaces(
      TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), false);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
  }

  // Can claim all Actuator's state interfaces and command interfaces
  {
    check_interface_claiming(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES, TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES, true);
    check_interface_claiming(TEST_SENSOR_HARDWARE_STATE_INTERFACES, {}, false);
    check_interface_claiming(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES, false);
  }

  // Check if all interfaces still exits
  {
    check_interfaces(
      TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_exists, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
  }

  // When Sensor and System are configured their state-
  // and command- interfaces are available
  configure_components(rm, {TEST_SENSOR_HARDWARE_NAME, TEST_SYSTEM_HARDWARE_NAME});
  {
    check_interfaces(
      TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      {"joint2/velocity", "joint3/velocity"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      {"joint2/max_acceleration", "configuration/max_tcp_jerk"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
  }

  // Can claim:
  // - all Actuator's state interfaces and command interfaces
  // - sensor's state interfaces
  // - system's state and command interfaces
  {
    check_interface_claiming(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES, TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES, true);
    check_interface_claiming(TEST_SENSOR_HARDWARE_STATE_INTERFACES, {}, true);
    check_interface_claiming({}, {"joint2/velocity", "joint3/velocity"}, true);
    check_interface_claiming(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      {"joint2/max_acceleration", "configuration/max_tcp_jerk"}, true);
  }

  // All active - everything available
  activate_components(rm, {TEST_SENSOR_HARDWARE_NAME, TEST_SYSTEM_HARDWARE_NAME});
  {
    check_interfaces(
      TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
  }

  // Can claim everything
  // - actuator's state interfaces and command interfaces
  // - sensor's state interfaces
  // - system's state and non-moving command interfaces
  {
    check_interface_claiming(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES, TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES, true);
    check_interface_claiming(TEST_SENSOR_HARDWARE_STATE_INTERFACES, {}, true);
    check_interface_claiming(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES, true);
  }

  // When deactivated - movement interfaces are not available anymore
  deactivate_components(rm, {TEST_ACTUATOR_HARDWARE_NAME, TEST_SENSOR_HARDWARE_NAME});
  {
    check_interfaces(
      {"joint1/position"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      {"joint1/max_velocity"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
  }

  // Can claim everything
  // - actuator's state and command interfaces
  // - sensor's state interfaces
  // - system's state and command interfaces
  {
    check_interface_claiming({}, {"joint1/position"}, true);
    check_interface_claiming(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES, {"joint1/max_velocity"}, true);
    check_interface_claiming(TEST_SENSOR_HARDWARE_STATE_INTERFACES, {}, true);
    check_interface_claiming(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES, true);
  }

  // When sensor is cleaned up the interfaces are not available anymore
  cleanup_components(rm, {TEST_SENSOR_HARDWARE_NAME});
  {
    check_interfaces(
      {"joint1/position"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      {"joint1/max_velocity"},
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_is_available, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), false);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_is_available, &rm, _1), true);
  }

  // Can claim everything
  // - actuator's state and command interfaces
  // - no sensor's interface
  // - system's state and command interfaces
  {
    check_interface_claiming({}, {"joint1/position"}, true);
    check_interface_claiming(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES, {"joint1/max_velocity"}, true);
    check_interface_claiming(TEST_SENSOR_HARDWARE_STATE_INTERFACES, {}, false);
    check_interface_claiming(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES, true);
  }

  // Check if all interfaces still exits
  {
    check_interfaces(
      TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
      std::bind(&TestableResourceManager::command_interface_exists, &rm, _1), true);

    check_interfaces(
      TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SENSOR_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
    check_interfaces(
      TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
      std::bind(&TestableResourceManager::state_interface_exists, &rm, _1), true);
  }
}

TEST_F(ResourceManagerTest, managing_controllers_reference_interfaces)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);

  std::string CONTROLLER_NAME = "test_controller";
  std::vector<std::string> REFERENCE_INTERFACE_NAMES = {"input1", "input2", "input3"};
  std::vector<std::string> FULL_REFERENCE_INTERFACE_NAMES = {
    CONTROLLER_NAME + "/" + REFERENCE_INTERFACE_NAMES[0],
    CONTROLLER_NAME + "/" + REFERENCE_INTERFACE_NAMES[1],
    CONTROLLER_NAME + "/" + REFERENCE_INTERFACE_NAMES[2]};

  std::vector<hardware_interface::CommandInterface::SharedPtr> reference_interfaces;
  const std::vector<double> reference_interface_values = {1.0, 2.0, 3.0};

  for (size_t i = 0; i < REFERENCE_INTERFACE_NAMES.size(); ++i)
  {
    auto itf = std::make_shared<hardware_interface::CommandInterface>(
      CONTROLLER_NAME, REFERENCE_INTERFACE_NAMES[i]);
    std::ignore = itf->set_value(reference_interface_values[i]);
    reference_interfaces.push_back(itf);
  }

  rm.import_controller_reference_interfaces(CONTROLLER_NAME, reference_interfaces);

  ASSERT_THAT(
    rm.get_controller_reference_interface_names(CONTROLLER_NAME),
    testing::ElementsAreArray(FULL_REFERENCE_INTERFACE_NAMES));

  // check that all interfaces are imported properly
  for (const auto & interface : FULL_REFERENCE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.command_interface_exists(interface));
    EXPECT_FALSE(rm.command_interface_is_available(interface));
    EXPECT_FALSE(rm.command_interface_is_claimed(interface));
  }

  // make interface available
  rm.make_controller_reference_interfaces_available(CONTROLLER_NAME);
  for (const auto & interface : FULL_REFERENCE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.command_interface_exists(interface));
    EXPECT_TRUE(rm.command_interface_is_available(interface));
    EXPECT_FALSE(rm.command_interface_is_claimed(interface));
  }

  // try to make interfaces available from unknown controller
  EXPECT_THROW(
    rm.make_controller_reference_interfaces_available("unknown_controller"), std::out_of_range);

  // claim interfaces in a scope that deletes them after
  {
    auto claimed_itf1 = rm.claim_command_interface(FULL_REFERENCE_INTERFACE_NAMES[0]);
    auto claimed_itf3 = rm.claim_command_interface(FULL_REFERENCE_INTERFACE_NAMES[2]);

    for (const auto & interface : FULL_REFERENCE_INTERFACE_NAMES)
    {
      EXPECT_TRUE(rm.command_interface_exists(interface));
      EXPECT_TRUE(rm.command_interface_is_available(interface));
    }
    EXPECT_TRUE(rm.command_interface_is_claimed(FULL_REFERENCE_INTERFACE_NAMES[0]));
    EXPECT_FALSE(rm.command_interface_is_claimed(FULL_REFERENCE_INTERFACE_NAMES[1]));
    EXPECT_TRUE(rm.command_interface_is_claimed(FULL_REFERENCE_INTERFACE_NAMES[2]));

    // access interface value
    EXPECT_EQ(claimed_itf1.get_optional().value(), 1.0);
    EXPECT_EQ(claimed_itf3.get_optional().value(), 3.0);

    ASSERT_TRUE(claimed_itf1.set_value(11.1));
    ASSERT_TRUE(claimed_itf3.set_value(33.3));
    EXPECT_EQ(claimed_itf1.get_optional().value(), 11.1);
    EXPECT_EQ(claimed_itf3.get_optional().value(), 33.3);

    EXPECT_EQ(reference_interfaces[0]->get_optional().value(), 11.1);
    EXPECT_EQ(reference_interfaces[1]->get_optional().value(), 2.0);
    EXPECT_EQ(reference_interfaces[2]->get_optional().value(), 33.3);
  }

  // interfaces should be released now, but still managed by resource manager
  for (const auto & interface : FULL_REFERENCE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.command_interface_exists(interface));
    EXPECT_TRUE(rm.command_interface_is_available(interface));
    EXPECT_FALSE(rm.command_interface_is_claimed(interface));
  }

  // make interfaces unavailable
  rm.make_controller_reference_interfaces_unavailable(CONTROLLER_NAME);
  for (const auto & interface : FULL_REFERENCE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.command_interface_exists(interface));
    EXPECT_FALSE(rm.command_interface_is_available(interface));
    EXPECT_FALSE(rm.command_interface_is_claimed(interface));
  }

  // try to make interfaces unavailable from unknown controller
  EXPECT_THROW(
    rm.make_controller_reference_interfaces_unavailable("unknown_controller"), std::out_of_range);

  // Last written values should stay
  EXPECT_EQ(reference_interfaces[0]->get_optional().value(), 11.1);
  EXPECT_EQ(reference_interfaces[1]->get_optional().value(), 2.0);
  EXPECT_EQ(reference_interfaces[2]->get_optional().value(), 33.3);

  // DUPLICATE PREVENTION TEST

  // Count before first call (interfaces should NOT be available yet)
  size_t count_initial = rm.available_command_interfaces().size();

  // Make reference interfaces available (first call)
  rm.make_controller_reference_interfaces_available(CONTROLLER_NAME);

  // Count after first call
  size_t count_before = rm.available_command_interfaces().size();

  EXPECT_GT(count_before, count_initial) << "First call should have added interfaces";

  // Make available AGAIN - this should NOT create duplicates
  rm.make_controller_reference_interfaces_available(CONTROLLER_NAME);

  // Verify interfaces are still available after second call
  for (const auto & interface : FULL_REFERENCE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.command_interface_exists(interface));
    EXPECT_TRUE(rm.command_interface_is_available(interface));
  }

  // Count after - should be same as before
  size_t count_after = rm.available_command_interfaces().size();
  EXPECT_EQ(count_before, count_after) << "Duplicate reference interfaces detected!";

  // Verify all entries are unique
  EXPECT_TRUE(ros2_control::is_unique(rm.available_command_interfaces()));

  // Make unavailable
  rm.make_controller_reference_interfaces_unavailable(CONTROLLER_NAME);

  // remove reference interfaces from resource manager
  rm.remove_controller_reference_interfaces(CONTROLLER_NAME);

  // they should not exist in resource manager
  for (const auto & interface : FULL_REFERENCE_INTERFACE_NAMES)
  {
    EXPECT_FALSE(rm.command_interface_exists(interface));
    EXPECT_FALSE(rm.command_interface_is_available(interface));
  }

  // try to remove interfaces from unknown controller
  EXPECT_THROW(
    rm.make_controller_reference_interfaces_unavailable("unknown_controller"), std::out_of_range);
}

TEST_F(ResourceManagerTest, managing_controllers_state_interfaces)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf);

  std::string CONTROLLER_NAME = "test_controller";
  std::vector<std::string> STATE_INTERFACE_NAMES = {"state1", "state2", "state3"};
  std::vector<std::string> FULL_STATE_INTERFACE_NAMES = {
    CONTROLLER_NAME + "/" + STATE_INTERFACE_NAMES[0],
    CONTROLLER_NAME + "/" + STATE_INTERFACE_NAMES[1],
    CONTROLLER_NAME + "/" + STATE_INTERFACE_NAMES[2]};

  std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_interfaces;
  const std::vector<double> state_interface_values = {1.0, 2.0, 3.0};

  for (size_t i = 0; i < STATE_INTERFACE_NAMES.size(); ++i)
  {
    auto itf = std::make_shared<hardware_interface::StateInterface>(
      CONTROLLER_NAME, STATE_INTERFACE_NAMES[i]);
    std::ignore = itf->set_value(state_interface_values[i]);
    state_interfaces.push_back(itf);
  }

  rm.import_controller_exported_state_interfaces(CONTROLLER_NAME, state_interfaces);

  ASSERT_THAT(
    rm.get_controller_exported_state_interface_names(CONTROLLER_NAME),
    testing::ElementsAreArray(FULL_STATE_INTERFACE_NAMES));

  // check interfaces NOT available initially
  for (const auto & interface : FULL_STATE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.state_interface_exists(interface));
    EXPECT_FALSE(rm.state_interface_is_available(interface));
  }
  // Count before first make available call
  size_t count_initial = rm.available_state_interfaces().size();

  // make interface available
  rm.make_controller_exported_state_interfaces_available(CONTROLLER_NAME);
  for (const auto & interface : FULL_STATE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.state_interface_exists(interface));
    EXPECT_TRUE(rm.state_interface_is_available(interface));
  }

  // Verify first call changed the count
  size_t count_after_first = rm.available_state_interfaces().size();
  EXPECT_GT(count_after_first, count_initial) << "First call should have added interfaces";

  // DUPLICATE PREVENTION TEST

  // Count before second call
  size_t count_before = rm.available_state_interfaces().size();

  // Make available AGAIN - this should NOT create duplicates
  rm.make_controller_exported_state_interfaces_available(CONTROLLER_NAME);

  // Verify interfaces are still available after second call
  for (const auto & interface : FULL_STATE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.state_interface_exists(interface));
    EXPECT_TRUE(rm.state_interface_is_available(interface));
  }

  // Count after - should be same as before
  size_t count_after = rm.available_state_interfaces().size();
  EXPECT_EQ(count_before, count_after) << "Duplicate state interfaces detected!";

  // Verify all entries are unique
  EXPECT_TRUE(ros2_control::is_unique(rm.available_state_interfaces()));

  // Make unavailable
  rm.make_controller_exported_state_interfaces_unavailable(CONTROLLER_NAME);
  for (const auto & interface : FULL_STATE_INTERFACE_NAMES)
  {
    EXPECT_TRUE(rm.state_interface_exists(interface));
    EXPECT_FALSE(rm.state_interface_is_available(interface));
  }

  // remove
  rm.remove_controller_exported_state_interfaces(CONTROLLER_NAME);

  for (const auto & interface : FULL_STATE_INTERFACE_NAMES)
  {
    EXPECT_FALSE(rm.state_interface_exists(interface));
  }
}

class MockExecutor : public rclcpp::executors::SingleThreadedExecutor
{
public:
  explicit MockExecutor(const rclcpp::ExecutorOptions & options = rclcpp::ExecutorOptions())
  : rclcpp::executors::SingleThreadedExecutor(options)
  {
  }
  // cppcheck-suppress syntaxError
#if RCLCPP_VERSION_GTE(31, 0, 0)
  void add_node(
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr, bool notify) override
#else
  void add_node(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_ptr, bool notify) override
#endif
  {
    rclcpp::executors::SingleThreadedExecutor::add_node(node_ptr, notify);
    added_node_names.push_back(node_ptr->get_name());
  }
  std::vector<std::string> added_node_names;
};

TEST_F(ResourceManagerTest, hardware_nodes_are_added_to_mock_executor_on_load)
{
  auto mock_executor = std::make_shared<MockExecutor>();

  hardware_interface::ResourceManagerParams params;
  params.robot_description = ros2_control_test_assets::minimal_robot_urdf;
  params.clock = node_.get_clock();
  params.logger = node_.get_logger();
  params.executor = mock_executor;
  TestableResourceManager rm(params);
  auto to_lower = [](const std::string & s)
  {
    std::string result = s;
    std::transform(
      result.begin(), result.end(), result.begin(),
      [](unsigned char c) { return std::tolower(c); });
    return result;
  };
  EXPECT_THAT(
    mock_executor->added_node_names,
    testing::UnorderedElementsAre(
      to_lower(TEST_ACTUATOR_HARDWARE_NAME), to_lower(TEST_SENSOR_HARDWARE_NAME),
      to_lower(TEST_SYSTEM_HARDWARE_NAME)));
}

class ResourceManagerTestReadWriteError : public ResourceManagerTest
{
public:
  void setup_resource_manager_and_do_initial_checks()
  {
    rm = std::make_shared<TestableResourceManager>(
      node_, ros2_control_test_assets::minimal_robot_urdf, false);
    activate_components(*rm);

    auto status_map = rm->get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    claimed_itfs.push_back(
      rm->claim_command_interface(TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES[0]));
    claimed_itfs.push_back(rm->claim_command_interface(TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES[0]));

    check_if_interface_available(true, true);
    // with default values read and write should run without any problems
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }
    {
      auto [result, failed_hardware_names] = rm->write(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }
    check_if_interface_available(true, true);
  }

  // check if all interfaces are available
  void check_if_interface_available(const bool actuator_interfaces, const bool system_interfaces)
  {
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), system_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), system_interfaces);
    }
  };

  using FunctionT =
    std::function<hardware_interface::HardwareReadWriteStatus(rclcpp::Time, rclcpp::Duration)>;

  void check_read_or_write_failure(
    FunctionT method_that_fails, FunctionT other_method, const double fail_value)
  {
    // define state to set components to
    rclcpp_lifecycle::State state_active(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      hardware_interface::lifecycle_state_names::ACTIVE);

    // read failure for TEST_ACTUATOR_HARDWARE_NAME
    ASSERT_TRUE(claimed_itfs[0].set_value(fail_value));
    ASSERT_TRUE(claimed_itfs[1].set_value(fail_value - 10.0));
    {
      auto [result, failed_hardware_names] = method_that_fails(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::ERROR);
      EXPECT_FALSE(failed_hardware_names.empty());
      ASSERT_THAT(
        failed_hardware_names,
        testing::ElementsAreArray(std::vector<std::string>({TEST_ACTUATOR_HARDWARE_NAME})));
      auto status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(false, true);
      rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_active);
      status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(true, true);
    }
    // write is sill OK
    {
      auto [result, failed_hardware_names] = other_method(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      check_if_interface_available(true, true);
    }

    // read failure for TEST_SYSTEM_HARDWARE_NAME
    ASSERT_TRUE(claimed_itfs[0].set_value(fail_value - 10.0));
    ASSERT_TRUE(claimed_itfs[1].set_value(fail_value));
    {
      auto [result, failed_hardware_names] = method_that_fails(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::ERROR);
      EXPECT_FALSE(failed_hardware_names.empty());
      ASSERT_THAT(
        failed_hardware_names,
        testing::ElementsAreArray(std::vector<std::string>({TEST_SYSTEM_HARDWARE_NAME})));
      auto status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
      check_if_interface_available(true, false);
      rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_active);
      status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(true, true);
    }
    // write is sill OK
    {
      auto [result, failed_hardware_names] = other_method(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      check_if_interface_available(true, true);
    }

    // read failure for both, TEST_ACTUATOR_HARDWARE_NAME and
    // TEST_SYSTEM_HARDWARE_NAME
    ASSERT_TRUE(claimed_itfs[0].set_value(fail_value));
    ASSERT_TRUE(claimed_itfs[1].set_value(fail_value));
    {
      auto [result, failed_hardware_names] = method_that_fails(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::ERROR);
      EXPECT_FALSE(failed_hardware_names.empty());
      ASSERT_THAT(
        failed_hardware_names,
        testing::ElementsAreArray(
          std::vector<std::string>({TEST_ACTUATOR_HARDWARE_NAME, TEST_SYSTEM_HARDWARE_NAME})));
      auto status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
      check_if_interface_available(false, false);
      rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_active);
      rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_active);
      status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(true, true);
    }
    // write is sill OK
    {
      auto [result, failed_hardware_names] = other_method(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      check_if_interface_available(true, true);
    }
  }

  void check_write_deactivate(
    FunctionT method_that_deactivates, FunctionT other_method, const double deactivate_value)
  {
    // define state to set components to
    rclcpp_lifecycle::State state_active(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      hardware_interface::lifecycle_state_names::ACTIVE);

    // deactivate for TEST_ACTUATOR_HARDWARE_NAME
    ASSERT_TRUE(claimed_itfs[0].set_value(deactivate_value));
    ASSERT_TRUE(claimed_itfs[1].set_value(deactivate_value - 10.0));
    {
      // deactivate on error
      auto [result, failed_hardware_names] = method_that_deactivates(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::DEACTIVATE);
      EXPECT_TRUE(!failed_hardware_names.empty());
      auto status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(true, true);

      // reactivate
      rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_active);
      status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(true, true);
    }
    // write is sill OK
    {
      auto [result, failed_hardware_names] = other_method(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      check_if_interface_available(true, true);
    }

    // deactivate for TEST_SYSTEM_HARDWARE_NAME
    ASSERT_TRUE(claimed_itfs[0].set_value(deactivate_value - 10.0));
    ASSERT_TRUE(claimed_itfs[1].set_value(deactivate_value));
    {
      // deactivate on flag
      auto [result, failed_hardware_names] = method_that_deactivates(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::DEACTIVATE);
      EXPECT_TRUE(!failed_hardware_names.empty());
      auto status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
      check_if_interface_available(true, true);
      // re-activate
      rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_active);
      status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(true, true);
    }
    // write is sill OK
    {
      auto [result, failed_hardware_names] = other_method(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      check_if_interface_available(true, true);
    }

    // deactivate both, TEST_ACTUATOR_HARDWARE_NAME and
    // TEST_SYSTEM_HARDWARE_NAME
    ASSERT_TRUE(claimed_itfs[0].set_value(deactivate_value));
    ASSERT_TRUE(claimed_itfs[1].set_value(deactivate_value));
    {
      // deactivate on flag
      auto [result, failed_hardware_names] = method_that_deactivates(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::DEACTIVATE);
      EXPECT_TRUE(!failed_hardware_names.empty());
      auto status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
      check_if_interface_available(true, true);
      // re-activate
      rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_active);
      rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_active);
      status_map = rm->get_components_status();
      EXPECT_EQ(
        status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      EXPECT_EQ(
        status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      check_if_interface_available(true, true);
    }
    // write is sill OK
    {
      auto [result, failed_hardware_names] = other_method(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      check_if_interface_available(true, true);
    }
  }

public:
  std::shared_ptr<TestableResourceManager> rm;
  std::vector<hardware_interface::LoanedCommandInterface> claimed_itfs;

  const rclcpp::Time time = rclcpp::Time(0);
  const rclcpp::Duration duration = rclcpp::Duration::from_seconds(0.01);

  // values to set to hardware to simulate failure on read and write
};

TEST_F(ResourceManagerTestReadWriteError, handle_error_on_hardware_read)
{
  setup_resource_manager_and_do_initial_checks();

  using namespace std::placeholders;
  // check read methods failures
  check_read_or_write_failure(
    std::bind(&TestableResourceManager::read, rm, _1, _2),
    std::bind(&TestableResourceManager::write, rm, _1, _2), test_constants::READ_FAIL_VALUE);
}

TEST_F(ResourceManagerTestReadWriteError, handle_error_on_hardware_write)
{
  setup_resource_manager_and_do_initial_checks();

  using namespace std::placeholders;
  // check write methods failures
  check_read_or_write_failure(
    std::bind(&TestableResourceManager::write, rm, _1, _2),
    std::bind(&TestableResourceManager::read, rm, _1, _2), test_constants::WRITE_FAIL_VALUE);
}

TEST_F(ResourceManagerTestReadWriteError, handle_deactivate_on_hardware_read)
{
  setup_resource_manager_and_do_initial_checks();

  using namespace std::placeholders;
  // check read methods failures (DEACTIVATE is the same as ERROR on read)
  check_read_or_write_failure(
    std::bind(&TestableResourceManager::read, rm, _1, _2),
    std::bind(&TestableResourceManager::write, rm, _1, _2), test_constants::READ_DEACTIVATE_VALUE);
}

TEST_F(ResourceManagerTestReadWriteError, handle_deactivate_on_hardware_write)
{
  setup_resource_manager_and_do_initial_checks();

  using namespace std::placeholders;
  // check write methods failures
  check_write_deactivate(
    std::bind(&TestableResourceManager::write, rm, _1, _2),
    std::bind(&TestableResourceManager::read, rm, _1, _2), test_constants::WRITE_DEACTIVATE_VALUE);
}

TEST_F(ResourceManagerTest, test_caching_of_controllers_to_hardware)
{
  TestableResourceManager rm(node_, ros2_control_test_assets::minimal_robot_urdf, false);
  activate_components(rm);

  static const std::string TEST_CONTROLLER_ACTUATOR_NAME = "test_controller_actuator";
  static const std::string TEST_CONTROLLER_SYSTEM_NAME = "test_controller_system";
  static const std::string TEST_BROADCASTER_ALL_NAME = "test_broadcaster_all";
  static const std::string TEST_BROADCASTER_SENSOR_NAME = "test_broadcaster_sensor";

  rm.cache_controller_to_hardware(
    TEST_CONTROLLER_ACTUATOR_NAME, TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES);
  rm.cache_controller_to_hardware(
    TEST_BROADCASTER_ALL_NAME, TEST_ACTUATOR_HARDWARE_STATE_INTERFACES);

  rm.cache_controller_to_hardware(
    TEST_CONTROLLER_SYSTEM_NAME, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES);
  rm.cache_controller_to_hardware(TEST_BROADCASTER_ALL_NAME, TEST_SYSTEM_HARDWARE_STATE_INTERFACES);

  rm.cache_controller_to_hardware(
    TEST_BROADCASTER_SENSOR_NAME, TEST_SENSOR_HARDWARE_STATE_INTERFACES);
  rm.cache_controller_to_hardware(TEST_BROADCASTER_ALL_NAME, TEST_SENSOR_HARDWARE_STATE_INTERFACES);

  {
    auto controllers = rm.get_cached_controllers_to_hardware(TEST_ACTUATOR_HARDWARE_NAME);
    ASSERT_THAT(
      controllers,
      testing::ElementsAreArray(
        std::vector<std::string>({TEST_CONTROLLER_ACTUATOR_NAME, TEST_BROADCASTER_ALL_NAME})));
  }

  {
    auto controllers = rm.get_cached_controllers_to_hardware(TEST_SYSTEM_HARDWARE_NAME);
    ASSERT_THAT(
      controllers,
      testing::ElementsAreArray(
        std::vector<std::string>({TEST_CONTROLLER_SYSTEM_NAME, TEST_BROADCASTER_ALL_NAME})));
  }

  {
    auto controllers = rm.get_cached_controllers_to_hardware(TEST_SENSOR_HARDWARE_NAME);
    ASSERT_THAT(
      controllers,
      testing::ElementsAreArray(
        std::vector<std::string>({TEST_BROADCASTER_SENSOR_NAME, TEST_BROADCASTER_ALL_NAME})));
  }
}

class ResourceManagerTestReadWriteDifferentReadWriteRate : public ResourceManagerTest
{
public:
  void setup_resource_manager_and_do_initial_checks(bool async_components)
  {
    const auto minimal_robot_urdf_with_different_hw_rw_rate_with_async =
      std::string(ros2_control_test_assets::urdf_head) +
      std::string(ros2_control_test_assets::hardware_resources_with_different_rw_rates_with_async) +
      std::string(ros2_control_test_assets::urdf_tail);
    const std::string urdf =
      async_components ? minimal_robot_urdf_with_different_hw_rw_rate_with_async
                       : ros2_control_test_assets::minimal_robot_urdf_with_different_hw_rw_rate;
    rm = std::make_shared<TestableResourceManager>(node_, urdf, false);
    activate_components(*rm);

    cm_update_rate_ = 100u;  // The default value inside
    time = node_.get_clock()->now();

    auto status_map = rm->get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    // read/write_rate
    EXPECT_EQ(status_map[TEST_ACTUATOR_HARDWARE_NAME].rw_rate, 50u);
    EXPECT_EQ(status_map[TEST_SENSOR_HARDWARE_NAME].rw_rate, 20u);
    EXPECT_EQ(status_map[TEST_SYSTEM_HARDWARE_NAME].rw_rate, 25u);

    actuator_rw_rate_ = status_map[TEST_ACTUATOR_HARDWARE_NAME].rw_rate;
    system_rw_rate_ = status_map[TEST_SYSTEM_HARDWARE_NAME].rw_rate;

    actuator_is_async_ = status_map[TEST_ACTUATOR_HARDWARE_NAME].is_async;
    system_is_async_ = status_map[TEST_SYSTEM_HARDWARE_NAME].is_async;

    claimed_itfs.push_back(
      rm->claim_command_interface(TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES[0]));
    claimed_itfs.push_back(rm->claim_command_interface(TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES[0]));

    state_itfs.push_back(rm->claim_state_interface(TEST_ACTUATOR_HARDWARE_STATE_INTERFACES[1]));
    state_itfs.push_back(rm->claim_state_interface(TEST_SYSTEM_HARDWARE_STATE_INTERFACES[1]));

    check_if_interface_available(true, true);
    // with default values read and write should run without any problems
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }
    {
      ASSERT_TRUE(claimed_itfs[0].set_value(10.0));
      ASSERT_TRUE(claimed_itfs[1].set_value(20.0));
      auto [result, failed_hardware_names] = rm->write(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }

    time = time + duration;
    check_if_interface_available(true, true);
  }

  // check if all interfaces are available
  void check_if_interface_available(const bool actuator_interfaces, const bool system_interfaces)
  {
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), system_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), system_interfaces);
    }
  };

  using FunctionT =
    std::function<hardware_interface::HardwareReadWriteStatus(rclcpp::Time, rclcpp::Duration)>;

  void check_read_and_write_cycles(bool test_for_changing_values, bool is_write_active)
  {
    double prev_act_state_value = state_itfs[0].get_optional().value();
    double prev_system_state_value = state_itfs[1].get_optional().value();

    for (size_t i = 1; i < 100; i++)
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      if (i % (cm_update_rate_ / system_rw_rate_) == 0 && test_for_changing_values)
      {
        // The values are computations exactly within the test_components
        prev_system_state_value = claimed_itfs[1].get_optional().value() / 2.0;
        ASSERT_TRUE(claimed_itfs[1].set_value(claimed_itfs[1].get_optional().value() + 20.0));
      }
      if (i % (cm_update_rate_ / actuator_rw_rate_) == 0 && test_for_changing_values)
      {
        // The values are computations exactly within the test_components
        prev_act_state_value = claimed_itfs[0].get_optional().value() / 2.0;
        ASSERT_TRUE(claimed_itfs[0].set_value(claimed_itfs[0].get_optional().value() + 10.0));
      }
      // Even though we skip some read and write iterations, the state interfaces should be the same
      // as previous updated one until the next cycle
      if (actuator_is_async_)
      {
        // check it is either the previous value or the new one
        EXPECT_THAT(
          state_itfs[0].get_optional().value(), testing::AnyOf(
                                                  testing::DoubleEq(prev_act_state_value),
                                                  testing::DoubleEq(prev_act_state_value + 5.0)));
      }
      else
      {
        ASSERT_EQ(state_itfs[0].get_optional().value(), prev_act_state_value);
      }
      if (system_is_async_)
      {
        // check it is either the previous value or the new one
        EXPECT_THAT(
          state_itfs[1].get_optional().value(),
          testing::AnyOf(
            testing::DoubleEq(prev_system_state_value),
            testing::DoubleEq(prev_system_state_value + 10.0)));
      }
      else
      {
        ASSERT_EQ(state_itfs[1].get_optional().value(), prev_system_state_value);
      }
      auto [write_result, failed_hardware_names_write] = rm->write(time, duration);
      EXPECT_EQ(write_result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_write.empty());

      if (test_for_changing_values && is_write_active)
      {
        auto status_map = rm->get_components_status();
        auto check_periodicity = [&](const std::string & component_name, unsigned int rate)
        {
          // async cycle periods are reported on the trigger after the cycle ran, so wait one more
          // cycle before the first measurement is available
          if (i > 2 * (cm_update_rate_ / rate))
          {
            const double expec_read_execution_time = (1.e6 / (3 * rate)) + 200.0;
            const double expec_write_execution_time = (1.e6 / (6 * rate)) + 200.0;
            EXPECT_LT(
              status_map[component_name].read_statistics->execution_time.get_statistics().average,
              execution_time_upper_bound(expec_read_execution_time));
            EXPECT_LT(
              status_map[component_name].read_statistics->periodicity.get_statistics().average,
              timing_upper_bound(1.2 * rate));
            EXPECT_THAT(
              status_map[component_name].read_statistics->periodicity.get_statistics().min,
              testing::AllOf(
                testing::Ge(timing_lower_bound(0.5 * rate)),
                testing::Lt(timing_upper_bound(1.2 * rate))));
            EXPECT_THAT(
              status_map[component_name].read_statistics->periodicity.get_statistics().max,
              testing::AllOf(
                testing::Ge(timing_lower_bound(0.75 * rate)),
                testing::Lt(timing_upper_bound(2.0 * rate))));

            EXPECT_LT(
              status_map[component_name].write_statistics->execution_time.get_statistics().average,
              execution_time_upper_bound(expec_write_execution_time));
            EXPECT_LT(
              status_map[component_name].write_statistics->periodicity.get_statistics().average,
              timing_upper_bound(1.2 * rate));
            EXPECT_THAT(
              status_map[component_name].write_statistics->periodicity.get_statistics().min,
              testing::AllOf(
                testing::Ge(timing_lower_bound(0.5 * rate)),
                testing::Lt(timing_upper_bound(1.2 * rate))));
            EXPECT_THAT(
              status_map[component_name].write_statistics->periodicity.get_statistics().max,
              testing::AllOf(
                testing::Ge(timing_lower_bound(0.75 * rate)),
                testing::Lt(timing_upper_bound(2.0 * rate))));
          }
        };

        check_periodicity(TEST_ACTUATOR_HARDWARE_NAME, actuator_rw_rate_);
        check_periodicity(TEST_SYSTEM_HARDWARE_NAME, system_rw_rate_);
      }
      node_.get_clock()->sleep_until(time + duration);
      time = node_.get_clock()->now();
    }
  }

public:
  std::shared_ptr<TestableResourceManager> rm;
  unsigned int actuator_rw_rate_, system_rw_rate_, cm_update_rate_;
  bool actuator_is_async_, system_is_async_;
  std::vector<hardware_interface::LoanedCommandInterface> claimed_itfs;
  std::vector<hardware_interface::LoanedStateInterface> state_itfs;

  rclcpp::Time time = rclcpp::Time(1657232, 0);
  const rclcpp::Duration duration = rclcpp::Duration::from_seconds(0.01);

  // values to set to hardware to simulate failure on read and write
};

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_activate)
{
  setup_resource_manager_and_do_initial_checks(false);

  check_read_and_write_cycles(true, true);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_activate_with_async)
{
  setup_resource_manager_and_do_initial_checks(true);

  check_read_and_write_cycles(true, true);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_deactivate)
{
  setup_resource_manager_and_do_initial_checks(false);

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_inactive);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_inactive);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_inactive);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  check_read_and_write_cycles(true, false);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_deactivate_with_async)
{
  setup_resource_manager_and_do_initial_checks(true);

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_inactive);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_inactive);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_inactive);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  check_read_and_write_cycles(true, false);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_unconfigured)
{
  setup_resource_manager_and_do_initial_checks(false);

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_unconfigured);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_unconfigured);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_unconfigured);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  check_read_and_write_cycles(false, false);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_unconfigured_with_async)
{
  setup_resource_manager_and_do_initial_checks(true);

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_unconfigured);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_unconfigured);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_unconfigured);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  check_read_and_write_cycles(false, false);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_finalized)
{
  setup_resource_manager_and_do_initial_checks(false);

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_finalized(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED,
    hardware_interface::lifecycle_state_names::FINALIZED);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_finalized);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_finalized);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_finalized);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);

  check_read_and_write_cycles(false, false);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_on_finalized_with_async)
{
  setup_resource_manager_and_do_initial_checks(true);

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_finalized(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED,
    hardware_interface::lifecycle_state_names::FINALIZED);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_finalized);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_finalized);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_finalized);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);

  check_read_and_write_cycles(false, false);
}

TEST_F(
  ResourceManagerTestReadWriteDifferentReadWriteRate,
  test_components_with_different_read_write_freq_not_exact_timing)
{
  setup_resource_manager_and_do_initial_checks(false);

  const auto test_jitter = std::chrono::milliseconds{1};

  const auto read = [&]()
  {
    const auto [result, failed_hardware_names] = rm->read(time, duration);
    EXPECT_EQ(result, hardware_interface::return_type::OK);
    EXPECT_TRUE(failed_hardware_names.empty());
  };
  const auto write = [&]()
  {
    const auto [result, failed_hardware_names] = rm->write(time, duration);
    EXPECT_EQ(result, hardware_interface::return_type::OK);
    EXPECT_TRUE(failed_hardware_names.empty());
  };

  // t = 1 * duration
  // State interface should not update
  read();
  EXPECT_DOUBLE_EQ(state_itfs[0].get_optional().value(), 0.0);
  EXPECT_TRUE(claimed_itfs[0].set_value(10.0));
  write();
  node_.get_clock()->sleep_until(time + duration + test_jitter);
  time = node_.get_clock()->now();

  // t = 2 * duration + test_jitter
  // State interface should update
  read();
  EXPECT_DOUBLE_EQ(state_itfs[0].get_optional().value(), 5.0);
  EXPECT_TRUE(claimed_itfs[0].set_value(20.0));
  write();
  node_.get_clock()->sleep_until(time + duration - test_jitter);
  time = node_.get_clock()->now();

  // t = 3 * duration
  // State interface should not update
  read();
  EXPECT_DOUBLE_EQ(state_itfs[0].get_optional().value(), 5.0);
  EXPECT_TRUE(claimed_itfs[0].set_value(30.0));
  write();
  node_.get_clock()->sleep_until(time + duration - test_jitter);
  time = node_.get_clock()->now();

  // t = 4 * duration - test_jitter
  // State interface should update
  read();
  EXPECT_DOUBLE_EQ(state_itfs[0].get_optional().value(), 15.0);
}

class ResourceManagerTestAsyncReadWrite : public ResourceManagerTest
{
public:
  void setup_resource_manager_and_do_initial_checks()
  {
    const auto minimal_robot_urdf_async =
      std::string(ros2_control_test_assets::urdf_head) +
      std::string(ros2_control_test_assets::async_hardware_resources) +
      std::string(ros2_control_test_assets::urdf_tail);
    rm = std::make_shared<TestableResourceManager>(node_, minimal_robot_urdf_async, false);
    activate_components(*rm);

    time = node_.get_clock()->now();
    auto status_map = rm->get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    // Check that all the components are async
    ASSERT_TRUE(status_map[TEST_ACTUATOR_HARDWARE_NAME].is_async);
    ASSERT_TRUE(status_map[TEST_SYSTEM_HARDWARE_NAME].is_async);
    ASSERT_TRUE(status_map[TEST_SENSOR_HARDWARE_NAME].is_async);

    claimed_itfs.push_back(
      rm->claim_command_interface(TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES[0]));
    claimed_itfs.push_back(rm->claim_command_interface(TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES[0]));

    state_itfs.push_back(rm->claim_state_interface(TEST_ACTUATOR_HARDWARE_STATE_INTERFACES[1]));
    state_itfs.push_back(rm->claim_state_interface(TEST_SYSTEM_HARDWARE_STATE_INTERFACES[1]));

    auto check_statistics_for_nan = [&](const std::string & component_name)
    {
      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].read_statistics->periodicity.get_statistics().average));
      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].write_statistics->periodicity.get_statistics().average));

      EXPECT_TRUE(
        std::isnan(status_map[component_name].read_statistics->periodicity.get_statistics().min));
      EXPECT_TRUE(
        std::isnan(status_map[component_name].write_statistics->periodicity.get_statistics().min));

      EXPECT_TRUE(
        std::isnan(status_map[component_name].read_statistics->periodicity.get_statistics().max));
      EXPECT_TRUE(
        std::isnan(status_map[component_name].write_statistics->periodicity.get_statistics().max));

      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].read_statistics->execution_time.get_statistics().average));
      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].write_statistics->execution_time.get_statistics().average));

      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].read_statistics->execution_time.get_statistics().min));
      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].write_statistics->execution_time.get_statistics().min));

      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].read_statistics->execution_time.get_statistics().max));
      EXPECT_TRUE(
        std::isnan(
          status_map[component_name].write_statistics->execution_time.get_statistics().max));
    };

    check_statistics_for_nan(TEST_ACTUATOR_HARDWARE_NAME);
    check_statistics_for_nan(TEST_SYSTEM_HARDWARE_NAME);

    check_if_interface_available(true, true);
    // with default values read and write should run without any problems
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_THAT(failed_hardware_names, testing::IsEmpty());
    }
    {
      // claimed_itfs[0].set_value(10.0);
      // claimed_itfs[1].set_value(20.0);
      auto [result, failed_hardware_names] = rm->write(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_THAT(failed_hardware_names, testing::IsEmpty());
    }
    node_.get_clock()->sleep_until(time + duration);
    time = node_.get_clock()->now();
    check_if_interface_available(true, true);
  }

  // check if all interfaces are available
  void check_if_interface_available(const bool actuator_interfaces, const bool system_interfaces)
  {
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), system_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), system_interfaces);
    }
  };

  void check_read_and_write_cycles(bool check_for_updated_values, bool is_write_active)
  {
    double prev_act_state_value = state_itfs[0].get_optional().value();
    double prev_system_state_value = state_itfs[1].get_optional().value();
    const double actuator_increment = 10.0;
    const double system_increment = 20.0;
    for (size_t i = 1; i < 100; i++)
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
      // The values are computations exactly within the test_components
      if (check_for_updated_values)
      {
        prev_system_state_value = claimed_itfs[1].get_optional().value() / 2.0;
        prev_act_state_value = claimed_itfs[0].get_optional().value() / 2.0;
      }
      ASSERT_TRUE(
        claimed_itfs[0].set_value(claimed_itfs[0].get_optional().value() + actuator_increment));
      ASSERT_TRUE(
        claimed_itfs[1].set_value(claimed_itfs[1].get_optional().value() + system_increment));
      // This is needed to account for any missing hits to the read and write cycles as the tests
      // are going to be run on a non-RT operating system
      ASSERT_NEAR(
        state_itfs[0].get_optional().value(), prev_act_state_value, actuator_increment / 2.0);
      ASSERT_NEAR(
        state_itfs[1].get_optional().value(), prev_system_state_value, system_increment / 2.0);
      auto [write_result, failed_hardware_names_write] = rm->write(time, duration);
      EXPECT_EQ(write_result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_write.empty());
      node_.get_clock()->sleep_until(time + duration);
      time = node_.get_clock()->now();
    }

    auto status_map = rm->get_components_status();
    auto check_periodicity = [&](const std::string & component_name, unsigned int rate)
    {
      EXPECT_LT(
        status_map[component_name].read_statistics->periodicity.get_statistics().average,
        timing_upper_bound(1.2 * rate));
      EXPECT_THAT(
        status_map[component_name].read_statistics->periodicity.get_statistics().min,
        testing::AllOf(
          testing::Ge(timing_lower_bound(0.4 * rate)),
          testing::Lt(timing_upper_bound(1.2 * rate))));
      EXPECT_THAT(
        status_map[component_name].read_statistics->periodicity.get_statistics().max,
        testing::AllOf(
          testing::Ge(timing_lower_bound(0.75 * rate)),
          testing::Lt(timing_upper_bound(2.0 * rate))));

      EXPECT_LT(
        status_map[component_name].write_statistics->periodicity.get_statistics().average,
        timing_upper_bound(1.2 * rate));
      EXPECT_THAT(
        status_map[component_name].write_statistics->periodicity.get_statistics().min,
        testing::AllOf(
          testing::Ge(timing_lower_bound(0.4 * rate)),
          testing::Lt(timing_upper_bound(1.2 * rate))));
      EXPECT_THAT(
        status_map[component_name].write_statistics->periodicity.get_statistics().max,
        testing::AllOf(
          testing::Ge(timing_lower_bound(0.75 * rate)),
          testing::Lt(timing_upper_bound(2.0 * rate))));
    };

    if (check_for_updated_values && is_write_active)
    {
      const unsigned int rw_rate = 100u;
      const double expec_read_execution_time = (1.e6 / (3 * rw_rate)) + 200.0;
      const double expec_write_execution_time = (1.e6 / (6 * rw_rate)) + 200.0;
      check_periodicity(TEST_ACTUATOR_HARDWARE_NAME, rw_rate);
      check_periodicity(TEST_SYSTEM_HARDWARE_NAME, rw_rate);
      EXPECT_LT(
        status_map[TEST_ACTUATOR_HARDWARE_NAME]
          .read_statistics->execution_time.get_statistics()
          .average,
        execution_time_upper_bound(expec_read_execution_time));
      EXPECT_LT(
        status_map[TEST_ACTUATOR_HARDWARE_NAME]
          .write_statistics->execution_time.get_statistics()
          .average,
        execution_time_upper_bound(expec_write_execution_time));
      EXPECT_LT(
        status_map[TEST_SYSTEM_HARDWARE_NAME]
          .read_statistics->execution_time.get_statistics()
          .average,
        execution_time_upper_bound(expec_read_execution_time));
      EXPECT_LT(
        status_map[TEST_SYSTEM_HARDWARE_NAME]
          .write_statistics->execution_time.get_statistics()
          .average,
        execution_time_upper_bound(expec_write_execution_time));
    }
  }

public:
  std::shared_ptr<TestableResourceManager> rm;
  unsigned int actuator_rw_rate_, system_rw_rate_, cm_update_rate_;
  std::vector<hardware_interface::LoanedCommandInterface> claimed_itfs;
  std::vector<hardware_interface::LoanedStateInterface> state_itfs;

  rclcpp::Time time = rclcpp::Time(1657232, 0);
  const rclcpp::Duration duration = rclcpp::Duration::from_seconds(0.01);
};

TEST_F(ResourceManagerTestAsyncReadWrite, test_components_with_async_components_on_activate)
{
  setup_resource_manager_and_do_initial_checks();
  check_read_and_write_cycles(true, true);
}

TEST_F(ResourceManagerTestAsyncReadWrite, test_components_with_async_components_on_deactivate)
{
  setup_resource_manager_and_do_initial_checks();

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_inactive);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_inactive);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_inactive);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  check_read_and_write_cycles(true, false);
}

TEST_F(ResourceManagerTestAsyncReadWrite, test_components_with_async_components_on_unconfigured)
{
  setup_resource_manager_and_do_initial_checks();

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_unconfigured(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    hardware_interface::lifecycle_state_names::UNCONFIGURED);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_unconfigured);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_unconfigured);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_unconfigured);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  check_read_and_write_cycles(false, false);
}

TEST_F(ResourceManagerTestAsyncReadWrite, test_components_with_async_components_on_finalized)
{
  setup_resource_manager_and_do_initial_checks();

  // Now deactivate all the components and test the same as above
  rclcpp_lifecycle::State state_finalized(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED,
    hardware_interface::lifecycle_state_names::FINALIZED);
  rm->set_component_state(TEST_SYSTEM_HARDWARE_NAME, state_finalized);
  rm->set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_finalized);
  rm->set_component_state(TEST_SENSOR_HARDWARE_NAME, state_finalized);

  auto status_map = rm->get_components_status();
  EXPECT_EQ(
    status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_EQ(
    status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  EXPECT_EQ(
    status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);

  check_read_and_write_cycles(false, false);
}

class ResourceManagerTestCommandLimitEnforcement : public ResourceManagerTest
{
public:
  void setup_resource_manager_and_do_initial_checks()
  {
    rm = std::make_shared<TestableResourceManager>(
      node_, ros2_control_test_assets::minimal_robot_urdf, false);
    rm->import_joint_limiters(ros2_control_test_assets::minimal_robot_urdf);
    activate_components(*rm);

    cm_update_rate_ = 100u;  // The default value inside
    time = node_.get_clock()->now();

    auto status_map = rm->get_components_status();
    EXPECT_EQ(
      status_map[TEST_ACTUATOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SYSTEM_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    EXPECT_EQ(
      status_map[TEST_SENSOR_HARDWARE_NAME].state.id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    claimed_itfs.push_back(
      rm->claim_command_interface(TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES[0]));
    claimed_itfs.push_back(rm->claim_command_interface(TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES[0]));

    state_itfs.push_back(rm->claim_state_interface(TEST_ACTUATOR_HARDWARE_STATE_INTERFACES[1]));
    state_itfs.push_back(rm->claim_state_interface(TEST_SYSTEM_HARDWARE_STATE_INTERFACES[1]));
    state_itfs.push_back(rm->claim_state_interface(TEST_ACTUATOR_HARDWARE_STATE_INTERFACES[0]));

    check_if_interface_available(true, true);
    // with default values read and write should run without any problems
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }
    {
      ASSERT_TRUE(claimed_itfs[0].set_value(10.0));
      ASSERT_TRUE(claimed_itfs[1].set_value(20.0));
      auto [result, failed_hardware_names] = rm->write(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }

    time = time + duration;
    check_if_interface_available(true, true);
  }

  // check if all interfaces are available
  void check_if_interface_available(const bool actuator_interfaces, const bool system_interfaces)
  {
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), actuator_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES)
    {
      EXPECT_EQ(rm->command_interface_is_available(interface), system_interfaces);
    }
    for (const auto & interface : TEST_SYSTEM_HARDWARE_STATE_INTERFACES)
    {
      EXPECT_EQ(rm->state_interface_is_available(interface), system_interfaces);
    }
  };

  void check_limit_enforcement()
  {
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());

      ASSERT_TRUE(claimed_itfs[0].set_value(2.0));
      ASSERT_TRUE(claimed_itfs[1].set_value(-4.0));

      auto [write_result, failed_hardware_names_write] = rm->write(time, duration);
      EXPECT_EQ(write_result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_write.empty());
      node_.get_clock()->sleep_until(time + duration);
      time = node_.get_clock()->now();
    }
    for (size_t i = 1; i < 100; i++)
    {
      // read now and check that without limit enforcement the values are half of command as this is
      // the logic implemented in test components
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());

      EXPECT_EQ(state_itfs[0].get_optional().value(), 1.0);
      EXPECT_EQ(state_itfs[1].get_optional().value(), -2.0);
      auto [write_result, failed_hardware_names_write] = rm->write(time, duration);
      EXPECT_TRUE(write_result == hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_write.empty());
      node_.get_clock()->sleep_until(time + duration);
      time = node_.get_clock()->now();
    }

    // Let's enforce for one loop and then run the read and write again and reset interfaces to zero
    // state
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());

      EXPECT_EQ(state_itfs[0].get_optional().value(), 1.0);
      EXPECT_EQ(state_itfs[1].get_optional().value(), -2.0);

      EXPECT_EQ(claimed_itfs[0].get_optional().value(), 2.0);
      EXPECT_EQ(claimed_itfs[1].get_optional().value(), -4.0);
      ASSERT_TRUE(claimed_itfs[0].set_value(0.0));
      ASSERT_TRUE(claimed_itfs[1].set_value(0.0));
      EXPECT_EQ(claimed_itfs[0].get_optional().value(), 0.0);
      EXPECT_EQ(claimed_itfs[1].get_optional().value(), 0.0);

      // enforcing limits
      rm->enforce_command_limits(duration);

      ASSERT_NEAR(state_itfs[2].get_optional().value(), 1.05, 0.00001);
      // It is using the actual velocity 1.05 to limit the claimed_itf
      EXPECT_NEAR(claimed_itfs[0].get_optional().value(), 1.048, 0.00001);
      EXPECT_EQ(claimed_itfs[1].get_optional().value(), 0.0);

      auto [write_result, failed_hardware_names_write] = rm->write(time, duration);
      EXPECT_EQ(write_result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_write.empty());
      node_.get_clock()->sleep_until(time + duration);
      time = node_.get_clock()->now();

      auto [read_result, failed_hardware_names_read] = rm->read(time, duration);
      EXPECT_EQ(read_result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_read.empty());

      ASSERT_NEAR(
        state_itfs[0].get_optional().value(), claimed_itfs[0].get_optional().value() / 2.0,
        0.00001);
      ASSERT_EQ(state_itfs[1].get_optional().value(), 0.0);
    }

    // Reset the position state interface of actuator to zero
    {
      ASSERT_GT(state_itfs[2].get_optional().value(), 1.05);
      ASSERT_TRUE(claimed_itfs[0].set_value(test_constants::RESET_STATE_INTERFACES_VALUE));
      auto [read_result, failed_hardware_names_read] = rm->read(time, duration);
      EXPECT_EQ(read_result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_read.empty());
      ASSERT_EQ(state_itfs[2].get_optional().value(), 0.0);
      ASSERT_TRUE(claimed_itfs[0].set_value(0.0));
      ASSERT_TRUE(claimed_itfs[1].set_value(0.0));
      ASSERT_EQ(claimed_itfs[0].get_optional().value(), 0.0);
      ASSERT_EQ(claimed_itfs[1].get_optional().value(), 0.0);
    }

    double new_state_value_1 = state_itfs[0].get_optional().value();
    double new_state_value_2 = state_itfs[1].get_optional().value();
    // Now loop and see that the joint limits are being enforced progressively
    for (size_t i = 1; i < 300; i++)
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());

      EXPECT_EQ(state_itfs[0].get_optional().value(), new_state_value_1);
      EXPECT_EQ(state_itfs[1].get_optional().value(), new_state_value_2);

      ASSERT_TRUE(claimed_itfs[0].set_value(10.0));
      ASSERT_TRUE(claimed_itfs[1].set_value(-20.0));
      EXPECT_EQ(claimed_itfs[0].get_optional().value(), 10.0);
      EXPECT_EQ(claimed_itfs[1].get_optional().value(), -20.0);

      // enforcing limits
      rm->enforce_command_limits(duration);

      // the joint limits value is same as in the parsed URDF
      const double velocity_joint_1 = 0.2;
      const double prev_command_val = 1.048;
      ASSERT_NEAR(
        claimed_itfs[0].get_optional().value(),
        prev_command_val +
          std::min((velocity_joint_1 * (duration.seconds() * static_cast<double>(i))), M_PI),
        1.0e-8)
        << "This should be progressively increasing as it is a position limit for iteration : "
        << i;
      EXPECT_NEAR(claimed_itfs[1].get_optional().value(), -0.2, 1.0e-8)
        << "This should be -0.2 as it is velocity limit";

      // This is as per the logic of the test components internally
      new_state_value_1 = claimed_itfs[0].get_optional().value() / 2.0;
      new_state_value_2 = claimed_itfs[1].get_optional().value() / 2.0;

      auto [write_result, failed_hardware_names_write] = rm->write(time, duration);
      EXPECT_EQ(write_result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names_write.empty());
      node_.get_clock()->sleep_until(time + duration);
      time = node_.get_clock()->now();
    }
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());

      EXPECT_NEAR(state_itfs[0].get_optional().value(), 0.823, 0.00001);
      EXPECT_NEAR(state_itfs[1].get_optional().value(), -0.1, 0.00001);
    }
  }

public:
  std::shared_ptr<TestableResourceManager> rm;
  unsigned int actuator_rw_rate_, system_rw_rate_, cm_update_rate_;
  std::vector<hardware_interface::LoanedCommandInterface> claimed_itfs;
  std::vector<hardware_interface::LoanedStateInterface> state_itfs;

  rclcpp::Time time = rclcpp::Time(1657232, 0);
  const rclcpp::Duration duration = rclcpp::Duration::from_seconds(0.01);

  // values to set to hardware to simulate failure on read and write
};

TEST_F(ResourceManagerTestCommandLimitEnforcement, test_command_interfaces_limit_enforcement)
{
  setup_resource_manager_and_do_initial_checks();

  check_limit_enforcement();
}

class ResourceManagerTestReadWriteException : public ResourceManagerTest
{
public:
  void setup_resource_manager_and_do_initial_checks(bool handle_exceptions)
  {
    hardware_interface::ResourceManagerParams rm_params;
    rm_params.robot_description = ros2_control_test_assets::minimal_robot_urdf;
    rm_params.clock = node_.get_clock();
    rm_params.logger = node_.get_logger();
    rm_params.update_rate = 100;
    rm_params.handle_exceptions = handle_exceptions;
    rm = std::make_shared<TestableResourceManager>(rm_params);
    activate_components(*rm);

    claimed_itfs.push_back(
      rm->claim_command_interface(TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES[0]));
    claimed_itfs.push_back(rm->claim_command_interface(TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES[0]));

    // with default values read and write should run without any problems
    {
      auto [result, failed_hardware_names] = rm->read(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }
    {
      auto [result, failed_hardware_names] = rm->write(time, duration);
      EXPECT_EQ(result, hardware_interface::return_type::OK);
      EXPECT_TRUE(failed_hardware_names.empty());
    }
  }

public:
  std::shared_ptr<TestableResourceManager> rm;
  std::vector<hardware_interface::LoanedCommandInterface> claimed_itfs;

  const rclcpp::Time time = rclcpp::Time(0);
  const rclcpp::Duration duration = rclcpp::Duration::from_seconds(0.01);
};

TEST_F(ResourceManagerTestReadWriteException, handle_read_exception_with_handle_exceptions)
{
  setup_resource_manager_and_do_initial_checks(true);

  // trigger exception on read for the actuator
  ASSERT_TRUE(claimed_itfs[0].set_value(test_constants::READ_THROW_VALUE));

  // with handle_exceptions=true: should not throw, returns ERROR
  auto [result, failed_hardware_names] = rm->read(time, duration);
  EXPECT_EQ(result, hardware_interface::return_type::ERROR);
}

TEST_F(ResourceManagerTestReadWriteException, handle_write_exception_with_handle_exceptions)
{
  setup_resource_manager_and_do_initial_checks(true);

  // trigger exception on write for the actuator
  ASSERT_TRUE(claimed_itfs[0].set_value(test_constants::WRITE_THROW_VALUE));

  // with handle_exceptions=true: should not throw, returns ERROR
  auto [result, failed_hardware_names] = rm->write(time, duration);
  EXPECT_EQ(result, hardware_interface::return_type::ERROR);
}

TEST_F(ResourceManagerTestReadWriteException, handle_read_exception_without_handle_exceptions)
{
  setup_resource_manager_and_do_initial_checks(false);

  // trigger exception on read for the actuator
  ASSERT_TRUE(claimed_itfs[0].set_value(test_constants::READ_THROW_VALUE));

  // with handle_exceptions=false: should throw
  EXPECT_THROW(rm->read(time, duration), std::runtime_error);
}

TEST_F(ResourceManagerTestReadWriteException, handle_write_exception_without_handle_exceptions)
{
  setup_resource_manager_and_do_initial_checks(false);

  // trigger exception on write for the actuator
  ASSERT_TRUE(claimed_itfs[0].set_value(test_constants::WRITE_THROW_VALUE));

  // with handle_exceptions=false: should throw
  EXPECT_THROW(rm->write(time, duration), std::runtime_error);
}

/// @note this is a non-deterministic test and this type of tests are hard to reproduce due to
// vtable stuff
TEST_F(ResourceManagerTest, async_hardware_no_pure_virtual_call_on_destroy)
{
  // TestActuatorHardware uses "detached" scheduling policy in async_hardware_resources.
  const auto minimal_robot_urdf_async =
    std::string(ros2_control_test_assets::urdf_head) +
    std::string(ros2_control_test_assets::async_hardware_resources) +
    std::string(ros2_control_test_assets::urdf_tail);

  auto rm = std::make_unique<TestableResourceManager>(node_, minimal_robot_urdf_async, false);
  activate_components(*rm);

  // Trigger at least one async read cycle so the DETACHED thread is running.
  auto time = node_.get_clock()->now();
  const rclcpp::Duration duration(0, 1'000'000);
  rm->read(time, duration);

  // Drop the ResourceManager without calling shutdown_components() first.
  // Before the fix this races with the async thread and crashes with "pure virtual method called".
  EXPECT_NO_FATAL_FAILURE(rm.reset());
}

// When the async cycle overruns every period, the hardware effectively runs at half its rw_rate.
// The periodicity statistics must report that real rate, not the rate the RM triggers it at.
void check_async_overrun_periodicity(rclcpp::Node & node, const std::string & scheduling_policy)
{
  const std::string urdf = std::string(ros2_control_test_assets::urdf_head) + R"(
  <ros2_control name="TestActuatorHardware" type="actuator" rw_rate="100" is_async="true">
    <hardware>
      <plugin>test_actuator</plugin>
      <param name="async_read_sleep_us">15000</param>
    </hardware>
    <properties><async scheduling_policy=")" +
                           scheduling_policy + R"("/></properties>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <command_interface name="max_velocity" />
    </joint>
  </ros2_control>
)" + std::string(ros2_control_test_assets::urdf_tail);

  TestableResourceManager rm(node, urdf, false);
  activate_components(rm);

  const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);  // RM runs at 100 Hz
  auto time = node.get_clock()->now();
  for (size_t i = 0; i < 100; i++)
  {
    rm.read(time, period);
    rm.write(time, period);
    node.get_clock()->sleep_until(time + period);
    time = node.get_clock()->now();
  }

  auto status_map = rm.get_components_status();
  const auto read_stats =
    status_map[TEST_ACTUATOR_HARDWARE_NAME].read_statistics->periodicity.get_statistics();
  const auto write_stats =
    status_map[TEST_ACTUATOR_HARDWARE_NAME].write_statistics->periodicity.get_statistics();
  // 15 ms read cycle at 100 Hz rw_rate -> the hardware really cycles at 50 Hz
  EXPECT_NEAR(read_stats.average, 50.0, 10.0);
  EXPECT_NEAR(write_stats.average, 50.0, 10.0);
}

TEST_F(ResourceManagerTest, async_synchronized_overrun_is_reflected_in_periodicity)
{
  check_async_overrun_periodicity(node_, "synchronized");
}

TEST_F(ResourceManagerTest, async_detached_overrun_is_reflected_in_periodicity)
{
  check_async_overrun_periodicity(node_, "detached");
}

void check_async_period_pending_before_pause_is_dropped(
  rclcpp::Node & node, const std::string & scheduling_policy)
{
  const std::string urdf = std::string(ros2_control_test_assets::urdf_head) + R"(
  <ros2_control name="TestActuatorHardware" type="actuator" rw_rate="100" is_async="true">
    <hardware>
      <plugin>test_actuator</plugin>
    </hardware>
    <properties><async scheduling_policy=")" +
                           scheduling_policy + R"("/></properties>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <command_interface name="max_velocity" />
    </joint>
  </ros2_control>
)" + std::string(ros2_control_test_assets::urdf_tail);

  TestableResourceManager rm(node, urdf, false);
  activate_components(rm);

  const rclcpp::Duration period = rclcpp::Duration::from_seconds(0.01);
  const rclcpp::Duration wait_for_async_cycle = rclcpp::Duration::from_seconds(0.05);
  // two cycles 200 ms apart leave a 5 Hz period pending, which is never consumed before the pause
  auto time = node.get_clock()->now();
  rm.read(time, period);
  rm.write(time, period);
  node.get_clock()->sleep_until(time + rclcpp::Duration::from_seconds(0.2));
  time = node.get_clock()->now();
  rm.read(time, period);
  rm.write(time, period);
  node.get_clock()->sleep_until(time + wait_for_async_cycle);

  rclcpp_lifecycle::State state_inactive(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    hardware_interface::lifecycle_state_names::INACTIVE);
  rclcpp_lifecycle::State state_active(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    hardware_interface::lifecycle_state_names::ACTIVE);
  ASSERT_EQ(
    rm.set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_inactive),
    hardware_interface::return_type::OK);
  ASSERT_EQ(
    rm.set_component_state(TEST_ACTUATOR_HARDWARE_NAME, state_active),
    hardware_interface::return_type::OK);

  time = node.get_clock()->now();
  for (size_t i = 0; i < 20; i++)
  {
    rm.read(time, period);
    rm.write(time, period);
    node.get_clock()->sleep_until(time + period);
    time = node.get_clock()->now();
  }

  auto status_map = rm.get_components_status();
  const auto read_stats =
    status_map[TEST_ACTUATOR_HARDWARE_NAME].read_statistics->periodicity.get_statistics();
  const auto write_stats =
    status_map[TEST_ACTUATOR_HARDWARE_NAME].write_statistics->periodicity.get_statistics();
  // only the ~100 Hz cycles executed after the activation may be part of the statistics
  EXPECT_GT(read_stats.min, 50.0);
  EXPECT_GT(write_stats.min, 50.0);
}

TEST_F(ResourceManagerTest, async_synchronized_period_pending_before_pause_is_dropped)
{
  check_async_period_pending_before_pause_is_dropped(node_, "synchronized");
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleMock(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
