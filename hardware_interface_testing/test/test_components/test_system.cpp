// Copyright 2020 ros2_control Development Team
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

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"
#include "std_msgs/msg/string.hpp"
#include "ros2_control_test_assets/test_hardware_interface_constants.hpp"

using hardware_interface::CommandInterface;
using hardware_interface::return_type;
using hardware_interface::StateInterface;
using hardware_interface::SystemInterface;

namespace
{
void verify_internal_lifecycle_id(uint8_t expected_id, uint8_t actual_id)
{
  if (expected_id != actual_id)
  {
    throw std::runtime_error(
      "Internal lifecycle ID does not match the expected lifecycle ID. Expected: " +
      std::to_string(expected_id) + ", Actual: " + std::to_string(actual_id));
  }
}
}  // namespace

class TestSystem : public SystemInterface
{
  void check_injected_failure(const std::string & method_name) const
  {
    const auto & info = get_hardware_info();
    const auto & params = info.hardware_parameters;
    const std::string throw_key = "throw_on_" + method_name;
    const std::string unknown_throw_key = "throw_unknown_on_" + method_name;

    if (params.count(throw_key) && hardware_interface::parse_bool(params.at(throw_key)))
    {
      throw std::runtime_error("Standard exception from TestSystem::" + method_name);
    }

    if (
      params.count(unknown_throw_key) &&
      hardware_interface::parse_bool(params.at(unknown_throw_key)))
    {
      throw 42;  // Throw an unknown type (int)
    }
  }

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
    {
      return CallbackReturn::ERROR;
    }
    verify_internal_lifecycle_id(get_lifecycle_id(), get_lifecycle_state().id());

    check_injected_failure("on_init");

    // Simulating initialization error
    if (get_hardware_info().joints[0].state_interfaces[1].name == "does_not_exist")
    {
      return CallbackReturn::ERROR;
    }

    const auto & hardware_parameters = get_hardware_info().hardware_parameters;
    if (hardware_parameters.count("test_node_topic"))
    {
      test_node_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
        hardware_parameters.at("test_node_topic"), 1);
    }

    if (get_hardware_info().rw_rate == 0u)
    {
      RCLCPP_WARN(
        get_logger(),
        "System hardware component '%s' from plugin '%s' failed to initialize as rw_rate is 0.",
        get_hardware_info().name.c_str(), get_hardware_info().hardware_plugin_name.c_str());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override
  {
    check_injected_failure("on_configure");
    return SystemInterface::on_configure(previous_state);
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override
  {
    check_injected_failure("on_cleanup");
    return SystemInterface::on_cleanup(previous_state);
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    check_injected_failure("on_activate");
    return SystemInterface::on_activate(previous_state);
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override
  {
    check_injected_failure("on_deactivate");
    return SystemInterface::on_deactivate(previous_state);
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override
  {
    check_injected_failure("on_shutdown");
    return SystemInterface::on_shutdown(previous_state);
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override
  {
    check_injected_failure("on_error");
    return SystemInterface::on_error(previous_state);
  }

  std::vector<StateInterface::ConstSharedPtr> on_export_state_interfaces() override
  {
    check_injected_failure("export_state_interfaces");
    verify_internal_lifecycle_id(get_lifecycle_id(), get_lifecycle_state().id());
    const auto info = get_hardware_info();
    std::vector<StateInterface::ConstSharedPtr> state_interfaces;
    for (auto i = 0u; i < info.joints.size(); ++i)
    {
      position_state_[i] =
        std::make_shared<StateInterface>(info.joints[i].name, hardware_interface::HW_IF_POSITION);
      std::ignore = position_state_[i]->set_value(0.0, false);
      velocity_state_[i] =
        std::make_shared<StateInterface>(info.joints[i].name, hardware_interface::HW_IF_VELOCITY);
      std::ignore = velocity_state_[i]->set_value(0.0, false);
      acceleration_state_[i] = std::make_shared<StateInterface>(
        info.joints[i].name, hardware_interface::HW_IF_ACCELERATION);
      std::ignore = acceleration_state_[i]->set_value(0.0, false);
      state_interfaces.push_back(position_state_[i]);
      state_interfaces.push_back(velocity_state_[i]);
      state_interfaces.push_back(acceleration_state_[i]);
    }

    if (info.gpios.size() > 0)
    {
      // Add configuration/max_tcp_jerk interface
      configuration_state_ = std::make_shared<StateInterface>(
        info.gpios[0].name, info.gpios[0].state_interfaces[0].name);
      std::ignore = configuration_state_->set_value(0.0, false);
      state_interfaces.push_back(configuration_state_);
    }

    return state_interfaces;
  }

  std::vector<CommandInterface::SharedPtr> on_export_command_interfaces() override
  {
    check_injected_failure("export_command_interfaces");
    verify_internal_lifecycle_id(get_lifecycle_id(), get_lifecycle_state().id());
    const auto info = get_hardware_info();
    std::vector<CommandInterface::SharedPtr> command_interfaces;
    for (auto i = 0u; i < info.joints.size(); ++i)
    {
      velocity_command_[i] =
        std::make_shared<CommandInterface>(info.joints[i].name, hardware_interface::HW_IF_VELOCITY);
      std::ignore = velocity_command_[i]->set_value(0.0, false);
      command_interfaces.push_back(velocity_command_[i]);
    }
    // Add max_acceleration command interface
    max_acceleration_command_ = std::make_shared<CommandInterface>(
      info.joints[0].name, info.joints[0].command_interfaces[1].name);
    std::ignore = max_acceleration_command_->set_value(0.0, false);
    command_interfaces.push_back(max_acceleration_command_);

    if (info.gpios.size() > 0)
    {
      // Add configuration/max_tcp_jerk interface
      configuration_command_ = std::make_shared<CommandInterface>(
        info.gpios[0].name, info.gpios[0].command_interfaces[0].name);
      std::ignore = configuration_command_->set_value(0.0, false);
      command_interfaces.push_back(configuration_command_);
    }

    return command_interfaces;
  }

  return_type read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    check_injected_failure("read");
    verify_internal_lifecycle_id(get_lifecycle_id(), get_lifecycle_state().id());
    if (get_hardware_info().is_async)
    {
      std::this_thread::sleep_for(
        std::chrono::milliseconds(1000 / (3 * get_hardware_info().rw_rate)));
    }
    double vel_cmd = 0.0;
    std::ignore = velocity_command_[0]->get_value(vel_cmd, false);
    // simulate error on read
    if (vel_cmd == test_constants::READ_FAIL_VALUE)
    {
      // reset value to get out from error on the next call - simplifies CM
      // tests
      std::ignore = velocity_command_[0]->set_value(0.0, false);
      return return_type::ERROR;
    }
    // simulate deactivate on read
    if (vel_cmd == test_constants::READ_DEACTIVATE_VALUE)
    {
      return return_type::DEACTIVATE;
    }
    // simulate exception on read
    const auto velocity_command_value = velocity_command_[0]->get_optional();
    if (
      velocity_command_value.has_value() &&
      velocity_command_value.value() == test_constants::READ_THROW_VALUE)
    {
      throw std::runtime_error("Exception from TestSystem::read() as requested.");
    }
    // The next line is for the testing purposes. We need value to be changed to
    // be sure that the feedback from hardware to controllers in the chain is
    // working as it should. This makes value checks clearer and confirms there
    // is no "state = command" line or some other mixture of interfaces
    // somewhere in the test stack.
    std::ignore = velocity_state_[0]->set_value(vel_cmd / 2.0, false);
    return return_type::OK;
  }

  return_type write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) override
  {
    check_injected_failure("write");
    verify_internal_lifecycle_id(get_lifecycle_id(), get_lifecycle_state().id());
    if (get_hardware_info().is_async)
    {
      std::this_thread::sleep_for(
        std::chrono::milliseconds(1000 / (6 * get_hardware_info().rw_rate)));
    }
    double vel_cmd = 0.0;
    std::ignore = velocity_command_[0]->get_value(vel_cmd, false);
    // simulate error on write
    if (vel_cmd == test_constants::WRITE_FAIL_VALUE)
    {
      // reset value to get out from error on the next call - simplifies CM
      // tests
      std::ignore = velocity_command_[0]->set_value(0.0, false);
      return return_type::ERROR;
    }
    // simulate deactivate on write
    if (vel_cmd == test_constants::WRITE_DEACTIVATE_VALUE)
    {
      return return_type::DEACTIVATE;
    }
    // simulate exception on write
    const auto velocity_command_value = velocity_command_[0]->get_optional();
    if (
      velocity_command_value.has_value() &&
      velocity_command_value.value() == test_constants::WRITE_THROW_VALUE)
    {
      throw std::runtime_error("Exception from TestSystem::write() as requested.");
    }
    return return_type::OK;
  }

  return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override
  {
    check_injected_failure("prepare_command_mode_switch");
    return SystemInterface::prepare_command_mode_switch(start_interfaces, stop_interfaces);
  }

  return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override
  {
    check_injected_failure("perform_command_mode_switch");
    return SystemInterface::perform_command_mode_switch(start_interfaces, stop_interfaces);
  }

private:
  std::array<CommandInterface::SharedPtr, 2> velocity_command_;
  std::array<StateInterface::SharedPtr, 2> position_state_;
  std::array<StateInterface::SharedPtr, 2> velocity_state_;
  std::array<StateInterface::SharedPtr, 2> acceleration_state_;
  CommandInterface::SharedPtr max_acceleration_command_;
  StateInterface::SharedPtr configuration_state_;
  CommandInterface::SharedPtr configuration_command_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr test_node_publisher_;
};

class TestUninitializableSystem : public TestSystem
{
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    SystemInterface::on_init(params);
    return CallbackReturn::ERROR;
  }
};

#include "pluginlib/class_list_macros.hpp"  // NOLINT
PLUGINLIB_EXPORT_CLASS(TestSystem, hardware_interface::SystemInterface)
PLUGINLIB_EXPORT_CLASS(TestUninitializableSystem, hardware_interface::SystemInterface)
