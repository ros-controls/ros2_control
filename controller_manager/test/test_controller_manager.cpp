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
#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/msg/controller_manager_activity.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "controller_manager_test_common.hpp"
#include "gmock/gmock.h"
#include "hardware_interface/introspection.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/executor.hpp"
#include "test_chainable_controller/test_chainable_controller.hpp"
#include "test_controller/test_controller.hpp"

using ::testing::_;
using ::testing::Return;

namespace
{
#if ROS2_CONTROL_STRICT_TIMING_TESTS
constexpr bool kStrictTimingTests = true;
#else
constexpr bool kStrictTimingTests = false;
#endif

constexpr double kRelaxedTimingLowerBoundFactor = 0.9;
constexpr double kRelaxedTimingUpperBoundFactor = 1.1;
constexpr double kRelaxedUpdatePeriodLowerBoundFactor = 0.5;
constexpr double kRelaxedPeriodicityMaxUpperBoundFactor = 1.6;
constexpr double kRelaxedExecutionTimeUpperBoundFactor = 2.5;

double timing_lower_bound(
  double strict_value, double relaxed_bound_factor = kRelaxedTimingLowerBoundFactor)
{
  return kStrictTimingTests ? strict_value : strict_value * relaxed_bound_factor;
}

double timing_upper_bound(
  double strict_value, double relaxed_bound_factor = kRelaxedTimingUpperBoundFactor)
{
  return kStrictTimingTests ? strict_value : strict_value * relaxed_bound_factor;
}

double execution_time_upper_bound(double strict_value)
{
  return kStrictTimingTests ? strict_value : strict_value * kRelaxedExecutionTimeUpperBoundFactor;
}
}  // namespace

class TestControllerManagerWithStrictness
: public ControllerManagerFixture<controller_manager::ControllerManager>,
  public testing::WithParamInterface<Strictness>
{
public:
  void get_cm_status_message(
    const std::string & topic, controller_manager_msgs::msg::ControllerManagerActivity & cm_msg)
  {
    controller_manager_msgs::msg::ControllerManagerActivity::ConstSharedPtr received_msg;
    rclcpp::Node test_node("test_node");
    auto subs_callback =
      [&](const controller_manager_msgs::msg::ControllerManagerActivity::ConstSharedPtr msg)
    { received_msg = msg; };
    auto subscription =
      test_node.create_subscription<controller_manager_msgs::msg::ControllerManagerActivity>(
        topic, rclcpp::QoS(1).reliable().transient_local(), subs_callback);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(test_node.get_node_base_interface());
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // call update to publish the test value
    // since update doesn't guarantee a published message, republish until received
    int max_sub_check_loop_count = 5;  // max number of tries for pub/sub loop
    while (max_sub_check_loop_count--)
    {
      const auto timeout = std::chrono::milliseconds{50};
      const auto until = test_node.get_clock()->now() + timeout;
      while (!received_msg && test_node.get_clock()->now() < until)
      {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::microseconds(10));
      }
      // check if message has been received
      if (received_msg.get())
      {
        break;
      }
    }
    ASSERT_GE(max_sub_check_loop_count, 0) << "Test was unable to publish a message through "
                                              "controller manager activity";
    ASSERT_TRUE(received_msg);
    cm_msg = *received_msg;
  }
};

class TestControllerManagerRobotDescription
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
};

TEST_F(TestControllerManagerRobotDescription, controller_robot_description_update)
{
  auto test_controller = std::make_shared<test_controller::TestController>();
  auto test_controller2 = std::make_shared<test_controller::TestController>();
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(ros2_control_test_assets::minimal_robot_urdf, test_controller->get_robot_description());

  // Now change the robot description and then load a new controller and see if the new controller
  // gets the new description and the old controller still maintains the configuration
  auto msg = std_msgs::msg::String();
  msg.data = ros2_control_test_assets::minimal_robot_missing_state_keys_urdf;
  cm_->robot_description_callback(msg);
  cm_->add_controller(
    test_controller2, test_controller::TEST_CONTROLLER2_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(ros2_control_test_assets::minimal_robot_urdf, test_controller->get_robot_description());
  ASSERT_EQ(
    ros2_control_test_assets::minimal_robot_missing_state_keys_urdf,
    test_controller2->get_robot_description());
}

TEST_P(TestControllerManagerWithStrictness, controller_lifecycle)
{
  const auto test_param = GetParam();
  auto test_controller = std::make_shared<test_controller::TestController>();
  auto test_controller2 = std::make_shared<test_controller::TestController>();

  // Check for the hardware component and no controllers
  controller_manager_msgs::msg::ControllerManagerActivity cm_msg;
  const std::string cm_activity_topic =
    std::string("/") + std::string(TEST_CM_NAME) + std::string("/activity");
  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 0u);

  constexpr char TEST_CONTROLLER2_NAME[] = "test_controller2_name";
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    test_controller2, TEST_CONTROLLER2_NAME, test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(2u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 2u);
  ASSERT_EQ(cm_msg.controllers[0].name, test_controller::TEST_CONTROLLER_NAME);
  ASSERT_EQ(cm_msg.controllers[0].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(cm_msg.controllers[1].name, TEST_CONTROLLER2_NAME);
  ASSERT_EQ(cm_msg.controllers[1].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  // setup interface to claim from controllers
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);

  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  for (const auto & interface : ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_state_interface_configuration(state_itfs_cfg);

  controller_interface::InterfaceConfiguration cmd_itfs_cfg2;
  cmd_itfs_cfg2.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg2.names.push_back(interface);
  }
  test_controller2->set_command_interface_configuration(cmd_itfs_cfg2);

  controller_interface::InterfaceConfiguration state_itfs_cfg2;
  state_itfs_cfg2.type = controller_interface::interface_configuration_type::ALL;
  test_controller2->set_state_interface_configuration(state_itfs_cfg2);

  // Check if namespace is set correctly
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller Manager namespace is '%s'",
    cm_->get_namespace());
  EXPECT_STREQ(cm_->get_namespace(), "/");
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller 1 namespace is '%s'",
    test_controller->get_node()->get_namespace());
  EXPECT_STREQ(test_controller->get_node()->get_namespace(), "/");
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller 2 namespace is '%s'",
    test_controller2->get_node()->get_namespace());
  EXPECT_STREQ(test_controller2->get_node()->get_namespace(), "/");

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter)
    << "Update should not reach an unconfigured controller";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  // configure controller
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME);
    cm_->configure_controller(TEST_CONTROLLER2_NAME);
  }
  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 2u);
  ASSERT_EQ(cm_msg.controllers[0].name, test_controller::TEST_CONTROLLER_NAME);
  ASSERT_EQ(cm_msg.controllers[0].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(cm_msg.controllers[1].name, TEST_CONTROLLER2_NAME);
  ASSERT_EQ(cm_msg.controllers[1].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is not started";
  EXPECT_EQ(0u, test_controller2->internal_counter) << "Controller is not started";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {"fake_controller", TEST_CONTROLLER2_NAME};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller2->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(test_param.expected_return, switch_future.get());
  }
  auto expected_ctrl2_state = test_param.strictness == 1
                                ? lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE
                                : lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 2u);
  ASSERT_EQ(cm_msg.controllers[1].name, TEST_CONTROLLER2_NAME);
  ASSERT_EQ(cm_msg.controllers[1].state.id, expected_ctrl2_state);
  ASSERT_EQ(cm_msg.controllers[0].name, test_controller::TEST_CONTROLLER_NAME);
  ASSERT_EQ(cm_msg.controllers[0].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_GE(test_controller2->internal_counter, test_param.expected_counter);

  // Start the real test controller, will take effect at the end of the update function
  start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  stop_controllers = {};
  switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 2u);
  ASSERT_EQ(cm_msg.controllers[1].name, TEST_CONTROLLER2_NAME);
  ASSERT_EQ(cm_msg.controllers[1].state.id, expected_ctrl2_state);
  ASSERT_EQ(cm_msg.controllers[0].name, test_controller::TEST_CONTROLLER_NAME);
  ASSERT_EQ(cm_msg.controllers[0].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_GE(test_controller->internal_counter, 1u);
  size_t last_internal_counter = test_controller->internal_counter;

  // Stop controller, will take effect at the end of the update function
  start_controllers = {};
  stop_controllers = {test_controller::TEST_CONTROLLER_NAME};
  switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 2u);
  ASSERT_EQ(cm_msg.controllers[1].name, TEST_CONTROLLER2_NAME);
  ASSERT_EQ(cm_msg.controllers[1].state.id, expected_ctrl2_state);
  ASSERT_EQ(cm_msg.controllers[0].name, test_controller::TEST_CONTROLLER_NAME);
  ASSERT_EQ(cm_msg.controllers[0].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(last_internal_counter + 1u, test_controller->internal_counter)
    << "Controller is stopped at the end of update, so it should have done one more update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->cleanup_controller(test_controller::TEST_CONTROLLER_NAME));
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());
  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 2u);
  ASSERT_EQ(cm_msg.controllers[1].name, TEST_CONTROLLER2_NAME);
  ASSERT_EQ(cm_msg.controllers[1].state.id, expected_ctrl2_state);
  ASSERT_EQ(cm_msg.controllers[0].name, test_controller::TEST_CONTROLLER_NAME);
  ASSERT_EQ(cm_msg.controllers[0].state.id, lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  auto unload_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::unload_controller, cm_,
    test_controller::TEST_CONTROLLER_NAME);

  ASSERT_EQ(std::future_status::timeout, unload_future.wait_for(std::chrono::milliseconds(100)))
    << "unload_controller should be blocking until next update cycle";
  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(controller_interface::return_type::OK, unload_future.get());

  get_cm_status_message(cm_activity_topic, cm_msg);
  ASSERT_EQ(cm_msg.hardware_components.size(), 3u);
  ASSERT_EQ(cm_msg.controllers.size(), 1u);
  ASSERT_EQ(cm_msg.controllers[0].name, TEST_CONTROLLER2_NAME);
  ASSERT_EQ(cm_msg.controllers[0].state.id, expected_ctrl2_state);

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED,
    test_controller->get_lifecycle_state().id());
  EXPECT_EQ(1, test_controller.use_count());
}

TEST_P(TestControllerManagerWithStrictness, async_controller_lifecycle)
{
  const auto test_param = GetParam();
  auto test_controller = std::make_shared<test_controller::TestController>();
  auto test_controller2 = std::make_shared<test_controller::TestController>();
  constexpr char TEST_CONTROLLER2_NAME[] = "test_controller2_name";
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    test_controller2, TEST_CONTROLLER2_NAME, test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(2u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  // setup interface to claim from controllers
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);

  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  for (const auto & interface : ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_state_interface_configuration(state_itfs_cfg);

  controller_interface::InterfaceConfiguration cmd_itfs_cfg2;
  cmd_itfs_cfg2.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg2.names.push_back(interface);
  }
  test_controller2->set_command_interface_configuration(cmd_itfs_cfg2);

  controller_interface::InterfaceConfiguration state_itfs_cfg2;
  state_itfs_cfg2.type = controller_interface::interface_configuration_type::ALL;
  test_controller2->set_state_interface_configuration(state_itfs_cfg2);

  // Check if namespace is set correctly
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller Manager namespace is '%s'",
    cm_->get_namespace());
  EXPECT_STREQ(cm_->get_namespace(), "/");
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller 1 namespace is '%s'",
    test_controller->get_node()->get_namespace());
  EXPECT_STREQ(test_controller->get_node()->get_namespace(), "/");
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller 2 namespace is '%s'",
    test_controller2->get_node()->get_namespace());
  EXPECT_STREQ(test_controller2->get_node()->get_namespace(), "/");

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter)
    << "Update should not reach an unconfigured controller";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  // configure controller
  rclcpp::Parameter update_rate_parameter("update_rate", static_cast<int>(10));
  rclcpp::Parameter is_async_parameter("is_async", rclcpp::ParameterValue(true));
  test_controller->get_node()->set_parameter(update_rate_parameter);
  test_controller->get_node()->set_parameter(is_async_parameter);
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME);
    cm_->configure_controller(TEST_CONTROLLER2_NAME);
  }
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is not started";
  EXPECT_EQ(0u, test_controller2->internal_counter) << "Controller is not started";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {"fake_controller", TEST_CONTROLLER2_NAME};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller2->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(test_param.expected_return, switch_future.get());
  }

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_GE(test_controller2->internal_counter, test_param.expected_counter);

  // Start the real test controller, will take effect at the end of the update function
  start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  stop_controllers = {};
  switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  time_ = cm_->get_trigger_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(test_controller->internal_counter, 0u);
  std::this_thread::sleep_for(
    std::chrono::milliseconds(1000 / (test_controller->get_update_rate())));
  EXPECT_EQ(test_controller->internal_counter, 1u);
  EXPECT_NEAR(
    test_controller->update_period_.seconds(),
    1.0 / (static_cast<double>(test_controller->get_update_rate())), 1.e-6)
    << "The first trigger cycle should have non-zero period to allow for integration in the "
       "controllers";

  const double exp_period = (cm_->get_trigger_clock()->now() - time_).seconds();
  time_ = cm_->get_trigger_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(test_controller->internal_counter, 1u);
  std::this_thread::sleep_for(
    std::chrono::milliseconds(1000 / (test_controller->get_update_rate())));
  EXPECT_EQ(test_controller->internal_counter, 2u);
  EXPECT_THAT(
    test_controller->update_period_.seconds(),
    testing::AllOf(testing::Gt(0.6 * exp_period), testing::Lt((1.4 * exp_period))));
  size_t last_internal_counter = test_controller->internal_counter;

  {
    ControllerManagerRunner cm_runner(this);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  }
  ASSERT_THAT(
    test_controller->internal_counter,
    testing::AllOf(testing::Ge(last_internal_counter + 9), testing::Le(last_internal_counter + 11)))
    << "As the sleep is 1 sec and the controller rate is 20Hz, we should have approx. 20 updates";

  last_internal_counter = test_controller->internal_counter;
  // Stop controller, will take effect at the end of the update function
  start_controllers = {};
  stop_controllers = {test_controller::TEST_CONTROLLER_NAME};
  switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(last_internal_counter, test_controller->internal_counter)
    << "This shouldn't have updated as this is async and in the controller it is waiting before "
       "updating the counter";
  std::this_thread::sleep_for(
    std::chrono::milliseconds(1000 / (test_controller->get_update_rate())));
  EXPECT_EQ(last_internal_counter, test_controller->internal_counter)
    << "Controller is stopped at the end of update, so it should have done one more update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());
  auto unload_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::unload_controller, cm_,
    test_controller::TEST_CONTROLLER_NAME);

  ASSERT_EQ(std::future_status::timeout, unload_future.wait_for(std::chrono::milliseconds(100)))
    << "unload_controller should be blocking until next update cycle";
  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(controller_interface::return_type::OK, unload_future.get());

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED,
    test_controller->get_lifecycle_state().id());
  EXPECT_EQ(1, test_controller.use_count());
}

TEST_P(TestControllerManagerWithStrictness, async_controller_lifecycle_at_cm_rate)
{
  const auto test_param = GetParam();
  auto test_controller = std::make_shared<test_controller::TestController>();
  auto test_controller2 = std::make_shared<test_controller::TestController>();
  constexpr char TEST_CONTROLLER2_NAME[] = "test_controller2_name";
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    test_controller2, TEST_CONTROLLER2_NAME, test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(2u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  // setup interface to claim from controllers
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);

  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  for (const auto & interface : ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_state_interface_configuration(state_itfs_cfg);

  controller_interface::InterfaceConfiguration cmd_itfs_cfg2;
  cmd_itfs_cfg2.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg2.names.push_back(interface);
  }
  test_controller2->set_command_interface_configuration(cmd_itfs_cfg2);

  controller_interface::InterfaceConfiguration state_itfs_cfg2;
  state_itfs_cfg2.type = controller_interface::interface_configuration_type::ALL;
  test_controller2->set_state_interface_configuration(state_itfs_cfg2);

  // Check if namespace is set correctly
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller Manager namespace is '%s'",
    cm_->get_namespace());
  EXPECT_STREQ(cm_->get_namespace(), "/");
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller 1 namespace is '%s'",
    test_controller->get_node()->get_namespace());
  EXPECT_STREQ(test_controller->get_node()->get_namespace(), "/");
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Controller 2 namespace is '%s'",
    test_controller2->get_node()->get_namespace());
  EXPECT_STREQ(test_controller2->get_node()->get_namespace(), "/");

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter)
    << "Update should not reach an unconfigured controller";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  // configure controller
  rclcpp::Parameter is_async_parameter("is_async", rclcpp::ParameterValue(true));
  test_controller->get_node()->set_parameter(is_async_parameter);
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME);
    cm_->configure_controller(TEST_CONTROLLER2_NAME);
  }
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is not started";
  EXPECT_EQ(0u, test_controller2->internal_counter) << "Controller is not started";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {"fake_controller", TEST_CONTROLLER2_NAME};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller2->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(test_param.expected_return, switch_future.get());
  }

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_GE(test_controller2->internal_counter, test_param.expected_counter);

  // Start the real test controller, will take effect at the end of the update function
  start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  stop_controllers = {};
  switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  time_ = cm_->get_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_GE(test_controller->internal_counter, 1u);
  auto current_counter = test_controller->internal_counter;
  std::this_thread::sleep_for(
    std::chrono::milliseconds(1000 / (test_controller->get_update_rate())));
  EXPECT_EQ(test_controller->internal_counter, current_counter + 1u);
  EXPECT_NEAR(test_controller->update_period_.seconds(), 0.01, 0.008);

  const double exp_period = (cm_->get_clock()->now() - time_).seconds();
  time_ = cm_->get_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(test_controller->internal_counter, current_counter + 1u);
  std::this_thread::sleep_for(
    std::chrono::milliseconds(1000 / (test_controller->get_update_rate())));
  EXPECT_EQ(test_controller->internal_counter, current_counter + 2u);
  EXPECT_THAT(
    test_controller->update_period_.seconds(),
    testing::AllOf(testing::Gt(0.6 * exp_period), testing::Lt((1.4 * exp_period))));
  size_t last_internal_counter = test_controller->internal_counter;

  {
    ControllerManagerRunner cm_runner(this);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  }
  ASSERT_THAT(
    test_controller->internal_counter,
    testing::AllOf(
      testing::Ge(last_internal_counter + cm_->get_update_rate() - 5),
      testing::Le(last_internal_counter + cm_->get_update_rate() + 2)))
    << "As the sleep is 1 sec and the controller rate is 100Hz, we should have approx. 100 updates";

  // Sleep for 3 cycles to allow for any changes
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  last_internal_counter = test_controller->internal_counter;
  {
    ControllerManagerRunner cm_runner(this);
    // Stop controller, will take effect at the end of the update function
    start_controllers = {};
    stop_controllers = {test_controller::TEST_CONTROLLER_NAME};
    switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, test_param.strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";

    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    if (!kStrictTimingTests)
    {
      EXPECT_THAT(
        test_controller->internal_counter,
        testing::AllOf(testing::Ge(last_internal_counter), testing::Le(last_internal_counter + 1u)))
        << "In relaxed mode, scheduler jitter may skip the final async cycle while stopping "
           "controllers.";
    }
    else
    {
      EXPECT_EQ(last_internal_counter + 1, test_controller->internal_counter)
        << "Controller is stopped at the end of update, it should finish it's active cycle";
    }
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());
  auto unload_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::unload_controller, cm_,
    test_controller::TEST_CONTROLLER_NAME);

  ASSERT_EQ(std::future_status::timeout, unload_future.wait_for(std::chrono::milliseconds(100)))
    << "unload_controller should be blocking until next update cycle";

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(controller_interface::return_type::OK, unload_future.get());

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED,
    test_controller->get_lifecycle_state().id());
  EXPECT_EQ(1, test_controller.use_count());
}

TEST_P(TestControllerManagerWithStrictness, per_controller_update_rate)
{
  auto strictness = GetParam().strictness;
  auto test_controller = std::make_shared<test_controller::TestController>();
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter)
    << "Update should not reach an unconfigured controller";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  test_controller->get_node()->set_parameter({"update_rate", 4});
  // configure controller
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME);
  }
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is not started";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  // As the controller frequency is 4Hz, it needs to pass 25 iterations for 1 update cycle
  for (size_t i = 0; i < 25; i++)
  {
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  }
  EXPECT_GE(test_controller->internal_counter, 1u);
  EXPECT_EQ(test_controller->get_update_rate(), 4u);
}

INSTANTIATE_TEST_SUITE_P(
  test_strict_best_effort, TestControllerManagerWithStrictness,
  testing::Values(strict, best_effort));

class TestControllerManagerWithUpdateRates
: public ControllerManagerFixture<controller_manager::ControllerManager>,
  public testing::WithParamInterface<unsigned int>
{
};

TEST_P(TestControllerManagerWithUpdateRates, per_controller_equal_and_higher_update_rate)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  const unsigned int ctrl_update_rate = GetParam();
  auto test_controller = std::make_shared<test_controller::TestController>();

  auto last_internal_counter = 0u;
  RCLCPP_INFO(
    rclcpp::get_logger("test_controller_manager"), "Testing update rate : %u Hz", ctrl_update_rate);
  {
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(
      test_controller, test_controller::TEST_CONTROLLER_NAME,
      test_controller::TEST_CONTROLLER_CLASS_NAME);
  }
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(last_internal_counter, test_controller->internal_counter)
    << "Update should not reach an unconfigured controller";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  rclcpp::Parameter update_rate_parameter("update_rate", static_cast<int>(ctrl_update_rate));
  test_controller->get_node()->set_parameter(update_rate_parameter);
  // configure controller
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME);
  }
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(last_internal_counter, test_controller->internal_counter)
    << "Controller is not started";
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  time_ += rclcpp::Duration::from_seconds(0.01);
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(last_internal_counter, test_controller->internal_counter)
    << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  const auto pre_internal_counter = test_controller->internal_counter;
  rclcpp::Rate loop_rate(cm_->get_update_rate());
  const auto cm_update_rate = cm_->get_update_rate();
  for (size_t i = 0; i < 2 * cm_->get_update_rate(); i++)
  {
    time_ += rclcpp::Duration::from_seconds(0.01);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    // In case of a non perfect divisor, the update period should respect the rule
    // [cm_update_rate, 2*cm_update_rate)
    EXPECT_THAT(
      test_controller->update_period_.seconds(),
      testing::AllOf(
        testing::Ge(
          timing_lower_bound(0.65 / cm_update_rate, kRelaxedUpdatePeriodLowerBoundFactor)),
        testing::Lt(timing_upper_bound(1.6 / cm_update_rate))));
    ASSERT_EQ(
      test_controller->internal_counter,
      cm_->get_loaded_controllers()[0].execution_time_statistics->get_count());
    ASSERT_EQ(
      test_controller->internal_counter - 1,
      cm_->get_loaded_controllers()[0].periodicity_statistics->get_count())
      << "The first update is not counted in periodicity statistics";
    EXPECT_THAT(
      cm_->get_loaded_controllers()[0].periodicity_statistics->get_average(),
      testing::AllOf(
        testing::Ge(timing_lower_bound(0.9 * cm_->get_update_rate())),
        testing::Lt(timing_upper_bound(1.05 * cm_->get_update_rate()))));
    EXPECT_THAT(
      cm_->get_loaded_controllers()[0].periodicity_statistics->get_min(),
      testing::AllOf(
        testing::Ge(timing_lower_bound(0.5 * cm_->get_update_rate())),
        testing::Lt(timing_upper_bound(1.2 * cm_->get_update_rate()))));
    EXPECT_THAT(
      cm_->get_loaded_controllers()[0].periodicity_statistics->get_max(),
      testing::AllOf(
        testing::Ge(timing_lower_bound(0.75 * cm_->get_update_rate())),
        testing::Lt(timing_upper_bound(
          2.0 * cm_->get_update_rate(), kRelaxedPeriodicityMaxUpperBoundFactor))));
    loop_rate.sleep();
  }
  // if we do 2 times of the controller_manager update rate, the internal counter should be
  // similarly incremented
  EXPECT_EQ(test_controller->internal_counter, pre_internal_counter + (2 * cm_->get_update_rate()));
  EXPECT_EQ(test_controller->get_update_rate(), cm_->get_update_rate());

  auto deactivate_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    stop_controllers, start_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, deactivate_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  EXPECT_EQ(
    controller_interface::return_type::OK, cm_->update(time_, rclcpp::Duration::from_seconds(0.01)))
    << "Controller is stopped at the end of update, so it should have done one more update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, deactivate_future.get());
  }
  auto unload_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::unload_controller, cm_,
    test_controller::TEST_CONTROLLER_NAME);
  ASSERT_EQ(std::future_status::timeout, unload_future.wait_for(std::chrono::milliseconds(100)))
    << "unload_controller should be blocking until next update cycle";
  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(controller_interface::return_type::OK, unload_future.get());
  last_internal_counter = test_controller->internal_counter;
}

INSTANTIATE_TEST_SUITE_P(
  per_controller_equal_and_higher_update_rate, TestControllerManagerWithUpdateRates,
  testing::Values(100, 232, 400));

class TestControllerUpdateRates
: public ControllerManagerFixture<controller_manager::ControllerManager>,
  public testing::WithParamInterface<unsigned int>
{
};

TEST_P(TestControllerUpdateRates, check_the_controller_update_rate)
{
  const unsigned int ctrl_update_rate = GetParam();
  auto test_controller = std::make_shared<test_controller::TestController>();
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  test_controller->get_node()->set_parameter({"update_rate", static_cast<int>(ctrl_update_rate)});
  // configure controller
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME);
  }
  time_ = cm_->get_trigger_clock()->now();  // set to something nonzero
  cm_->get_trigger_clock()->sleep_until(time_ + PERIOD);
  time_ = cm_->get_trigger_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is not started";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  std::vector<std::string> start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  cm_->get_trigger_clock()->sleep_until(time_ + PERIOD);
  time_ = cm_->get_trigger_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  const auto cm_update_rate = cm_->get_update_rate();
  const auto controller_update_rate = test_controller->get_update_rate();
  const double controller_period = 1.0 / controller_update_rate;
  const double exp_controller_period =
    std::round((static_cast<double>(cm_update_rate) / controller_update_rate) - 0.01) /
    cm_update_rate;
  const auto exp_periodicity = 1.0 / exp_controller_period;
  EXPECT_EQ(test_controller->get_update_rate(), std::floor(exp_periodicity));

  const auto initial_counter = test_controller->internal_counter;
  // don't start with zero to check if the period is correct if controller is activated anytime
  rclcpp::Time time = time_;
  for (size_t update_counter = 0; update_counter <= 10 * cm_update_rate; ++update_counter)
  {
    rclcpp::Time old_time = time;
    cm_->get_trigger_clock()->sleep_until(old_time + PERIOD);
    time = cm_->get_trigger_clock()->now();
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time, rclcpp::Duration::from_seconds(0.01)));

    if (test_controller->internal_counter - initial_counter > 0)
    {
      // In case of a non perfect divisor, the update period should respect the rule
      // [controller_update_rate, 2*controller_update_rate)
      EXPECT_THAT(
        test_controller->update_period_.seconds(),
        testing::AllOf(
          testing::Gt(
            timing_lower_bound(0.65 * exp_controller_period, kRelaxedUpdatePeriodLowerBoundFactor)),
          testing::Lt(timing_upper_bound((1.2 * exp_controller_period) + PERIOD.seconds()))))
        << "update_counter: " << update_counter
        << " desired controller period: " << controller_period
        << " expected controller period: " << exp_controller_period
        << " actual controller period: " << test_controller->update_period_.seconds();
    }
    else
    {
      EXPECT_NEAR(
        test_controller->update_period_.seconds(),
        1.0 / (static_cast<double>(test_controller->get_update_rate())), 1.e-6)
        << "The first trigger cycle should have non-zero period to allow for integration in the "
           "controllers";
    }

    if (update_counter > 0 && update_counter % cm_update_rate == 0)
    {
      const double no_of_secs_passed = static_cast<double>(update_counter) / cm_update_rate;
      const auto actual_counter = test_controller->internal_counter - initial_counter;
      const unsigned int exp_counter =
        static_cast<unsigned int>(exp_periodicity * no_of_secs_passed);
      SCOPED_TRACE(
        "The internal counter is : " + std::to_string(actual_counter) + " [" +
        std::to_string(exp_counter - 1) + ", " + std::to_string(exp_counter + 1) +
        "] and number of seconds passed : " + std::to_string(no_of_secs_passed));
      // NOTE: here EXPECT_NEAR is used because it is observed that in the first iteration of whole
      // cycle of cm_update_rate counts, there is one count missing, but in rest of the 9 cycles it
      // is clearly tracking, so adding 1 here won't affect the final count.
      // For instance, a controller with update rate 37 Hz, seems to have 36 in the first update
      // cycle and then on accumulating 37 on every other update cycle so at the end of the 10
      // cycles it will have 369 instead of 370.
      EXPECT_THAT(
        actual_counter, testing::AnyOf(testing::Ge(exp_counter - 1), testing::Le(exp_counter + 1)));
      ASSERT_EQ(
        test_controller->internal_counter,
        cm_->get_loaded_controllers()[0].execution_time_statistics->get_count());
      ASSERT_EQ(
        test_controller->internal_counter - 1,
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_count())
        << "The first update is not counted in periodicity statistics";
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_average(),
        testing::AllOf(
          testing::Ge(timing_lower_bound(0.9 * exp_periodicity)),
          testing::Lt(timing_upper_bound(1.05 * exp_periodicity))));
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_min(),
        testing::AllOf(
          testing::Ge(timing_lower_bound(0.5 * exp_periodicity)),
          testing::Lt(timing_upper_bound(1.2 * exp_periodicity))));
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_max(),
        testing::AllOf(
          testing::Ge(timing_lower_bound(0.75 * exp_periodicity)),
          testing::Lt(
            timing_upper_bound(2.0 * exp_periodicity, kRelaxedPeriodicityMaxUpperBoundFactor))));
      EXPECT_LT(
        cm_->get_loaded_controllers()[0].execution_time_statistics->get_average(),
        execution_time_upper_bound(50.0));  // 50 microseconds in strict mode
    }
  }
}

INSTANTIATE_TEST_SUITE_P(
  per_controller_update_rate_check, TestControllerUpdateRates,
  testing::Values(10, 12, 16, 23, 37, 40, 50, 63, 71, 85, 90));

class TestAsyncControllerUpdateRates
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
};

TEST_F(TestAsyncControllerUpdateRates, check_the_async_controller_update_rate_and_stats)
{
  const unsigned int ctrl_update_rate = cm_->get_update_rate() / 2;
  auto test_controller = std::make_shared<test_controller::TestController>();
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  test_controller->get_node()->set_parameter({"update_rate", static_cast<int>(ctrl_update_rate)});
  test_controller->get_node()->set_parameter({"is_async", true});
  // configure controller
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME);
  }
  ASSERT_TRUE(test_controller->is_async());
  time_ = cm_->get_trigger_clock()->now();  // set to something nonzero
  cm_->get_trigger_clock()->sleep_until(time_ + PERIOD);
  time_ = cm_->get_trigger_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is not started";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  std::vector<std::string> start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";

  cm_->get_trigger_clock()->sleep_until(time_ + PERIOD);
  time_ = cm_->get_trigger_clock()->now();
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter) << "Controller is started at the end of update";
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  const auto cm_update_rate = cm_->get_update_rate();
  const auto controller_update_rate = test_controller->get_update_rate();
  const double controller_period = 1.0 / controller_update_rate;
  const double exp_controller_period =
    std::round((static_cast<double>(cm_update_rate) / controller_update_rate) - 0.01) /
    cm_update_rate;
  const auto exp_periodicity = 1.0 / exp_controller_period;
  EXPECT_EQ(test_controller->get_update_rate(), std::round(exp_periodicity));

  const auto initial_counter = test_controller->internal_counter;
  // don't start with zero to check if the period is correct if controller is activated anytime
  rclcpp::Time time = time_;
  for (size_t update_counter = 0; update_counter <= 10 * cm_update_rate; ++update_counter)
  {
    rclcpp::Time old_time = time;
    cm_->get_trigger_clock()->sleep_until(old_time + PERIOD);
    time = cm_->get_trigger_clock()->now();
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time, rclcpp::Duration::from_seconds(0.01)));

    // the async controllers will have to wait for one cycle to have the correct update period in
    // the controller
    if (test_controller->internal_counter - initial_counter > 1)
    {
      EXPECT_THAT(
        test_controller->update_period_.seconds(),
        testing::AllOf(
          testing::Gt(0.65 * exp_controller_period),
          testing::Lt((1.05 * exp_controller_period) + PERIOD.seconds())))
        << "update_counter: " << update_counter
        << " desired controller period: " << controller_period
        << " expected controller period: " << exp_controller_period
        << " actual controller period: " << test_controller->update_period_.seconds();
    }
    // else
    // {
    //   // Check that the first cycle update period is zero
    //   EXPECT_EQ(test_controller->update_period_.seconds(), 0.0);
    // }

    if (update_counter > 0 && update_counter % cm_update_rate == 0)
    {
      const double no_of_secs_passed = static_cast<double>(update_counter) / cm_update_rate;
      const auto actual_counter = test_controller->internal_counter - initial_counter;
      const unsigned int exp_counter =
        static_cast<unsigned int>(exp_periodicity * no_of_secs_passed);
      SCOPED_TRACE(
        "The internal counter is : " + std::to_string(actual_counter) + " [" +
        std::to_string(exp_counter - 1) + ", " + std::to_string(exp_counter + 1) +
        "] and number of seconds passed : " + std::to_string(no_of_secs_passed));
      // NOTE: here EXPECT_THAT is used because it is observed that in the first iteration of whole
      // cycle of cm_update_rate counts, there is one count missing, but in rest of the 9 cycles it
      // is clearly tracking, so adding 1 here won't affect the final count.
      // For instance, a controller with update rate 37 Hz, seems to have 36 in the first update
      // cycle and then on accumulating 37 on every other update cycle so at the end of the 10
      // cycles it will have 369 instead of 370.
      EXPECT_THAT(
        actual_counter, testing::AnyOf(testing::Ge(exp_counter - 1), testing::Le(exp_counter + 1)));
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].execution_time_statistics->get_count(),
        testing::AnyOf(testing::Ge(exp_counter - 1), testing::Le(exp_counter)));
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_count(),
        testing::AnyOf(testing::Ge(exp_counter - 1), testing::Le(exp_counter)));
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_average(),
        testing::AllOf(testing::Ge(0.9 * exp_periodicity), testing::Lt((1.1 * exp_periodicity))));
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_min(),
        testing::AllOf(testing::Ge(0.5 * exp_periodicity), testing::Lt((1.2 * exp_periodicity))));
      EXPECT_THAT(
        cm_->get_loaded_controllers()[0].periodicity_statistics->get_max(),
        testing::AllOf(testing::Ge(0.75 * exp_periodicity), testing::Lt((2.0 * exp_periodicity))));
      EXPECT_LT(
        cm_->get_loaded_controllers()[0].execution_time_statistics->get_average(),
        12000);  // more or less 12 milliseconds considering the waittime in the controller
    }
  }
}

class TestControllerManagerFallbackControllers
: public ControllerManagerFixture<controller_manager::ControllerManager>,
  public testing::WithParamInterface<unsigned int>
{
};

TEST_F(TestControllerManagerFallbackControllers, test_failure_on_same_controller_in_fallback_list)
{
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  const std::string test_controller_1_name = "test_controller_1";

  const std::vector<std::string> fallback_controllers = {test_controller_1_name, "random_ctrl2"};
  rclcpp::Parameter fallback_ctrls_parameter(
    test_controller_1_name + std::string(".fallback_controllers"), fallback_controllers);
  cm_->set_parameter(fallback_ctrls_parameter);
  {
    ControllerManagerRunner cm_runner(this);
    ASSERT_EQ(
      nullptr,
      cm_->load_controller(test_controller_1_name, test_controller::TEST_CONTROLLER_CLASS_NAME));
  }
}

TEST_F(TestControllerManagerFallbackControllers, test_failure_on_fallback_controller_not_configured)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";

  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {test_controller_2_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(controller_spec);  // add controller_1

    controller_spec.c = test_controller_2;
    controller_spec.info.name = test_controller_2_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_2
  }
  EXPECT_EQ(2u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller_1_name);
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {test_controller_1_name};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());
}

TEST_F(TestControllerManagerFallbackControllers, test_fallback_controllers_activation_simple_case)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";

  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {test_controller_2_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(controller_spec);  // add controller_1

    controller_spec.c = test_controller_2;
    controller_spec.info.name = test_controller_2_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_2
  }
  EXPECT_EQ(2u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller_1_name);
    cm_->configure_controller(test_controller_2_name);
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {test_controller_1_name};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());

  test_controller_1->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  EXPECT_EQ(
    controller_interface::return_type::ERROR,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_2->get_lifecycle_state().id());
}

TEST_F(
  TestControllerManagerFallbackControllers,
  test_fallback_controllers_failed_activation_on_missing_command_interface)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {"random_non_existing_interface/position"};
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";

  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {test_controller_2_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(controller_spec);  // add controller_1

    controller_spec.c = test_controller_2;
    controller_spec.info.name = test_controller_2_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_2
  }
  EXPECT_EQ(2u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller_1_name);
    cm_->configure_controller(test_controller_2_name);
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {test_controller_1_name};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());
}

TEST_F(
  TestControllerManagerFallbackControllers,
  test_fallback_controllers_failed_activation_on_missing_state_interface)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  state_itfs_cfg.names = {"non_existing_state_interface/position"};
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller_2->set_state_interface_configuration(state_itfs_cfg);
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";

  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {test_controller_2_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(controller_spec);  // add controller_1

    controller_spec.c = test_controller_2;
    controller_spec.info.name = test_controller_2_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_2
  }
  EXPECT_EQ(2u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    cm_->configure_controller(test_controller_1_name);
    cm_->configure_controller(test_controller_2_name);
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {test_controller_1_name};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());
}

TEST_F(
  TestControllerManagerFallbackControllers,
  test_fallback_controllers_valid_activation_if_one_or_more_fallback_controllers_are_already_active)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  // controller 1
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  // controller 2
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  // controller 3
  auto test_controller_3 = std::make_shared<test_controller::TestController>();
  controller_interface::InterfaceConfiguration itfs_cfg;
  itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  itfs_cfg.names = {"joint2/velocity"};
  test_controller_3->set_command_interface_configuration(itfs_cfg);
  test_controller_3->set_state_interface_configuration(itfs_cfg);
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";
  const std::string test_controller_3_name = "test_controller_3";

  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {
      test_controller_2_name, test_controller_3_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(controller_spec);  // add controller_1

    controller_spec.c = test_controller_2;
    controller_spec.info.name = test_controller_2_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_2

    controller_spec.c = test_controller_3;
    controller_spec.info.name = test_controller_3_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_3
  }

  EXPECT_EQ(3u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(2, test_controller_3.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_3->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_2_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_3_name));
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_3->get_lifecycle_state().id());

  /// @note Here the order is important do not change the starting order
  for (const auto & start_controller : {test_controller_3_name, test_controller_1_name})
  {
    // Start controller, will take effect at the end of the update function
    std::vector<std::string> start_controllers = {start_controller};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    {
      ControllerManagerRunner cm_runner(this);
      EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    }
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_3->get_lifecycle_state().id());

  test_controller_1->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  EXPECT_EQ(
    controller_interface::return_type::ERROR,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_3->get_lifecycle_state().id());
}

TEST_F(
  TestControllerManagerFallbackControllers,
  test_fallback_controllers_with_chainable_controllers_multiple_checks)
{
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";
  const std::string test_controller_3_name = "test_controller_3";
  const std::string test_controller_4_name = "test_chainable_controller_2";

  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  // controller 1
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  // controller 2
  cmd_itfs_cfg.names = {test_controller_4_name + "/joint1/position"};
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  // controller 3
  auto test_controller_3 = std::make_shared<test_controller::TestController>();
  controller_interface::InterfaceConfiguration itfs_cfg;
  itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint2/velocity"};
  itfs_cfg.names = {test_controller_4_name + "/joint2/velocity"};
  test_controller_3->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller_3->set_state_interface_configuration(itfs_cfg);

  // controller 4
  auto test_controller_4 = std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  itfs_cfg.names = {"joint2/velocity"};
  test_controller_4->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller_4->set_state_interface_configuration(itfs_cfg);
  test_controller_4->set_reference_interface_names({"joint1/position"});
  test_controller_4->set_exported_state_interface_names({"joint2/velocity"});

  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {
      test_controller_2_name, test_controller_3_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(controller_spec);  // add controller_1

    controller_spec.c = test_controller_2;
    controller_spec.info.name = test_controller_2_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_2

    controller_spec.c = test_controller_3;
    controller_spec.info.name = test_controller_3_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_3

    controller_spec.c = test_controller_4;
    controller_spec.info.name = test_controller_4_name;
    controller_spec.info.type = "test_chainable_controller::TestChainableController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_4
  }

  EXPECT_EQ(4u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(2, test_controller_3.use_count());
  EXPECT_EQ(2, test_controller_4.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_3->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_4->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_2_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_3_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_4_name));
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_3->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_4->get_lifecycle_state().id());

  // Start controller, will take effect at the end of the update function
  std::vector<std::string> start_controllers = {test_controller_1_name};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
  }

  // Now unload the controller_1 and set it up again with test_controller_3 alone and it should fail
  // as it doesn't have the chained state interface
  {
    ControllerManagerRunner cm_runner(this);
    cm_->unload_controller(test_controller_1_name);

    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {test_controller_3_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_1

    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));

    switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
  }

  // Now unload the controller_1 and set it up again with test_controller_2, test_controller_3 and
  // test_controller_4, and now it should work as all the controllers are in the list
  {
    ControllerManagerRunner cm_runner(this);
    cm_->unload_controller(test_controller_1_name);

    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    // It is expected to place all the chainable interfaces first, so they can make the interfaces
    // available
    controller_spec.info.fallback_controllers_names = {
      test_controller_4_name, test_controller_3_name, test_controller_2_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_1

    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));

    switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());

    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_controller_1->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller_2->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller_3->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller_4->get_lifecycle_state().id());

    test_controller_1->set_external_commands_for_testing(
      {std::numeric_limits<double>::quiet_NaN()});
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller_1->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_controller_2->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_controller_3->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_controller_4->get_lifecycle_state().id());
  }
}

TEST_F(
  TestControllerManagerFallbackControllers,
  test_fallback_controllers_with_chainable_controllers_other_failing_checks)
{
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";
  const std::string test_controller_3_name = "test_controller_3";
  const std::string test_controller_4_name = "test_chainable_controller_2";

  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint1/position"};
  // controller 1
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  // controller 2
  cmd_itfs_cfg.names = {test_controller_4_name + "/joint1/position"};
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  // controller 3
  auto test_controller_3 = std::make_shared<test_controller::TestController>();
  controller_interface::InterfaceConfiguration itfs_cfg;
  itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cmd_itfs_cfg.names = {"joint2/velocity"};
  itfs_cfg.names = {test_controller_4_name + "/joint2/velocity"};
  test_controller_3->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller_3->set_state_interface_configuration(itfs_cfg);

  // controller 4
  auto test_controller_4 = std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  itfs_cfg.names = {"joint2/velocity"};
  test_controller_4->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller_4->set_state_interface_configuration(itfs_cfg);
  test_controller_4->set_reference_interface_names({"modified_joint1/position"});
  test_controller_4->set_exported_state_interface_names({"modified_joint2/velocity"});

  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {
      test_controller_2_name, test_controller_4_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(controller_spec);  // add controller_1

    controller_spec.c = test_controller_2;
    controller_spec.info.name = test_controller_2_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_2

    controller_spec.c = test_controller_3;
    controller_spec.info.name = test_controller_3_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_3

    controller_spec.c = test_controller_4;
    controller_spec.info.name = test_controller_4_name;
    controller_spec.info.type = "test_chainable_controller::TestChainableController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_4
  }

  EXPECT_EQ(4u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(2, test_controller_3.use_count());
  EXPECT_EQ(2, test_controller_4.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_3->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_4->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_2_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_3_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_4_name));
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_3->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_4->get_lifecycle_state().id());

  std::vector<std::string> start_controllers = {test_controller_1_name};
  std::vector<std::string> stop_controllers = {};
  {
    // Now the controller_1 is set with test_controller_2 and test_controller_4_name and it should
    // fail as it has an non existing state interface Start controller, will take effect at the end
    // of the update function
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    {
      ControllerManagerRunner cm_runner(this);
      EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    }
  }

  // Now unload the controller_1 and set it up again with test_controller_3 and
  // test_controller_4_name and it should fail as it has an non existing state interface
  {
    ControllerManagerRunner cm_runner(this);
    cm_->unload_controller(test_controller_1_name);
    cm_->unload_controller(test_controller_4_name);

    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = test_controller_1;
    controller_spec.info.name = test_controller_1_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {
      test_controller_3_name, test_controller_4_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);  // add controller_1

    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));

    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
  }
}

TEST_F(
  TestControllerManagerFallbackControllers,
  test_fallback_controllers_no_duplicates_when_chain_group_shares_same_fallback)
{
  // Regression test: when multiple controllers in a chain group all have the same fallback
  // controller configured, the fallback list must contain unique entries

  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  controller_interface::InterfaceConfiguration state_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  const std::string chainable_controller_name = "test_chainable_controller_1";
  const std::string primary_controller_name = "test_controller_1";
  const std::string fallback_controller_name = "test_controller_2";

  // Chainable controller: uses joint1/position hardware, exports modified_joint1/position ref itf
  auto chainable_controller =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  state_itfs_cfg.names = {"joint2/velocity"};
  chainable_controller->set_command_interface_configuration(cmd_itfs_cfg);
  chainable_controller->set_state_interface_configuration(state_itfs_cfg);
  chainable_controller->set_reference_interface_names({"modified_joint1/position"});
  chainable_controller->set_exported_state_interface_names({"modified_joint2/velocity"});

  // Primary controller: uses chainable controller's reference interface → forms a chain group
  auto primary_controller = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {chainable_controller_name + "/modified_joint1/position"};
  primary_controller->set_command_interface_configuration(cmd_itfs_cfg);

  // Fallback controller: uses joint1/position directly
  auto fallback_controller = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  fallback_controller->set_command_interface_configuration(cmd_itfs_cfg);

  {
    ControllerManagerRunner cm_runner(this);
    controller_manager::ControllerSpec controller_spec;

    // Add chainable controller with fallback
    controller_spec.c = chainable_controller;
    controller_spec.info.name = chainable_controller_name;
    controller_spec.info.type = "test_chainable_controller::TestChainableController";
    controller_spec.info.fallback_controllers_names = {fallback_controller_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);

    // Add primary controller with the same fallback
    controller_spec.c = primary_controller;
    controller_spec.info.name = primary_controller_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {fallback_controller_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);

    // Add fallback controller (no fallback of its own)
    controller_spec.c = fallback_controller;
    controller_spec.info.name = fallback_controller_name;
    controller_spec.info.type = "test_controller::TestController";
    controller_spec.info.fallback_controllers_names = {};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);
  }

  EXPECT_EQ(3u, cm_->get_loaded_controllers().size());

  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(chainable_controller_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(primary_controller_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(fallback_controller_name));
  }

  // Activate chainable and primary controllers
  std::vector<std::string> start_controllers = {chainable_controller_name, primary_controller_name};
  std::vector<std::string> stop_controllers = {};
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

  ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
    << "switch_controller should be blocking until next update cycle";
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    chainable_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    primary_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    fallback_controller->get_lifecycle_state().id());

  // Make primary_controller fail — this deactivates the whole chain group (primary + chainable).
  // Both are in deactivate_controllers_list and both have fallback_controller_name as fallback.
  // Without the fix, fallback_controller_name would appear twice in fallback_controllers_list,
  // causing the second activate attempt to fail with "command interface already claimed".
  primary_controller->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  EXPECT_EQ(
    controller_interface::return_type::ERROR,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  // Both chain members must be deactivated, fallback must be active (activated exactly once)
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    primary_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    chainable_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    fallback_controller->get_lifecycle_state().id());
}

class TestControllerManagerControllerChainFailedUpdateCycle
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
};

TEST_F(
  TestControllerManagerControllerChainFailedUpdateCycle,
  test_failing_update_cycle_in_a_controller_chain)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  controller_interface::InterfaceConfiguration state_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // Controller names
  const std::string test_chainable_controller_1_name = "test_chainable_controller_1";
  const std::string test_chainable_controller_2_name = "test_chainable_controller_2";
  const std::string test_chainable_controller_3_name = "test_chainable_controller_3";
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";

  // chain controller 1
  auto test_chainable_controller_1 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_1->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_1->set_reference_interface_names({"modified_joint1/position"});
  test_chainable_controller_1->set_exported_state_interface_names({"modified_joint2/velocity"});

  // chain controller 2
  auto test_chainable_controller_2 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {test_chainable_controller_1_name + "/modified_joint1/position"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_2->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_2->set_reference_interface_names({"modified_joint1/position"});
  test_chainable_controller_2->set_exported_state_interface_names({"modified_joint2/velocity"});

  // chain controller 3
  auto test_chainable_controller_3 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {test_chainable_controller_2_name + "/modified_joint1/position"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_3->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_3->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_3->set_reference_interface_names({"modified_joint1/position"});
  test_chainable_controller_3->set_exported_state_interface_names({"modified_joint2/velocity"});

  // controller 1
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {test_chainable_controller_3_name + "/modified_joint1/position"};
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller_1->set_state_interface_configuration(state_itfs_cfg);

  // controller 2
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {"joint2/velocity"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_controller_2->set_state_interface_configuration(state_itfs_cfg);
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);

  {
    cm_->add_controller(
      test_chainable_controller_1, test_chainable_controller_1_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_2, test_chainable_controller_2_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_3, test_chainable_controller_3_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_controller_1, test_controller_1_name, test_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_controller_2, test_controller_2_name, test_controller::TEST_CONTROLLER_CLASS_NAME);
  }

  EXPECT_EQ(5u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_chainable_controller_1.use_count());
  EXPECT_EQ(2, test_chainable_controller_2.use_count());
  EXPECT_EQ(2, test_chainable_controller_3.use_count());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_chainable_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_chainable_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_chainable_controller_3->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller_2->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_1_name));
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_2_name));
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_3_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));
    EXPECT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_2_name));
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_chainable_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_chainable_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_chainable_controller_3->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_1->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller_2->get_lifecycle_state().id());

  std::vector<std::string> start_controllers = {
    test_controller_1_name, test_controller_2_name, test_chainable_controller_1_name,
    test_chainable_controller_2_name, test_chainable_controller_3_name};
  auto activate_all_controllers = [&]()
  {
    std::vector<std::string> stop_controllers = {};
    // Start controller, will take effect at the end of the update function
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    {
      ControllerManagerRunner cm_runner(this);
      EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    }
  };
  activate_all_controllers();

  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_chainable_controller_1->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_chainable_controller_2->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_chainable_controller_3->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_1->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    test_controller_2->get_lifecycle_state().id());

  auto run_10_update_cycles = [&]()
  {
    // Let's emulate 10 update cycles and it should be working
    for (int i = 0; i < 10; ++i)
    {
      ASSERT_EQ(
        controller_interface::return_type::OK,
        cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    }
  };

  auto check_for_inactive_chain = [&]()
  {
    ASSERT_EQ(
      controller_interface::return_type::ERROR,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller_1->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller_2->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller_3->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller_1->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_controller_2->get_lifecycle_state().id());
  };

  start_controllers = {
    test_controller_1_name, test_chainable_controller_1_name, test_chainable_controller_2_name,
    test_chainable_controller_3_name};
  run_10_update_cycles();
  test_controller_1->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  check_for_inactive_chain();

  test_controller_1->set_external_commands_for_testing({0.0});
  activate_all_controllers();
  run_10_update_cycles();
  test_chainable_controller_1->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain();

  test_chainable_controller_1->update_return_value = controller_interface::return_type::OK;
  activate_all_controllers();
  run_10_update_cycles();
  test_chainable_controller_2->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain();

  test_chainable_controller_2->update_return_value = controller_interface::return_type::OK;
  activate_all_controllers();
  run_10_update_cycles();
  test_chainable_controller_3->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain();
}

TEST_F(
  TestControllerManagerControllerChainFailedUpdateCycle,
  test_failing_update_cycle_in_a_complex_controller_chain)
{
  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  controller_interface::InterfaceConfiguration state_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // Controller names
  const std::string test_chainable_controller_1_name = "test_chainable_controller_1";
  const std::string test_chainable_controller_2_name = "test_chainable_controller_2";
  const std::string test_chainable_controller_3_name = "test_chainable_controller_3";
  const std::string test_chainable_controller_4_name = "test_chainable_controller_4";
  const std::string test_chainable_controller_5_name = "test_chainable_controller_5";
  const std::string test_chainable_controller_6_name = "test_chainable_controller_6";
  const std::string test_chainable_controller_7_name = "test_chainable_controller_7";
  const std::string test_controller_1_name = "test_controller_1";
  const std::string test_controller_2_name = "test_controller_2";

  // chain controller 1
  auto test_chainable_controller_1 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_1->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_1->set_reference_interface_names({"modified_joint1/position"});
  test_chainable_controller_1->set_exported_state_interface_names({"modified_joint2/velocity"});

  // chain controller 2
  auto test_chainable_controller_2 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/max_velocity"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_2->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_2->set_reference_interface_names({"modified_joint1/max_velocity"});
  test_chainable_controller_2->set_exported_state_interface_names({"modified_joint2/velocity"});

  // chain controller 3
  auto test_chainable_controller_3 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint2/velocity"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_3->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_3->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_3->set_reference_interface_names({"modified_joint2/velocity"});
  test_chainable_controller_3->set_exported_state_interface_names({"modified_joint2/velocity"});

  // chain controller 4
  auto test_chainable_controller_4 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint3/velocity"};
  state_itfs_cfg.names = {"joint3/velocity"};
  test_chainable_controller_4->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_4->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_4->set_reference_interface_names({"modified_joint3/velocity"});
  test_chainable_controller_4->set_exported_state_interface_names({"modified_joint3/velocity"});

  // chain controller 5
  auto test_chainable_controller_5 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {
    test_chainable_controller_1_name + "/modified_joint1/position",
    test_chainable_controller_2_name + "/modified_joint1/max_velocity"};
  state_itfs_cfg.names = {"joint2/velocity", "joint3/velocity"};
  test_chainable_controller_5->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_5->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_5->set_reference_interface_names({"modified_joint1/position"});
  test_chainable_controller_5->set_exported_state_interface_names({"modified_joint1/velocity"});

  // chain controller 6
  auto test_chainable_controller_6 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {
    test_chainable_controller_3_name + "/modified_joint2/velocity",
    test_chainable_controller_4_name + "/modified_joint3/velocity"};
  state_itfs_cfg.names = {
    "joint2/velocity", "joint3/velocity",
    test_chainable_controller_7_name + "/joint2/max_acceleration"};
  test_chainable_controller_6->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_6->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_6->set_reference_interface_names({"modified_joint2/velocity"});
  test_chainable_controller_6->set_exported_state_interface_names({"modified_joint2/velocity"});

  // chain controller 7
  auto test_chainable_controller_7 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint2/max_acceleration"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_7->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_7->set_state_interface_configuration(state_itfs_cfg);
  test_chainable_controller_7->set_reference_interface_names({"modified_joint2/max_acceleration"});
  test_chainable_controller_7->set_exported_state_interface_names({"joint2/max_acceleration"});

  // controller 1
  auto test_controller_1 = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {test_chainable_controller_5_name + "/modified_joint1/position"};
  // this is to create a closed-loop instance in the control design
  state_itfs_cfg.names = {test_chainable_controller_1_name + "/modified_joint2/velocity"};
  test_controller_1->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller_1->set_state_interface_configuration(state_itfs_cfg);

  // controller 2
  auto test_controller_2 = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {test_chainable_controller_6_name + "/modified_joint2/velocity"};
  state_itfs_cfg.names = {"joint2/velocity"};
  test_controller_2->set_state_interface_configuration(state_itfs_cfg);
  test_controller_2->set_command_interface_configuration(cmd_itfs_cfg);

  {
    cm_->add_controller(
      test_chainable_controller_2, test_chainable_controller_2_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_1, test_chainable_controller_1_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_6, test_chainable_controller_6_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_3, test_chainable_controller_3_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_controller_1, test_controller_1_name, test_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_4, test_chainable_controller_4_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_controller_2, test_controller_2_name, test_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_5, test_chainable_controller_5_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    cm_->add_controller(
      test_chainable_controller_7, test_chainable_controller_7_name,
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  }

  EXPECT_EQ(9u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_chainable_controller_1.use_count());
  EXPECT_EQ(2, test_chainable_controller_2.use_count());
  EXPECT_EQ(2, test_chainable_controller_3.use_count());
  EXPECT_EQ(2, test_chainable_controller_4.use_count());
  EXPECT_EQ(2, test_chainable_controller_5.use_count());
  EXPECT_EQ(2, test_chainable_controller_6.use_count());
  EXPECT_EQ(2, test_chainable_controller_7.use_count());
  EXPECT_EQ(2, test_controller_1.use_count());
  EXPECT_EQ(2, test_controller_2.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  auto check_controllers_state = [&](const std::vector<int> state)
  {
    ASSERT_EQ(state[0], test_chainable_controller_1->get_lifecycle_state().id());
    ASSERT_EQ(state[1], test_chainable_controller_2->get_lifecycle_state().id());
    ASSERT_EQ(state[2], test_chainable_controller_3->get_lifecycle_state().id());
    ASSERT_EQ(state[3], test_chainable_controller_4->get_lifecycle_state().id());
    ASSERT_EQ(state[4], test_chainable_controller_5->get_lifecycle_state().id());
    ASSERT_EQ(state[5], test_chainable_controller_6->get_lifecycle_state().id());
    ASSERT_EQ(state[6], test_chainable_controller_7->get_lifecycle_state().id());
    ASSERT_EQ(state[7], test_controller_1->get_lifecycle_state().id());
    ASSERT_EQ(state[8], test_controller_2->get_lifecycle_state().id());
  };
  check_controllers_state(
    std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED));

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_6_name));
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_1_name));
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_7_name));
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_2_name));
    ASSERT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_1_name));
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_5_name));
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_3_name));
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_4_name));
    ASSERT_EQ(
      controller_interface::return_type::OK, cm_->configure_controller(test_controller_2_name));
  }

  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE));

  std::vector<std::string> start_controllers = {
    test_controller_1_name,           test_controller_2_name,
    test_chainable_controller_1_name, test_chainable_controller_2_name,
    test_chainable_controller_3_name, test_chainable_controller_4_name,
    test_chainable_controller_5_name, test_chainable_controller_6_name,
    test_chainable_controller_7_name};
  auto activate_controllers = [&]()
  {
    std::vector<std::string> stop_controllers = {};
    // Start controller, will take effect at the end of the update function
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    {
      ControllerManagerRunner cm_runner(this);
      EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    }
  };
  activate_controllers();

  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));

  auto run_5_update_cycles = [&]()
  {
    // Let's emulate 5 update cycles and it should be working
    for (int i = 0; i < 5; ++i)
    {
      ASSERT_EQ(
        controller_interface::return_type::OK,
        cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    }
  };

  auto check_for_inactive_chain_1 = [&]()
  {
    ASSERT_EQ(
      controller_interface::return_type::ERROR,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

    check_controllers_state(
      {lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE});
  };

  start_controllers = {
    test_controller_1_name, test_chainable_controller_1_name, test_chainable_controller_2_name,
    test_chainable_controller_5_name};
  run_5_update_cycles();
  test_controller_1->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  check_for_inactive_chain_1();
  test_controller_1->set_external_commands_for_testing({0.0});

  activate_controllers();
  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));
  run_5_update_cycles();
  test_chainable_controller_1->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain_1();
  test_chainable_controller_1->update_return_value = controller_interface::return_type::OK;

  activate_controllers();
  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));
  run_5_update_cycles();
  test_chainable_controller_2->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain_1();
  test_chainable_controller_2->update_return_value = controller_interface::return_type::OK;

  activate_controllers();
  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));
  run_5_update_cycles();
  test_chainable_controller_5->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain_1();
  test_chainable_controller_5->update_return_value = controller_interface::return_type::OK;

  activate_controllers();
  run_5_update_cycles();
  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));

  // Now let's check the 2nd chain
  auto check_for_inactive_chain_2 = [&]()
  {
    ASSERT_EQ(
      controller_interface::return_type::ERROR,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

    check_controllers_state(
      {lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE});
  };
  start_controllers = {
    test_controller_2_name, test_chainable_controller_3_name, test_chainable_controller_4_name,
    test_chainable_controller_6_name, test_chainable_controller_7_name};

  run_5_update_cycles();
  test_controller_2->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  check_for_inactive_chain_2();
  test_controller_2->set_external_commands_for_testing({0.0});

  activate_controllers();
  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));
  run_5_update_cycles();
  test_chainable_controller_3->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain_2();
  test_chainable_controller_3->update_return_value = controller_interface::return_type::OK;

  activate_controllers();
  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));
  run_5_update_cycles();
  test_chainable_controller_4->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain_2();
  test_chainable_controller_4->update_return_value = controller_interface::return_type::OK;

  activate_controllers();
  check_controllers_state(std::vector<int>(9, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE));
  run_5_update_cycles();
  test_chainable_controller_6->update_return_value = controller_interface::return_type::ERROR;
  check_for_inactive_chain_2();
  test_chainable_controller_6->update_return_value = controller_interface::return_type::OK;
}

class TestControllerManagerChainableControllerFailedActivation
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
protected:
  static controller_interface::InterfaceConfiguration individual(
    const std::vector<std::string> & names)
  {
    return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
  }

  // chainable controller commanding command_interface, exporting modified_joint<suffix>/position
  std::shared_ptr<test_chainable_controller::TestChainableController> add_chainable_controller(
    const std::string & name, const std::string & command_interface, const std::string & suffix)
  {
    auto controller = std::make_shared<test_chainable_controller::TestChainableController>();
    controller->set_command_interface_configuration(individual({command_interface}));
    controller->set_state_interface_configuration(individual({"joint2/velocity"}));
    controller->set_reference_interface_names({"modified_joint" + suffix + "/position"});
    cm_->add_controller(controller, name, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    return controller;
  }

  void configure_controllers(const std::vector<std::string> & names)
  {
    for (const auto & name : names)
    {
      EXPECT_EQ(controller_interface::return_type::OK, cm_->configure_controller(name));
    }
  }

  controller_interface::return_type switch_strict(
    const std::vector<std::string> & start_controllers,
    const std::vector<std::string> & stop_controllers = {})
  {
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    // the updater thread handles the switch, a loaded machine can need more than a few cycles
    EXPECT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::seconds(5)))
      << "switch_controller should be blocking until next update cycle";
    return switch_future.get();
  }

  std::vector<std::string> claimed_interfaces(const std::string & controller_name)
  {
    for (const auto & controller : cm_->get_loaded_controllers())
    {
      if (controller.info.name == controller_name)
      {
        return controller.info.claimed_interfaces;
      }
    }
    return {};
  }
};

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_chainable_controllers_failed_activation_and_then_reconfiguring_it)
{
  const std::string test_controller_name = "test_chainable_controller_2";

  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  controller_interface::InterfaceConfiguration itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // controller 4
  auto test_chainable_controller =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller->set_state_interface_configuration(itfs_cfg);
  test_chainable_controller->set_reference_interface_names({"modified_joint1/position"});
  test_chainable_controller->set_exported_state_interface_names({"modified_joint2/velocity"});
  test_chainable_controller->fail_on_activate = true;

  cm_->add_controller(
    test_chainable_controller, test_chainable_controller::TEST_CONTROLLER_NAME,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_chainable_controller.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_chainable_controller->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller::TEST_CONTROLLER_NAME));
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_chainable_controller->get_lifecycle_state().id());

  std::vector<std::string> start_controllers = {test_chainable_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  {
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));

    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
    {
      ControllerManagerRunner cm_runner(this);
      EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    }
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_chainable_controller->get_lifecycle_state().id());
  // Now, after reconfiguring it, it should work
  test_chainable_controller->fail_on_activate = false;

  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller::TEST_CONTROLLER_NAME));
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller->get_lifecycle_state().id());

    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_chainable_controller->get_lifecycle_state().id());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_chainable_controllers_failed_activation_stops_all_list)
{
  const std::string test_chainable_controller_2_name = "test_chainable_controller_2";

  const auto strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  controller_interface::InterfaceConfiguration itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  // controller 1
  auto test_chainable_controller =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint1/position"};
  itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller->set_state_interface_configuration(itfs_cfg);
  test_chainable_controller->set_reference_interface_names({"modified_joint1/position"});
  test_chainable_controller->set_exported_state_interface_names({"modified_joint2/velocity"});
  test_chainable_controller->fail_on_activate = false;

  auto test_chainable_controller_2 =
    std::make_shared<test_chainable_controller::TestChainableController>();
  cmd_itfs_cfg.names = {"joint2/velocity"};
  itfs_cfg.names = {"joint2/velocity"};
  test_chainable_controller_2->set_command_interface_configuration(cmd_itfs_cfg);
  test_chainable_controller_2->set_state_interface_configuration(itfs_cfg);
  test_chainable_controller_2->set_reference_interface_names({"modified_joint2/position"});
  test_chainable_controller_2->set_exported_state_interface_names({"modified_joint2/velocity"});
  test_chainable_controller_2->fail_on_activate = false;

  auto test_controller = std::make_shared<test_controller::TestController>();
  cmd_itfs_cfg.names = {
    std::string(test_chainable_controller::TEST_CONTROLLER_NAME) + "/modified_joint1/position"};
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);
  test_controller->set_state_interface_configuration(itfs_cfg);

  cm_->add_controller(
    test_chainable_controller, test_chainable_controller::TEST_CONTROLLER_NAME,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    test_chainable_controller_2, test_chainable_controller_2_name,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);

  EXPECT_EQ(3u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_chainable_controller.use_count());
  EXPECT_EQ(2, test_chainable_controller_2.use_count());
  EXPECT_EQ(2, test_controller.use_count());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_chainable_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_chainable_controller_2->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  // configure controllers
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller::TEST_CONTROLLER_NAME));
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller_2_name));
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
  }

  std::vector<std::string> start_controllers = {
    test_chainable_controller::TEST_CONTROLLER_NAME, test_chainable_controller_2_name,
    test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  {
    ControllerManagerRunner cm_runner(this);

    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_chainable_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_chainable_controller_2->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_controller->get_lifecycle_state().id());

    // Now deactivate all the controllers
    auto switch_future_2 = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      stop_controllers, start_controllers, strictness, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future_2.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(controller_interface::return_type::OK, switch_future_2.get());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller_2->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller->get_lifecycle_state().id());
  }

  // Now, let's make the first controller fail on activation and see that all the controllers are
  // set to inactive in strict mode
  test_chainable_controller->fail_on_activate = true;
  {
    ControllerManagerRunner cm_runner(this);

    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, strictness, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      test_chainable_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller_2->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller->get_lifecycle_state().id());
  }

  // Now, reconfigure and test with BEST_EFFORT strictness and see that the other two controllers
  // are active
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_chainable_controller::TEST_CONTROLLER_NAME));
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_chainable_controller->get_lifecycle_state().id());

    const auto best_effort_strictness =
      controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, best_effort_strictness, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      test_chainable_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      test_chainable_controller_2->get_lifecycle_state().id());
    // test controller needs to be inactive as it depends on the failed controller's interface
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      test_controller->get_lifecycle_state().id());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_keeps_restarted_chainable_controller_active)
{
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string failing_name = "failing_preceding_controller";
  // chainable controller, active in non-chained mode before the failing switch
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  // controller claiming the reference interface of the chainable controller, fails on activation
  auto failing =
    add_chainable_controller(failing_name, chainable_name + "/modified_joint1/position", "3");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, failing_name});
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({chainable_name}));
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_FALSE(chainable->is_in_chained_mode());

    // activating the failing controller restarts the chainable controller in chained mode, the
    // STRICT rollback has to bring it back to the state it had before the switch
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_strict({failing_name}));
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, failing->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_FALSE(chainable->is_in_chained_mode());
    EXPECT_EQ(std::vector<std::string>{"joint1/position"}, claimed_interfaces(chainable_name));
    EXPECT_TRUE(claimed_interfaces(failing_name).empty());
  }

  // once the failing controller is fixed, it can chain into the chainable controller
  failing->fail_on_activate = false;
  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({failing_name});
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({failing_name}));
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, failing->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_TRUE(chainable->is_in_chained_mode());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_does_not_restore_failed_restarted_chainable_controller)
{
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string preceding_name = "preceding_controller";
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  auto preceding =
    add_chainable_controller(preceding_name, chainable_name + "/modified_joint1/position", "3");

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, preceding_name});
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({chainable_name}));
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());

    // the chainable controller fails once when it is restarted in chained mode and stays inactive,
    // so it could be activated again, but the STRICT rollback must not retry it
    const size_t activate_calls = chainable->activate_calls;
    chainable->fail_on_activate_call = activate_calls + 1;
    controller_interface::return_type ret = controller_interface::return_type::OK;
    EXPECT_NO_THROW(ret = switch_strict({preceding_name}));
    EXPECT_EQ(controller_interface::return_type::ERROR, ret);
    EXPECT_EQ(activate_calls + 1, chainable->activate_calls);
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding->get_lifecycle_state().id());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_restores_explicitly_restarted_controller)
{
  const std::string restarted_name = "restarted_controller";
  const std::string failing_name = "failing_controller";
  auto restarted = std::make_shared<test_controller::TestController>();
  restarted->set_command_interface_configuration(individual({"joint1/position"}));
  restarted->set_state_interface_configuration(individual({"joint2/velocity"}));
  cm_->add_controller(restarted, restarted_name, test_controller::TEST_CONTROLLER_CLASS_NAME);
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({restarted_name, failing_name});
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({restarted_name}));
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, restarted->get_lifecycle_state().id());

    // restart the active controller in the same STRICT switch as the failing controller
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict({restarted_name, failing_name}, {restarted_name}));
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, failing->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, restarted->get_lifecycle_state().id());
    EXPECT_EQ(std::vector<std::string>{"joint1/position"}, claimed_interfaces(restarted_name));
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_restores_restarted_chain_in_chained_mode)
{
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string preceding_name = "preceding_controller";
  const std::string failing_name = "failing_controller";
  const std::string chained_reference = chainable_name + "/modified_joint1/position";
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  auto preceding = add_chainable_controller(preceding_name, chained_reference, "3");
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, preceding_name, failing_name});
    EXPECT_EQ(
      controller_interface::return_type::OK, switch_strict({chainable_name, preceding_name}));
    EXPECT_TRUE(chainable->is_in_chained_mode());

    // restart the whole chain in the same STRICT switch as the failing controller, the chain has
    // to come back as it was, with the chainable controller in chained mode
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict(
        {chainable_name, preceding_name, failing_name}, {chainable_name, preceding_name}));
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, failing->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_TRUE(chainable->is_in_chained_mode());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding->get_lifecycle_state().id());
    EXPECT_EQ(std::vector<std::string>{chained_reference}, claimed_interfaces(preceding_name));
    EXPECT_EQ(std::vector<std::string>{"joint1/position"}, claimed_interfaces(chainable_name));
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_does_not_keep_chained_controller_without_restored_preceding)
{
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string preceding_name = "preceding_controller";
  const std::string failing_name = "failing_controller";
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  auto preceding =
    add_chainable_controller(preceding_name, chainable_name + "/modified_joint1/position", "3");
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, preceding_name, failing_name});
    EXPECT_EQ(
      controller_interface::return_type::OK, switch_strict({chainable_name, preceding_name}));

    // the preceding controller comes back in the switch but fails when it is restored, so the
    // chainable controller must not stay active in chained mode without anyone writing its
    // reference
    const size_t preceding_activate_calls = preceding->activate_calls;
    preceding->fail_on_activate_call = preceding_activate_calls + 2;
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict(
        {chainable_name, preceding_name, failing_name}, {chainable_name, preceding_name}));
    // the activation in the switch and the restore both reached on_activate
    EXPECT_EQ(preceding_activate_calls + 2, preceding->activate_calls);
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding->get_lifecycle_state().id());
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_FALSE(chainable->is_in_chained_mode());
    EXPECT_TRUE(claimed_interfaces(chainable_name).empty());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_does_not_keep_preceding_controller_without_restored_chainable)
{
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string preceding_name = "preceding_controller";
  const std::string failing_name = "failing_controller";
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  auto preceding =
    add_chainable_controller(preceding_name, chainable_name + "/modified_joint1/position", "3");
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, preceding_name, failing_name});
    EXPECT_EQ(
      controller_interface::return_type::OK, switch_strict({chainable_name, preceding_name}));

    // the chainable controller comes back in the switch but fails when it is restored, so the
    // preceding controller must not stay active writing to an unavailable reference interface
    const size_t chainable_activate_calls = chainable->activate_calls;
    chainable->fail_on_activate_call = chainable_activate_calls + 2;
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict(
        {chainable_name, preceding_name, failing_name}, {chainable_name, preceding_name}));
    // the activation in the switch and the restore both reached on_activate
    EXPECT_EQ(chainable_activate_calls + 2, chainable->activate_calls);
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_FALSE(chainable->is_in_chained_mode());
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding->get_lifecycle_state().id());
    EXPECT_TRUE(claimed_interfaces(preceding_name).empty());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_does_not_keep_reader_of_unrestored_exported_state)
{
  const std::string provider_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string reader_name = "reader_controller";
  const std::string failing_name = "failing_controller";
  const std::string exported_state = provider_name + "/modified_joint2/velocity";
  auto provider = add_chainable_controller(provider_name, "joint1/position", "1");
  provider->set_exported_state_interface_names({"modified_joint2/velocity"});
  auto reader = add_chainable_controller(reader_name, "joint3/velocity", "3");
  reader->set_state_interface_configuration(individual({exported_state}));
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({provider_name, reader_name, failing_name});
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({provider_name, reader_name}));
    EXPECT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, reader->get_lifecycle_state().id());

    // the reader is restored before the provider, which then fails its restore, so the reader must
    // not stay active reading a state interface that nobody updates
    provider->fail_on_activate_call = provider->activate_calls + 2;
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict({reader_name, provider_name, failing_name}, {reader_name, provider_name}));
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, provider->get_lifecycle_state().id());
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, reader->get_lifecycle_state().id());
    EXPECT_TRUE(claimed_interfaces(reader_name).empty());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_does_not_keep_best_effort_writer_of_unrestored_reference)
{
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string writer_name = "writer_controller";
  const std::string failing_name = "failing_controller";
  const std::string chained_reference = chainable_name + "/modified_joint1/position";
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  auto writer = add_chainable_controller(writer_name, chained_reference, "3");
  writer->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL_BEST_EFFORT,
     {chained_reference}});
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, writer_name, failing_name});
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({chainable_name}));
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({writer_name}));
    EXPECT_EQ(std::vector<std::string>{chained_reference}, claimed_interfaces(writer_name));

    // the writer is restored before the chainable controller, which then fails its restore; the
    // reference loaned to the writer is no longer reported by its best-effort configuration
    chainable->fail_on_activate_call = chainable->activate_calls + 2;
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict({writer_name, chainable_name, failing_name}, {writer_name, chainable_name}));
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, writer->get_lifecycle_state().id());
    EXPECT_TRUE(claimed_interfaces(writer_name).empty());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_finishes_when_inconsistent_restored_controller_cannot_stop)
{
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string preceding_name = "preceding_controller";
  const std::string failing_name = "failing_controller";
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  auto preceding =
    add_chainable_controller(preceding_name, chainable_name + "/modified_joint1/position", "3");
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, preceding_name, failing_name});
    EXPECT_EQ(
      controller_interface::return_type::OK, switch_strict({chainable_name, preceding_name}));

    // the preceding controller fails its restore and the chainable controller, left in chained
    // mode without a writer, refuses to be stopped: the rollback has to finish anyway
    // it is deactivated by the switch, by the rollback, and then by the consistency check
    // only the third stop is refused, so a retry of the refused stop shows up in the call count
    // instead of blocking the switch
    preceding->fail_on_activate_call = preceding->activate_calls + 2;
    const size_t chainable_deactivate_calls = chainable->deactivate_calls;
    chainable->fail_on_deactivate_call = chainable_deactivate_calls + 3;
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict(
        {chainable_name, preceding_name, failing_name}, {chainable_name, preceding_name}));
    EXPECT_EQ(chainable_deactivate_calls + 3, chainable->deactivate_calls);
    EXPECT_NE(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding->get_lifecycle_state().id());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_rechecks_reader_after_provider_refuses_to_stop)
{
  const std::string provider_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string writer_name = "writer_controller";
  const std::string reader_name = "reader_controller";
  const std::string failing_name = "failing_controller";
  const std::string exported_state = provider_name + "/modified_joint2/velocity";
  auto provider = add_chainable_controller(provider_name, "joint1/position", "1");
  provider->set_exported_state_interface_names({"modified_joint2/velocity"});
  auto writer =
    add_chainable_controller(writer_name, provider_name + "/modified_joint1/position", "3");
  auto reader = add_chainable_controller(reader_name, "joint3/velocity", "5");
  reader->set_state_interface_configuration(individual({exported_state}));
  auto failing = add_chainable_controller(failing_name, "joint2/velocity", "4");
  failing->fail_on_activate = true;

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({provider_name, writer_name, reader_name, failing_name});
    EXPECT_EQ(
      controller_interface::return_type::OK,
      switch_strict({provider_name, writer_name, reader_name}));
    EXPECT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, reader->get_lifecycle_state().id());

    // the writer fails its restore, so the provider is left in chained mode without a writer and
    // refuses the stop of the consistency check, which still withdraws its exported state. The
    // reader can be checked before the provider, it has to be checked again after that stop.
    writer->fail_on_activate_call = writer->activate_calls + 2;
    const size_t provider_deactivate_calls = provider->deactivate_calls;
    provider->fail_on_deactivate_call = provider_deactivate_calls + 3;
    EXPECT_EQ(
      controller_interface::return_type::ERROR,
      switch_strict(
        {provider_name, writer_name, reader_name, failing_name},
        {provider_name, writer_name, reader_name}));
    EXPECT_EQ(provider_deactivate_calls + 3, provider->deactivate_calls);
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, writer->get_lifecycle_state().id());
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, reader->get_lifecycle_state().id());
    EXPECT_TRUE(claimed_interfaces(reader_name).empty());
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_fallback_activation_does_not_switch_back_rejected_hardware_switch)
{
  const std::string failing_update_name = "failing_update_controller";
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string writer_name = "writer_controller";
  const std::string observer_name = "observer_controller";
  auto failing_update = std::make_shared<test_controller::TestController>();
  failing_update->set_command_interface_configuration(individual({"joint1/position"}));
  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = failing_update;
    controller_spec.info.name = failing_update_name;
    controller_spec.info.type = test_controller::TEST_CONTROLLER_CLASS_NAME;
    controller_spec.info.fallback_controllers_names = {chainable_name, writer_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);
  }
  // fallback chain: the writer needs the reference of the chainable controller, which is not
  // available when the hardware switch of the fallback is prepared, and fails its activation
  auto chainable = add_chainable_controller(chainable_name, "joint1/position", "1");
  auto writer =
    add_chainable_controller(writer_name, chainable_name + "/modified_joint1/position", "3");
  writer->fail_on_activate = true;
  // reads joint1/position, which the test actuator changes on every prepare and perform call
  auto observer = std::make_shared<test_controller::TestController>();
  observer->set_state_interface_configuration(individual({"joint1/position"}));
  cm_->add_controller(observer, observer_name, test_controller::TEST_CONTROLLER_CLASS_NAME);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({failing_update_name, chainable_name, writer_name, observer_name});
    EXPECT_EQ(
      controller_interface::return_type::OK, switch_strict({failing_update_name, observer_name}));
  }
  ASSERT_EQ(1u, observer->get_state_interface_data().size());
  const double joint1_position = observer->get_state_interface_data()[0];

  failing_update->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  EXPECT_EQ(
    controller_interface::return_type::ERROR,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_NE(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, failing_update->get_lifecycle_state().id());
  EXPECT_NE(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
  EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, writer->get_lifecycle_state().id());
  // the hardware rejected the switch to the fallback, so the rollback has nothing to switch back
  EXPECT_DOUBLE_EQ(joint1_position, observer->get_state_interface_data()[0]);
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_switches_back_hardware_interface_with_controller_name_prefix)
{
  // the hardware interface joint1/position has the name of this controller as prefix
  const std::string chainable_name = "joint1";
  const std::string writer_name = "writer_controller";
  const std::string observer_name = "observer_controller";
  auto chainable = add_chainable_controller(chainable_name, "joint2/velocity", "1");
  auto writer = add_chainable_controller(writer_name, "joint1/position", "3");
  writer->fail_on_activate = true;
  // reads joint1/position, which the test actuator changes on every prepare and perform call
  auto observer = std::make_shared<test_controller::TestController>();
  observer->set_state_interface_configuration(individual({"joint1/position"}));
  cm_->add_controller(observer, observer_name, test_controller::TEST_CONTROLLER_CLASS_NAME);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({chainable_name, writer_name, observer_name});
    EXPECT_EQ(
      controller_interface::return_type::OK, switch_strict({chainable_name, observer_name}));
    ASSERT_EQ(1u, observer->get_state_interface_data().size());
    const double joint1_position = observer->get_state_interface_data()[0];

    EXPECT_EQ(controller_interface::return_type::ERROR, switch_strict({writer_name}));
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, chainable->get_lifecycle_state().id());
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, writer->get_lifecycle_state().id());
    // the actuator is prepared and performed for the switch and again for the switch back
    EXPECT_NEAR(joint1_position + 2 * (0.001 + 0.1), observer->get_state_interface_data()[0], 1e-9);
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_activation_with_provider_error_switches_back_hardware_interface)
{
  const std::string provider_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string writer_name = "writer_controller";
  const std::string observer_name = "observer_controller";
  auto provider = add_chainable_controller(provider_name, "joint1/position", "1");
  // the provider leaves the inactive state, but keeps its reference interfaces registered
  provider->fail_on_activate = true;
  auto writer =
    add_chainable_controller(writer_name, provider_name + "/modified_joint1/position", "3");
  // reads joint1/position, which the test actuator changes on every prepare and perform call
  auto observer = std::make_shared<test_controller::TestController>();
  observer->set_state_interface_configuration(individual({"joint1/position"}));
  cm_->add_controller(observer, observer_name, test_controller::TEST_CONTROLLER_CLASS_NAME);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({provider_name, writer_name, observer_name});
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({observer_name}));
    ASSERT_EQ(1u, observer->get_state_interface_data().size());
    const double joint1_position = observer->get_state_interface_data()[0];

    EXPECT_EQ(
      controller_interface::return_type::ERROR, switch_strict({provider_name, writer_name}));
    const auto provider_state = provider->get_lifecycle_state().id();
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, provider_state);
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, provider_state);
    EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, writer->get_lifecycle_state().id());
    // the actuator is prepared and performed for the switch and again for the switch back
    EXPECT_NEAR(joint1_position + 2 * (0.001 + 0.1), observer->get_state_interface_data()[0], 1e-9);
  }
}

TEST_F(
  TestControllerManagerChainableControllerFailedActivation,
  test_strict_failed_fallback_activation_with_cleaned_up_chainable_controller)
{
  const std::string failing_update_name = "failing_update_controller";
  const std::string chainable_name = test_chainable_controller::TEST_CONTROLLER_NAME;
  const std::string writer_name = "writer_controller";
  auto failing_update = std::make_shared<test_controller::TestController>();
  failing_update->set_command_interface_configuration(individual({"joint1/position"}));
  {
    controller_manager::ControllerSpec controller_spec;
    controller_spec.c = failing_update;
    controller_spec.info.name = failing_update_name;
    controller_spec.info.type = test_controller::TEST_CONTROLLER_CLASS_NAME;
    controller_spec.info.fallback_controllers_names = {writer_name};
    controller_spec.last_update_cycle_time = std::make_shared<rclcpp::Time>(0);
    cm_->add_controller(controller_spec);
  }
  // the fallback writer commands a reference of the chainable controller, which is cleaned up
  // before the fallback runs, so the reference is gone and the controller has no exported
  // interfaces
  auto chainable = add_chainable_controller(chainable_name, "joint2/velocity", "1");
  auto writer =
    add_chainable_controller(writer_name, chainable_name + "/modified_joint1/position", "3");

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    configure_controllers({failing_update_name, chainable_name, writer_name});
    // the fallback is checked against the references available before the switch
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({chainable_name}));
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({failing_update_name}));
    EXPECT_EQ(controller_interface::return_type::OK, switch_strict({}, {chainable_name}));
    EXPECT_EQ(controller_interface::return_type::OK, cm_->cleanup_controller(chainable_name));
  }
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, chainable->get_lifecycle_state().id());

  failing_update->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
  auto ret = controller_interface::return_type::OK;
  ASSERT_NO_THROW(ret = cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(controller_interface::return_type::ERROR, ret);
  EXPECT_NE(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, failing_update->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED, chainable->get_lifecycle_state().id());
  EXPECT_NE(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, writer->get_lifecycle_state().id());
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
}

class TestControllerManagerWithHandlingExceptions
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
};

TEST_F(TestControllerManagerWithHandlingExceptions, controller_lifecycle_on_exceptions)
{
  auto test_controller = std::make_shared<test_controller::TestController>();

  test_controller->throw_on_initialize = true;

  EXPECT_NO_THROW(cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME));
  EXPECT_EQ(0u, cm_->get_loaded_controllers().size());

  test_controller->throw_on_initialize = false;
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  // setup interface to claim from controllers
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);

  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  for (const auto & interface : ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_state_interface_configuration(state_itfs_cfg);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter)
    << "Update should not reach an unconfigured controller";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  // configure controller
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  std::vector<std::string> start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  {
    ControllerManagerRunner cm_runner(this);
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";

    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  test_controller->throw_on_update = true;
  EXPECT_NO_THROW(cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  test_controller->throw_on_update = false;
  {
    ControllerManagerRunner cm_runner(this);
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";

    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  {
    ControllerManagerRunner cm_runner(this);
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      stop_controllers, start_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";

    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());
}

TEST_F(TestControllerManagerWithHandlingExceptions, controller_configure_and_activate_on_exceptions)
{
  auto test_controller = std::make_shared<test_controller::TestController>();

  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());

  // setup interface to claim from controllers
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);

  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  for (const auto & interface : ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_state_interface_configuration(state_itfs_cfg);

  // configure exception with handle_exceptions=true: should not throw, returns ERROR
  test_controller->throw_on_configure = true;
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_NO_THROW(EXPECT_EQ(
      controller_interface::return_type::ERROR,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME)));
  }
  EXPECT_NE(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // configure successfully after resetting the throw flag
  test_controller->throw_on_configure = false;
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
  }
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  // activate exception with handle_exceptions=true: switch should not throw, returns ERROR
  test_controller->throw_on_activate = true;
  std::vector<std::string> start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  {
    ControllerManagerRunner cm_runner(this);
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
  }
  EXPECT_NE(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  // activate successfully after resetting the throw flag
  test_controller->throw_on_activate = false;
  // Reconfigure as we are in UNCONFIGURED state after failed activation
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
  }
  {
    ControllerManagerRunner cm_runner(this);
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());
}

class TestControllerManagerNotHandlingExceptions
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
public:
  TestControllerManagerNotHandlingExceptions()
  : ControllerManagerFixture<controller_manager::ControllerManager>(
      ros2_control_test_assets::minimal_robot_urdf, "",
      {rclcpp::Parameter("handle_exceptions", false)})
  {
  }
};

TEST_F(TestControllerManagerNotHandlingExceptions, controller_lifecycle_on_exceptions)
{
  auto test_controller = std::make_shared<test_controller::TestController>();

  test_controller->throw_on_initialize = true;

  EXPECT_THROW(
    cm_->add_controller(
      test_controller, test_controller::TEST_CONTROLLER_NAME,
      test_controller::TEST_CONTROLLER_CLASS_NAME),
    std::runtime_error);
  EXPECT_EQ(0u, cm_->get_loaded_controllers().size());

  test_controller->throw_on_initialize = false;
  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());
  EXPECT_EQ(2, test_controller.use_count());

  // setup interface to claim from controllers
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);

  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  for (const auto & interface : ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_state_interface_configuration(state_itfs_cfg);

  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));
  EXPECT_EQ(0u, test_controller->internal_counter)
    << "Update should not reach an unconfigured controller";

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  // configure controller
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());

  std::vector<std::string> start_controllers = {test_controller::TEST_CONTROLLER_NAME};
  std::vector<std::string> stop_controllers = {};
  {
    ControllerManagerRunner cm_runner(this);
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";

    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  test_controller->throw_on_update = true;
  EXPECT_THROW(cm_->update(time_, rclcpp::Duration::from_seconds(0.01)), std::runtime_error);

  test_controller->throw_on_update = false;
  EXPECT_EQ(
    controller_interface::return_type::OK,
    cm_->update(time_, rclcpp::Duration::from_seconds(0.01)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, test_controller->get_lifecycle_state().id());

  {
    ControllerManagerRunner cm_runner(this);
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      stop_controllers, start_controllers,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";

    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
  }

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());
}

TEST_F(TestControllerManagerNotHandlingExceptions, controller_configure_on_exceptions)
{
  auto test_controller = std::make_shared<test_controller::TestController>();

  cm_->add_controller(
    test_controller, test_controller::TEST_CONTROLLER_NAME,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(1u, cm_->get_loaded_controllers().size());

  // setup interface to claim from controllers
  controller_interface::InterfaceConfiguration cmd_itfs_cfg;
  cmd_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES)
  {
    cmd_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_command_interface_configuration(cmd_itfs_cfg);

  controller_interface::InterfaceConfiguration state_itfs_cfg;
  state_itfs_cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & interface : ros2_control_test_assets::TEST_ACTUATOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  for (const auto & interface : ros2_control_test_assets::TEST_SENSOR_HARDWARE_STATE_INTERFACES)
  {
    state_itfs_cfg.names.push_back(interface);
  }
  test_controller->set_state_interface_configuration(state_itfs_cfg);

  test_controller->throw_on_configure = true;
  {
    ControllerManagerRunner cm_runner(this);
    ASSERT_NO_THROW(cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
  }
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
    test_controller->get_lifecycle_state().id());

  // configure successfully after resetting the throw flag
  test_controller->throw_on_configure = false;
  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
  }
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    test_controller->get_lifecycle_state().id());
}

class TestControllerManagerPublishParameters
: public ControllerManagerFixture<controller_manager::ControllerManager>,
  public testing::WithParamInterface<std::tuple<bool, bool>>
{
public:
  TestControllerManagerPublishParameters()
  : ControllerManagerFixture<controller_manager::ControllerManager>(
      ros2_control_test_assets::minimal_robot_urdf, "",
      {rclcpp::Parameter("publish_introspection_data", std::get<0>(GetParam())),
       rclcpp::Parameter("publish_statistics", std::get<1>(GetParam()))})
  {
  }

  /// Number of times the real-time loop handed data over to the publisher of \p topic.
  static double get_publish_attempts(const std::string & registry_key, const std::string & topic)
  {
    const auto registry = pal_statistics::getRegistry(registry_key);
    if (!registry)
    {
      ADD_FAILURE() << "No registry with key " << registry_key;
      return -1.0;
    }
    // createMsg() changes the data the publisher thread works on
    registry->stopPublisherThread();
    const auto statistics = registry->createMsg().statistics;
    const std::string name = "topic_stats." + topic + ".publish_async_attempts";
    const auto it = std::find_if(
      statistics.begin(), statistics.end(),
      [&name](const auto & statistic) { return statistic.name == name; });
    if (it == statistics.end())
    {
      ADD_FAILURE() << "No statistic with name " << name;
      return -1.0;
    }
    return it->value;
  }
};

TEST_P(TestControllerManagerPublishParameters, data_is_only_published_if_enabled)
{
  const auto [publish_introspection_data, publish_statistics] = GetParam();
  constexpr int cycles = 3;
  for (int i = 0; i < cycles; ++i)
  {
    cm_->read(time_, PERIOD);
    cm_->update(time_, PERIOD);
    cm_->write(time_, PERIOD);
  }

  EXPECT_EQ(
    get_publish_attempts(
      hardware_interface::DEFAULT_REGISTRY_KEY, hardware_interface::DEFAULT_INTROSPECTION_TOPIC),
    publish_introspection_data ? cycles : 0);
  EXPECT_EQ(
    get_publish_attempts(
      hardware_interface::CM_STATISTICS_KEY, hardware_interface::CM_STATISTICS_TOPIC),
    publish_statistics ? cycles : 0);
}

INSTANTIATE_TEST_SUITE_P(
  publish_parameters, TestControllerManagerPublishParameters,
  testing::Combine(testing::Bool(), testing::Bool()));
