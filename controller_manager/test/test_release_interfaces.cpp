// Copyright 2021 Department of Engineering Cybernetics, NTNU.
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
#include <chrono>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "controller_manager_test_common.hpp"
#include "gmock/gmock.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "test_controller/test_controller.hpp"
#include "test_controller_failed_activate/test_controller_failed_activate.hpp"
#include "test_controller_with_interfaces/test_controller_with_interfaces.hpp"

using ::testing::_;
using ::testing::Return;

class TestReleaseInterfaces : public ControllerManagerFixture<controller_manager::ControllerManager>
{
};

TEST_F(TestReleaseInterfaces, switch_controllers_same_interface)
{
  std::string controller_type =
    test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME;

  // Load two controllers of different names
  std::string controller_name1 = "test_controller1";
  std::string controller_name2 = "test_controller2";
  ASSERT_NO_THROW(cm_->load_controller(controller_name1, controller_type));
  ASSERT_NO_THROW(cm_->load_controller(controller_name2, controller_type));
  ASSERT_EQ(2u, cm_->get_loaded_controllers().size());
  controller_manager::ControllerSpec abstract_test_controller1 = cm_->get_loaded_controllers()[0];
  controller_manager::ControllerSpec abstract_test_controller2 = cm_->get_loaded_controllers()[1];

  // Configure controllers
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name1));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name2));

  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    abstract_test_controller1.c->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    abstract_test_controller2.c->get_lifecycle_state().id());

  {  // Test starting the first controller
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #1");
    std::vector<std::string> start_controllers = {controller_name1};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test starting the second controller when the first is running
    // Fails as they have the same command interface
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #2");
    std::vector<std::string> start_controllers = {controller_name2};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test stopping controller #1 and starting controller #2
    RCLCPP_INFO(cm_->get_logger(), "Stopping controller #1 and starting controller #2");
    std::vector<std::string> start_controllers = {controller_name2};
    std::vector<std::string> stop_controllers = {controller_name1};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test stopping controller #2 and starting controller #1
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #1 and stopping controller #2");
    std::vector<std::string> start_controllers = {controller_name1};
    std::vector<std::string> stop_controllers = {controller_name2};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test stopping both controllers when only controller #1 is running
    RCLCPP_INFO(
      cm_->get_logger(),
      "Stopping both controllers (will fail in STRICT mode as controller #2 is not running)");
    std::vector<std::string> start_controllers = {};
    std::vector<std::string> stop_controllers = {controller_name1, controller_name2};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    // The call to switch above will fail and the CM will not block
    // ASSERT_EQ(
    //   std::future_status::timeout,
    //   switch_future.wait_for(std::chrono::milliseconds(100))) <<
    //   "switch_controller should be blocking until next update cycle";
    // ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test stopping both controllers when only controller #1 is running
    RCLCPP_INFO(
      cm_->get_logger(),
      "Stopping both controllers (will fail in BEST EFFORT mode as controller #2 is not running)");
    std::vector<std::string> start_controllers = {};
    std::vector<std::string> stop_controllers = {controller_name1, controller_name2};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, BEST_EFFORT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test starting both controllers at the same time, with STRICT both should fail
    RCLCPP_INFO(
      cm_->get_logger(),
      "Starting both controllers at the same time (should notify about resource conflict)");
    std::vector<std::string> start_controllers = {controller_name1, controller_name2};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test starting both controllers at the same time, with BEST_EFFORT one should activate
    RCLCPP_INFO(
      cm_->get_logger(),
      "Starting both controllers at the same time (should notify about resource conflict)");
    std::vector<std::string> start_controllers = {controller_name1, controller_name2};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, BEST_EFFORT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::ready, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }
}

class TestReleaseExclusiveInterfaces
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
public:
  TestReleaseExclusiveInterfaces()
  : ControllerManagerFixture<controller_manager::ControllerManager>(
      std::string(ros2_control_test_assets::urdf_head) +
      std::string(ros2_control_test_assets::hardware_resources_with_exclusive_interface) +
      std::string(ros2_control_test_assets::urdf_tail))
  {
  }
};

TEST_F(TestReleaseExclusiveInterfaces, test_exclusive_interface_deactivation_on_update_error)
{
  const std::string controller_type = test_controller::TEST_CONTROLLER_CLASS_NAME;

  // Load two controllers of different names
  const std::string controller_name1 = "test_controller1";
  const std::string controller_name2 = "test_controller2";

  auto test_controller1 = std::make_shared<test_controller::TestController>();
  controller_interface::InterfaceConfiguration cmd_cfg = {
    controller_interface::interface_configuration_type::INDIVIDUAL, {"joint1/position"}};
  controller_interface::InterfaceConfiguration state_cfg = {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    {"joint1/position", "joint1/velocity"}};
  test_controller1->set_command_interface_configuration(cmd_cfg);
  test_controller1->set_state_interface_configuration(state_cfg);
  cm_->add_controller(test_controller1, controller_name1, controller_type);

  auto test_controller2 = std::make_shared<test_controller::TestController>();
  cmd_cfg = {controller_interface::interface_configuration_type::INDIVIDUAL, {"joint2/velocity"}};
  state_cfg = {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    {"joint2/position", "joint2/velocity"}};
  test_controller2->set_command_interface_configuration(cmd_cfg);
  test_controller2->set_state_interface_configuration(state_cfg);
  cm_->add_controller(test_controller2, controller_name2, controller_type);
  ASSERT_EQ(2u, cm_->get_loaded_controllers().size());
  controller_manager::ControllerSpec abstract_test_controller1 = cm_->get_loaded_controllers()[0];
  controller_manager::ControllerSpec abstract_test_controller2 = cm_->get_loaded_controllers()[1];

  // Configure controllers
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name1));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name2));

  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    abstract_test_controller1.c->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    abstract_test_controller2.c->get_lifecycle_state().id());

  {  // Test starting the first and second controller
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #1 and #2");
    std::vector<std::string> start_controllers = {controller_name1, controller_name2};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  // As the external command is Nan, the controller update cycle should return an error and
  // deactivate the controllers
  {
    test_controller1->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
    test_controller2->set_external_commands_for_testing({std::numeric_limits<double>::quiet_NaN()});
    ControllerManagerRunner cm_runner(this);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test starting both controllers but only the second one will pass as the first one has the
     // same external command
    test_controller2->set_external_commands_for_testing({0.0});
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #1 and #2 again");
    std::vector<std::string> start_controllers = {controller_name1, controller_name2};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id())
      << "Controller 1 current state is "
      << abstract_test_controller1.c->get_lifecycle_state().label();
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {  // Test starting controller 1 and it should work as external command is valid now
    test_controller1->set_external_commands_for_testing({0.0});
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #1");
    std::vector<std::string> start_controllers = {controller_name1};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }
}

TEST_F(TestReleaseExclusiveInterfaces, test_exclusive_interface_switching_failure)
{
  std::string controller_type =
    test_controller_failed_activate::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME;

  // Load two controllers of different names
  std::string controller_name1 = "test_controller1";
  std::string controller_name2 = "test_controller2";
  ASSERT_NO_THROW(cm_->load_controller(controller_name1, controller_type));
  ASSERT_NO_THROW(cm_->load_controller(
    controller_name2, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  ASSERT_EQ(2u, cm_->get_loaded_controllers().size());
  controller_manager::ControllerSpec abstract_test_controller1 = cm_->get_loaded_controllers()[0];
  controller_manager::ControllerSpec abstract_test_controller2 = cm_->get_loaded_controllers()[1];

  // Configure controllers
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name1));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name2));

  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    abstract_test_controller1.c->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    abstract_test_controller2.c->get_lifecycle_state().id());

  {
    // Test starting the first controller
    // test_controller1 activation always fails
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #1");
    std::vector<std::string> start_controllers = {controller_name1};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }

  {
    // Test starting the second controller, interfaces should have been released
    // test_controller2 always successfully activates
    RCLCPP_INFO(cm_->get_logger(), "Starting controller #2");
    std::vector<std::string> start_controllers = {controller_name2};
    std::vector<std::string> stop_controllers = {};
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      start_controllers, stop_controllers, STRICT, true, rclcpp::Duration(0, 0));
    ASSERT_EQ(std::future_status::timeout, switch_future.wait_for(std::chrono::milliseconds(100)))
      << "switch_controller should be blocking until next update cycle";
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(controller_interface::return_type::OK, switch_future.get());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
      abstract_test_controller1.c->get_lifecycle_state().id());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
      abstract_test_controller2.c->get_lifecycle_state().id());
  }
}

TEST_F(TestReleaseInterfaces, shutdown_controllers_waits_for_in_flight_update)
{
  const std::string controller_name = "test_controller1";
  ASSERT_NO_THROW(cm_->load_controller(
    controller_name, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  auto controller = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name));

  {
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      std::vector<std::string>{controller_name}, std::vector<std::string>{}, STRICT, true,
      rclcpp::Duration(0, 0));
    ControllerManagerRunner cm_runner(this);
    ASSERT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, controller.c->get_lifecycle_state().id());

  // An update() that takes longer than any reasonable shutdown wait
  auto * test_controller =
    static_cast<test_controller_with_interfaces::TestControllerWithInterfaces *>(
      controller.c.get());
  test_controller->update_duration_ms = 400;

  // Single RT thread, like the real control loop
  std::atomic<bool> run_loop{true};
  std::thread rt_thread(
    [&]()
    {
      while (run_loop)
      {
        cm_->read(time_, PERIOD);
        cm_->update(time_, PERIOD);
        cm_->write(time_, PERIOD);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    });

  const auto update_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!test_controller->in_update)
  {
    if (std::chrono::steady_clock::now() > update_deadline)
    {
      run_loop = false;
      rt_thread.join();
      FAIL() << "update() did not start within 5 s";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  // Shutdown must not deactivate/release the controller while update() is still running
  EXPECT_TRUE(cm_->shutdown_controllers());
  EXPECT_FALSE(test_controller->deactivated_during_update);

  run_loop = false;
  rt_thread.join();
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, controller.c->get_lifecycle_state().id());
}

TEST_F(TestReleaseInterfaces, shutdown_controllers_when_rt_loop_stopped)
{
  const std::string controller_name = "test_controller1";
  ASSERT_NO_THROW(cm_->load_controller(
    controller_name, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  auto controller = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name));

  {
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      std::vector<std::string>{controller_name}, std::vector<std::string>{}, STRICT, true,
      rclcpp::Duration(0, 0));
    ControllerManagerRunner cm_runner(this);
    ASSERT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, controller.c->get_lifecycle_state().id());

  // RT loop is NOT running (e.g., stopped or never started)
  // Shutdown must succeed immediately without hanging
#if ROS2_CONTROL_STRICT_TIMING_TESTS
  const auto start = std::chrono::steady_clock::now();
#endif
  EXPECT_TRUE(cm_->shutdown_controllers());
#if ROS2_CONTROL_STRICT_TIMING_TESTS
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_LT(elapsed, std::chrono::milliseconds(500));
#endif

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, controller.c->get_lifecycle_state().id());
}

TEST_F(TestReleaseInterfaces, shutdown_controllers_waits_for_async_update)
{
  const std::string controller_name = "test_controller1";
  ASSERT_NO_THROW(cm_->load_controller(
    controller_name, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  auto controller = cm_->get_loaded_controllers()[0];
  controller.c->get_node()->set_parameter({"is_async", true});
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name));
  ASSERT_TRUE(controller.c->is_async());

  {
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      std::vector<std::string>{controller_name}, std::vector<std::string>{}, STRICT, true,
      rclcpp::Duration(0, 0));
    ControllerManagerRunner cm_runner(this);
    ASSERT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, controller.c->get_lifecycle_state().id());

  auto * test_controller =
    static_cast<test_controller_with_interfaces::TestControllerWithInterfaces *>(
      controller.c.get());
  test_controller->update_duration_ms = 400;

  // Trigger an async update; ControllerManager::update() returns immediately while the
  // controller's async callback thread continues running update().
  ASSERT_EQ(controller_interface::return_type::OK, cm_->update(time_, PERIOD));

  const auto async_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!test_controller->in_update)
  {
    if (std::chrono::steady_clock::now() > async_deadline)
    {
      FAIL() << "async update() did not start within 5 s";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  EXPECT_TRUE(cm_->shutdown_controllers());
  EXPECT_FALSE(test_controller->deactivated_during_update);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, controller.c->get_lifecycle_state().id());
}

TEST_F(TestReleaseInterfaces, shutdown_controllers_during_pending_switch_no_deadlock)
{
  const std::string controller_name = "test_controller1";
  ASSERT_NO_THROW(cm_->load_controller(
    controller_name, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  auto controller = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name));

  // Start a switch with a long timeout while no RT loop runs; switch_controller holds
  // controllers_lock_ and waits for an RT cycle. Shutdown must still wake it cleanly.
  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    std::vector<std::string>{controller_name}, std::vector<std::string>{}, STRICT, true,
    rclcpp::Duration::from_seconds(5.0));

  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  EXPECT_TRUE(cm_->shutdown_controllers());
  EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, controller.c->get_lifecycle_state().id());
}

TEST_F(TestReleaseInterfaces, shutdown_controllers_during_pending_non_asap_switch_no_deadlock)
{
  const std::string controller_name = "test_controller1";
  ASSERT_NO_THROW(cm_->load_controller(
    controller_name, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  auto controller = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller_name));

  auto switch_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    std::vector<std::string>{controller_name}, std::vector<std::string>{}, STRICT, false,
    rclcpp::Duration::from_seconds(5.0));

  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  EXPECT_TRUE(cm_->shutdown_controllers());
  EXPECT_EQ(controller_interface::return_type::ERROR, switch_future.get());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, controller.c->get_lifecycle_state().id());
}

TEST_F(TestReleaseInterfaces, shutdown_controllers_during_list_handoff_no_deadlock)
{
  ASSERT_NO_THROW(cm_->load_controller(
    "test_controller1",
    test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  // Run one update cycle so used_by_realtime_controllers_index_ points to the active list.
  ASSERT_EQ(controller_interface::return_type::OK, cm_->update(time_, PERIOD));

  // Stop updating and start loading a second controller; add_controller_impl() holds
  // controllers_lock_ and blocks inside switch_updated_list() -> wait_until_rt_not_using().
  auto load_future = std::async(
    std::launch::async,
    [&]()
    {
      return cm_->load_controller(
        "test_controller2",
        test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME);
    });

  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  EXPECT_TRUE(cm_->shutdown_controllers());
  EXPECT_NO_THROW(load_future.get());
  for (const auto & ctrl : cm_->get_loaded_controllers())
  {
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, ctrl.c->get_lifecycle_state().id());
  }
}

TEST_F(TestReleaseInterfaces, switch_controller_rejected_during_shutdown_with_retained_requests)
{
  const std::string controller1 = "test_controller1";
  const std::string controller2 = "test_controller2";
  ASSERT_NO_THROW(cm_->load_controller(
    controller1, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));
  ASSERT_NO_THROW(cm_->load_controller(
    controller2, test_controller_with_interfaces::TEST_CONTROLLER_WITH_INTERFACES_CLASS_NAME));

  auto loaded = cm_->get_loaded_controllers();
  auto it1 = std::find_if(
    loaded.begin(), loaded.end(), [&](const auto & spec) { return spec.info.name == controller1; });
  ASSERT_NE(it1, loaded.end());
  auto controller1_spec = *it1;

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller1));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(controller2));

  {
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
      std::vector<std::string>{controller1}, std::vector<std::string>{}, STRICT, true,
      rclcpp::Duration(0, 0));
    ControllerManagerRunner cm_runner(this);
    ASSERT_EQ(controller_interface::return_type::OK, switch_future.get());
  }
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    controller1_spec.c->get_lifecycle_state().id());

  auto * test_controller =
    static_cast<test_controller_with_interfaces::TestControllerWithInterfaces *>(
      controller1_spec.c.get());
  test_controller->update_duration_ms = 500;

  // Run one slow RT update() cycle so shutdown_controllers() must wait on rt_cycles_in_progress_
  // before clear_requests() can run.
  std::thread rt_thread([&]() { cm_->update(time_, PERIOD); });

  const auto update_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!test_controller->in_update)
  {
    if (std::chrono::steady_clock::now() > update_deadline)
    {
      rt_thread.join();
      FAIL() << "update() did not start within 5 s";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  auto pending_switch = std::async(
    std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_,
    std::vector<std::string>{controller2}, std::vector<std::string>{}, STRICT, true,
    rclcpp::Duration::from_seconds(5.0));

  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  auto shutdown_future = std::async(
    std::launch::async, &controller_manager::ControllerManager::shutdown_controllers, cm_);

  // pending_switch aborts with retained request vectors while update() is still active.
  ASSERT_EQ(controller_interface::return_type::ERROR, pending_switch.get());

  // Retrying switch_controller while shutting down must return ERROR instead of throwing.
  controller_interface::return_type retry_result = controller_interface::return_type::OK;
  EXPECT_NO_THROW(
    retry_result = cm_->switch_controller(
      std::vector<std::string>{controller2}, std::vector<std::string>{}, STRICT, true,
      rclcpp::Duration::from_seconds(1.0)));
  EXPECT_EQ(controller_interface::return_type::ERROR, retry_result);

  EXPECT_TRUE(shutdown_future.get());
  rt_thread.join();
  for (const auto & ctrl : cm_->get_loaded_controllers())
  {
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED, ctrl.c->get_lifecycle_state().id());
  }
}
