// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt)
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

#include "test_controller_interface.hpp"

#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "gmock/gmock.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rcutils/logging.h"

template <class T, size_t N>
constexpr size_t arrlen(T (&)[N])
{
  return N;
}

TEST(TestableControllerInterface, init)
{
  char const * const argv[] = {""};
  int argc = arrlen(argv);
  rclcpp::init(argc, argv);

  TestableControllerInterface controller;
  const TestableControllerInterface & const_controller = controller;

  // try to get node when not initialized
  ASSERT_THROW(controller.get_node(), std::runtime_error);
  ASSERT_THROW(const_controller.get_node(), std::runtime_error);
  ASSERT_THROW(controller.get_lifecycle_state(), std::runtime_error);

  // initialize, create node
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.robot_description = "";
  params.update_rate = 10;
  params.node_namespace = "";
  params.node_options = controller.define_custom_node_options();
  ASSERT_EQ(controller.init(params), controller_interface::return_type::OK);
  ASSERT_NO_THROW(controller.get_node());
  ASSERT_NO_THROW(const_controller.get_node());
  ASSERT_NO_THROW(controller.get_lifecycle_state());

  // update_rate is set to controller_manager's rate
  ASSERT_EQ(controller.get_update_rate(), 10u);
  // and so is the parameter reported to `ros2 param get`
  ASSERT_EQ(controller.get_node()->get_parameter("update_rate").as_int(), 10);
  // the removed top-level thread_priority is replaced by async_parameters.thread_priority
  EXPECT_FALSE(controller.get_node()->has_parameter("thread_priority"));
  // type is declared read-only, for documentation and validation of controller configs only
  ASSERT_TRUE(controller.get_node()->has_parameter("type"));
  EXPECT_EQ(controller.get_node()->get_parameter("type").as_string(), "");
  EXPECT_TRUE(controller.get_node()->describe_parameter("type").read_only);

  // Even after configure is 10
  controller.configure();
  ASSERT_EQ(controller.get_update_rate(), 10u);

  controller.get_node()->shutdown();
  rclcpp::shutdown();
}

TEST(TestableControllerInterface, setting_negative_update_rate_in_configure)
{
  // mocks the declaration of overrides parameters in a yaml file
  rclcpp::init(0, nullptr);

  TestableControllerInterface controller;
  // initialize, create node
  auto node_options = controller.define_custom_node_options();
  std::vector<std::string> node_options_arguments = node_options.arguments();
  node_options_arguments.push_back("--ros-args");
  node_options_arguments.push_back("-p");
  node_options_arguments.push_back("update_rate:=-100");
  node_options = node_options.arguments(node_options_arguments);
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.robot_description = "";
  params.update_rate = 1000;
  params.node_namespace = "";
  params.node_options = node_options;
  ASSERT_EQ(controller.init(params), controller_interface::return_type::OK);

  // update_rate is set to controller_manager's rate
  ASSERT_EQ(controller.get_update_rate(), 1000u);

  // The configure should fail and the update rate should stay the same
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(controller.get_update_rate(), 1000u);

  controller.get_node()->shutdown();
  rclcpp::shutdown();
}

TEST(TestableControllerInterface, setting_update_rate_in_configure)
{
  // mocks the declaration of overrides parameters in a yaml file
  rclcpp::init(0, nullptr);

  TestableControllerInterface controller;
  // initialize, create node
  auto node_options = controller.define_custom_node_options();
  std::vector<std::string> node_options_arguments = node_options.arguments();
  node_options_arguments.push_back("--ros-args");
  node_options_arguments.push_back("-p");
  node_options_arguments.push_back("update_rate:=2812");
  // as written in the controller's section of the params file
  node_options_arguments.push_back("-p");
  node_options_arguments.push_back("type:=test_pkg/TestController");
  node_options = node_options.arguments(node_options_arguments);
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.robot_description = "";
  params.update_rate = 5000;  // set a different update rate than the one in the node options
  params.controller_manager_update_rate = 5000;
  params.node_namespace = "";
  params.node_options = node_options;
  joint_limits::JointLimits joint_limits;
  joint_limits.has_velocity_limits = true;
  joint_limits.max_velocity = 1.0;
  params.hard_joint_limits["joint1"] = joint_limits;
  joint_limits::SoftJointLimits soft_joint_limits;
  soft_joint_limits.min_position = -1.0;
  soft_joint_limits.max_position = 1.0;
  params.soft_joint_limits["joint1"] = soft_joint_limits;
  ASSERT_EQ(controller.init(params), controller_interface::return_type::OK);
  EXPECT_EQ(controller.get_node()->get_parameter("type").as_string(), "test_pkg/TestController");

  // initialize executor to be able to get parameter update
  auto executor =
    std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);

  executor->add_node(controller.get_node()->get_node_base_interface());
  auto update_executor_spin_future =
    std::async(std::launch::async, [&]() -> void { executor->spin(); });
  // This sleep is needed to prevent a too fast test from ending before the
  // executor has began to spin, which causes it to hang
  using namespace std::chrono_literals;
  std::this_thread::sleep_for(50ms);

  // update_rate is set to controller_manager's rate
  ASSERT_EQ(controller.get_update_rate(), 5000u);
  const auto hard_limits = controller.get_hard_joint_limits();
  const auto soft_limits = controller.get_soft_joint_limits();
  ASSERT_THAT(hard_limits, testing::SizeIs(1));
  ASSERT_TRUE(hard_limits.find("joint1") != hard_limits.end());
  ASSERT_THAT(hard_limits.at("joint1").max_velocity, joint_limits.max_velocity);
  ASSERT_TRUE(hard_limits.at("joint1").has_velocity_limits);
  ASSERT_FALSE(hard_limits.at("joint1").has_position_limits);
  ASSERT_FALSE(hard_limits.at("joint1").has_acceleration_limits);
  ASSERT_FALSE(hard_limits.at("joint1").has_deceleration_limits);
  ASSERT_FALSE(hard_limits.at("joint1").has_jerk_limits);
  ASSERT_FALSE(hard_limits.at("joint1").has_effort_limits);
  ASSERT_THAT(soft_limits, testing::SizeIs(1));
  ASSERT_TRUE(soft_limits.find("joint1") != soft_limits.end());
  ASSERT_THAT(soft_limits.at("joint1").min_position, soft_joint_limits.min_position);
  ASSERT_THAT(soft_limits.at("joint1").max_position, soft_joint_limits.max_position);

  // Even after configure is 0
  controller.configure();
  ASSERT_EQ(controller.get_update_rate(), 2500u) << "Needs to be achievable rate based on cm rate";

  // Test updating of update_rate parameter
  auto res = controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 623));
  EXPECT_EQ(res.successful, true);
  // Keep the same update rate until transition from 'UNCONFIGURED' TO 'INACTIVE' does not happen
  controller.configure();  // No transition so the update rate should stay intact
  ASSERT_NE(controller.get_update_rate(), 623u);
  ASSERT_EQ(controller.get_update_rate(), 2500u);

  controller.get_node()->activate();
  controller.configure();  // No transition so the update rate should stay intact
  ASSERT_NE(controller.get_update_rate(), 623u);
  ASSERT_EQ(controller.get_update_rate(), 2500u);

  controller.update(controller.get_node()->now(), rclcpp::Duration::from_seconds(0.1));
  controller.configure();  // No transition so the update rate should stay intact
  ASSERT_NE(controller.get_update_rate(), 623u);
  ASSERT_EQ(controller.get_update_rate(), 2500u);

  controller.get_node()->deactivate();
  controller.configure();  // No transition so the update rate should stay intact
  ASSERT_NE(controller.get_update_rate(), 623u);
  ASSERT_EQ(controller.get_update_rate(), 2500u);

  controller.get_node()->cleanup();
  ASSERT_EQ(controller.get_update_rate(), 2500u);
  // It is first changed after controller is configured again.
  controller.configure();
  ASSERT_EQ(controller.get_update_rate(), 625u)
    << "It needs to be 625 as it is closest achievable rate wrt to the CM rate";

  // Should stay same after multiple cleanups as it is set during initialization
  const auto hard_limits_final = controller.get_hard_joint_limits();
  const auto soft_limits_final = controller.get_soft_joint_limits();
  ASSERT_THAT(hard_limits_final, testing::SizeIs(1));
  ASSERT_TRUE(hard_limits_final.find("joint1") != hard_limits_final.end());
  ASSERT_THAT(hard_limits_final.at("joint1").max_velocity, joint_limits.max_velocity);
  ASSERT_TRUE(hard_limits_final.at("joint1").has_velocity_limits);
  ASSERT_FALSE(hard_limits_final.at("joint1").has_position_limits);
  ASSERT_FALSE(hard_limits_final.at("joint1").has_acceleration_limits);
  ASSERT_FALSE(hard_limits_final.at("joint1").has_deceleration_limits);
  ASSERT_FALSE(hard_limits_final.at("joint1").has_jerk_limits);
  ASSERT_FALSE(hard_limits_final.at("joint1").has_effort_limits);
  ASSERT_THAT(soft_limits_final, testing::SizeIs(1));
  ASSERT_TRUE(soft_limits_final.find("joint1") != soft_limits_final.end());
  ASSERT_THAT(soft_limits_final.at("joint1").min_position, soft_joint_limits.min_position);
  ASSERT_THAT(soft_limits_final.at("joint1").max_position, soft_joint_limits.max_position);

  executor->cancel();
  controller.get_node()->shutdown();
  rclcpp::shutdown();
}

namespace
{
class ScopedLogCapture
{
public:
  ScopedLogCapture() : previous_handler_(rcutils_logging_get_output_handler())
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_instance_ = this;
    rcutils_logging_set_output_handler(&ScopedLogCapture::handle_log);
  }

  ~ScopedLogCapture()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    rcutils_logging_set_output_handler(previous_handler_);
    if (active_instance_ == this)
    {
      active_instance_ = nullptr;
    }
  }

  std::vector<std::string> take_messages()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::string> out;
    out.swap(messages_);
    return out;
  }

private:
  static void handle_log(
    const rcutils_log_location_t * location, int severity, const char * name,
    rcutils_time_point_value_t timestamp, const char * format, va_list * args)
  {
    std::string formatted;
    if (format != nullptr && args != nullptr)
    {
      va_list args_copy;
      va_copy(args_copy, *args);
      const int size = std::vsnprintf(nullptr, 0, format, args_copy);
      va_end(args_copy);
      if (size > 0)
      {
        formatted.resize(static_cast<size_t>(size));
        va_list args_copy2;
        va_copy(args_copy2, *args);
        std::vsnprintf(formatted.data(), formatted.size() + 1, format, args_copy2);
        va_end(args_copy2);
      }
    }

    rcutils_logging_output_handler_t prev = nullptr;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (active_instance_ != nullptr)
      {
        active_instance_->messages_.push_back(formatted);
        prev = active_instance_->previous_handler_;
      }
    }
    if (prev != nullptr)
    {
      prev(location, severity, name, timestamp, format, args);
    }
  }

  static std::mutex mutex_;
  static ScopedLogCapture * active_instance_;
  rcutils_logging_output_handler_t previous_handler_;
  std::vector<std::string> messages_;
};

std::mutex ScopedLogCapture::mutex_;
ScopedLogCapture * ScopedLogCapture::active_instance_ = nullptr;
}  // namespace

TEST(TestableControllerInterface, raising_update_rate_after_cleanup_and_configure)
{
  rclcpp::init(0, nullptr);

  TestableControllerInterface controller;
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.robot_description = "";
  // Initialize only controller_manager_update_rate (leaving legacy params.update_rate at 0)
  params.controller_manager_update_rate = 100;
  params.node_namespace = "";
  params.node_options = controller.define_custom_node_options();
  ASSERT_EQ(controller.init(params), controller_interface::return_type::OK);

  // Effective rate defaults to controller manager rate even when legacy params.update_rate is 0
  ASSERT_EQ(controller.get_update_rate(), 100u);

  ScopedLogCapture log_capture;

  // Lower to 25 Hz
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 25)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 25u);
  (void)log_capture.take_messages();

  // Cleanup and raise to 50 Hz (still below CM rate 100 Hz)
  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(controller.get_update_rate(), 25u);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 50)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 50u);
  for (const auto & msg : log_capture.take_messages())
  {
    EXPECT_EQ(msg.find("cannot be higher than"), std::string::npos)
      << "Unexpected warning: " << msg;
  }

  // Cleanup and raise back to CM rate (100 Hz)
  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 100)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 100u);
  for (const auto & msg : log_capture.take_messages())
  {
    EXPECT_EQ(msg.find("cannot be higher than"), std::string::npos)
      << "Unexpected warning: " << msg;
  }

  // Lower to 50 Hz, cleanup, then request 200 Hz (> CM rate 100 Hz): must cap to 100 Hz and warn
  // with CM rate '100 Hz' (not previous effective rate '50 Hz')
  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 50)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 50u);
  (void)log_capture.take_messages();

  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 200)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 100u);
  {
    bool saw_expected_warning = false;
    for (const auto & msg : log_capture.take_messages())
    {
      if (msg.find("cannot be higher than") != std::string::npos)
      {
        EXPECT_NE(msg.find("controller manager : '100 Hz'"), std::string::npos) << msg;
        EXPECT_EQ(msg.find("controller manager : '50 Hz'"), std::string::npos) << msg;
        saw_expected_warning = true;
      }
    }
    EXPECT_TRUE(saw_expected_warning);
  }

  // Request value larger than UINT_MAX after lowering: must cap safely to CM rate (100 Hz)
  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 50)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 50u);
  (void)log_capture.take_messages();

  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()
      ->set_parameter(rclcpp::Parameter("update_rate", int64_t{5000000000LL}))
      .successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 100u);
  (void)log_capture.take_messages();

  // Lower to 50 Hz, cleanup, then set 0: keeps current effective rate 50 Hz (#3884 contract)
  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 50)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 50u);

  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", 0)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_update_rate(), 50u);

  // Negative update_rate after cleanup fails configure and preserves current effective rate (50 Hz)
  ASSERT_EQ(
    controller.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(
    controller.get_node()->set_parameter(rclcpp::Parameter("update_rate", -10)).successful);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(controller.get_update_rate(), 50u);

  controller.get_node()->shutdown();
  rclcpp::shutdown();
}

TEST(TestableControllerInterfaceInitError, init_with_error)
{
  char const * const argv[] = {""};
  int argc = arrlen(argv);
  rclcpp::init(argc, argv);

  TestableControllerInterfaceInitError controller;

  // initialize, create node
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.robot_description = "";
  params.update_rate = 100;
  params.node_namespace = "";
  params.node_options = controller.define_custom_node_options();
  ASSERT_EQ(controller.init(params), controller_interface::return_type::ERROR);

  ASSERT_EQ(
    controller.get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  ASSERT_EQ(controller.get_lifecycle_id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  rclcpp::shutdown();
}

TEST(TestableControllerInterfaceInitFailure, init_with_failure)
{
  char const * const argv[] = {""};
  int argc = arrlen(argv);
  rclcpp::init(argc, argv);

  TestableControllerInterfaceInitFailure controller;

  // initialize, create node
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.robot_description = "";
  params.update_rate = 50;
  params.node_namespace = "";
  params.node_options = controller.define_custom_node_options();
  ASSERT_EQ(controller.init(params), controller_interface::return_type::ERROR);

  ASSERT_EQ(
    controller.get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  ASSERT_EQ(controller.get_lifecycle_id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  rclcpp::shutdown();
}

TEST(TestableControllerInterface, default_returns_for_chainable_controllers_methods)
{
  char const * const argv[] = {""};
  int argc = arrlen(argv);
  rclcpp::init(argc, argv);

  TestableControllerInterface controller;

  EXPECT_FALSE(controller.is_chainable());
  EXPECT_TRUE(controller.export_reference_interfaces().empty());
  EXPECT_FALSE(controller.set_chained_mode(true));
  EXPECT_FALSE(controller.is_in_chained_mode());
  EXPECT_FALSE(controller.set_chained_mode(false));
  EXPECT_FALSE(controller.is_in_chained_mode());

  rclcpp::shutdown();
}
