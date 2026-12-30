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
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "gmock/gmock.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"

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

namespace
{
void init_controller(TestableControllerInterface & controller)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.robot_description = "";
  params.update_rate = 100;
  params.node_namespace = "";
  params.node_options = controller.define_custom_node_options();
  ASSERT_EQ(controller.init(params), controller_interface::return_type::OK);
}
}  // namespace

TEST(TestableControllerInterface, remap_parameters_are_parsed_on_configure)
{
  rclcpp::init(0, nullptr);
  TestableControllerInterface controller;
  init_controller(controller);
  EXPECT_TRUE(controller.get_command_interfaces_remap().empty());
  EXPECT_TRUE(controller.get_state_interfaces_remap().empty());

  controller.get_node()->set_parameter(
    rclcpp::Parameter(
      "remap.command_interfaces", std::vector<std::string>{"joint1/effort:=joint1/torque"}));
  controller.get_node()->set_parameter(
    rclcpp::Parameter(
      "remap.state_interfaces",
      std::vector<std::string>{"joint1/effort:=joint1/torque", "joint2/effort:=joint2/current"}));

  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    controller.get_command_interfaces_remap(),
    (std::unordered_map<std::string, std::string>{{"joint1/effort", "joint1/torque"}}));
  EXPECT_EQ(
    controller.get_state_interfaces_remap(),
    (std::unordered_map<std::string, std::string>{
      {"joint1/effort", "joint1/torque"}, {"joint2/effort", "joint2/current"}}));

  controller.get_node()->shutdown();
  rclcpp::shutdown();
}

TEST(TestableControllerInterface, remap_parameters_are_documented)
{
  rclcpp::init(0, nullptr);
  TestableControllerInterface controller;
  init_controller(controller);

  for (const auto & name : {"remap.command_interfaces", "remap.state_interfaces"})
  {
    const auto descriptor = controller.get_node()->describe_parameter(name);
    EXPECT_EQ(descriptor.type, rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY) << name;
    EXPECT_FALSE(descriptor.description.empty()) << name;
  }

  controller.get_node()->shutdown();
  rclcpp::shutdown();
}

class RemapParamErrorTest : public ::testing::TestWithParam<std::vector<std::string>>
{
};

TEST_P(RemapParamErrorTest, invalid_remap_fails_configure)
{
  rclcpp::init(0, nullptr);
  TestableControllerInterface controller;
  init_controller(controller);
  controller.get_node()->set_parameter(rclcpp::Parameter("remap.command_interfaces", GetParam()));
  EXPECT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  controller.get_node()->shutdown();
  rclcpp::shutdown();
}

INSTANTIATE_TEST_SUITE_P(
  InvalidRemaps, RemapParamErrorTest,
  ::testing::Values(
    std::vector<std::string>{"joint1/effort"}, std::vector<std::string>{":=joint1/torque"},
    std::vector<std::string>{"joint1/effort:="},
    std::vector<std::string>{"joint1/effort:=joint1/torque", "joint1/effort:=joint1/current"},
    std::vector<std::string>{"joint1/effort:=joint1_torque"},
    std::vector<std::string>{"joint1/effort:=/torque"},
    std::vector<std::string>{"joint1/effort:=joint1/"},
    std::vector<std::string>{"joint1/effort:=/"}));

class UpdatePeriodSourceTest : public ::testing::Test
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = TEST_CONTROLLER_NAME;
    params.update_rate = 1000;
    params.controller_manager_update_rate = 1000;
    params.node_options = controller_.define_custom_node_options();
    ASSERT_EQ(controller_.init(params), controller_interface::return_type::OK);
  }

  void TearDown() override
  {
    controller_.get_node()->shutdown();
    rclcpp::shutdown();
  }

  void configure(const std::vector<rclcpp::Parameter> & parameters)
  {
    for (const auto & parameter : parameters)
    {
      ASSERT_TRUE(controller_.get_node()->set_parameter(parameter).successful);
    }
    ASSERT_EQ(controller_.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }

  RecordingControllerInterface controller_;
  const rclcpp::Time time_{12, 345, RCL_ROS_TIME};
  const rclcpp::Duration measured_period_ = rclcpp::Duration::from_seconds(0.0123);
};

TEST_F(UpdatePeriodSourceTest, measured_period_is_passed_by_default)
{
  configure({});
  const auto status = controller_.trigger_update(time_, measured_period_);
  EXPECT_EQ(controller_.last_time_, time_);
  EXPECT_EQ(controller_.last_period_, measured_period_);
  EXPECT_EQ(status.period.value(), measured_period_);
}

TEST_F(UpdatePeriodSourceTest, nominal_period_uses_the_achievable_rate)
{
  // 400 Hz is not achievable at 1000 Hz, it is rounded to 333 Hz
  configure(
    {rclcpp::Parameter("update_rate", 400), rclcpp::Parameter("update_period_source", "nominal")});
  ASSERT_NE(controller_.get_update_rate(), 400u);
  const auto status = controller_.trigger_update(time_, measured_period_);
  EXPECT_EQ(controller_.last_time_, time_);
  EXPECT_EQ(
    controller_.last_period_, rclcpp::Duration::from_seconds(1.0 / controller_.get_update_rate()));
  EXPECT_EQ(status.period.value(), measured_period_)
    << "The periodicity statistics need the measured period";
}

TEST_F(UpdatePeriodSourceTest, nominal_period_is_passed_to_async_controllers)
{
  configure(
    {rclcpp::Parameter("is_async", true), rclcpp::Parameter("update_period_source", "nominal")});
  ASSERT_TRUE(controller_.trigger_update(time_, measured_period_).successful);
  controller_.wait_for_trigger_update_to_finish();
  EXPECT_EQ(controller_.last_period_, rclcpp::Duration::from_seconds(0.001));
}

TEST_F(UpdatePeriodSourceTest, invalid_sources_are_rejected_at_runtime)
{
  for (const auto & name : {"update_time_source", "update_period_source"})
  {
    ASSERT_TRUE(controller_.get_node()->has_parameter(name)) << name;
    EXPECT_FALSE(
      controller_.get_node()->set_parameter(rclcpp::Parameter(name, "invalid")).successful)
      << name;
  }
}

class InvalidUpdateSourceTest : public ::testing::TestWithParam<std::string>
{
};

TEST_P(InvalidUpdateSourceTest, invalid_override_fails_init)
{
  rclcpp::init(0, nullptr);
  TestableControllerInterface controller;
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = TEST_CONTROLLER_NAME;
  params.update_rate = 100;
  params.controller_manager_update_rate = 100;
  params.node_options = controller.define_custom_node_options().parameter_overrides(
    {rclcpp::Parameter(GetParam(), "invalid")});
  EXPECT_EQ(controller.init(params), controller_interface::return_type::ERROR);
  rclcpp::shutdown();
}

INSTANTIATE_TEST_SUITE_P(
  InvalidUpdateSources, InvalidUpdateSourceTest,
  ::testing::Values("update_time_source", "update_period_source"));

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
