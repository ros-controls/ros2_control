// Copyright 2021 PAL Robotics S.L.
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

#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "controller_manager_test_common.hpp"
#include "gmock/gmock.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "test_chainable_controller/test_chainable_controller.hpp"
#include "test_controller/test_controller.hpp"

using ::testing::_;
using ::testing::Return;
const char coveragepy_script[] = "python3 -m coverage run --append --branch";

using namespace std::chrono_literals;
class TestLoadController : public ControllerManagerFixture<controller_manager::ControllerManager>
{
public:
  void SetUp() override
  {
    ControllerManagerFixture::SetUp();

    update_timer_ = cm_->create_wall_timer(
      std::chrono::milliseconds(10),
      [&]()
      {
        cm_->read(time_, PERIOD);
        cm_->update(time_, PERIOD);
        cm_->write(time_, PERIOD);
      });

    update_executor_ =
      std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);

    update_executor_->add_node(cm_);
    update_executor_spin_future_ =
      std::async(std::launch::async, [this]() -> void { update_executor_->spin(); });
    // This sleep is needed to prevent a too fast test from ending before the
    // executor has began to spin, which causes it to hang
    std::this_thread::sleep_for(50ms);
  }

  void TearDown() override { update_executor_->cancel(); }

protected:
  rclcpp::TimerBase::SharedPtr update_timer_;

  // Using a MultiThreadedExecutor so we can call update on a separate thread from service callbacks
  std::shared_ptr<rclcpp::Executor> update_executor_;
  std::future<void> update_executor_spin_future_;
};

int call_spawner(const std::string extra_args)
{
  std::string spawner_script =
    std::string(coveragepy_script) +
    " $(ros2 pkg prefix controller_manager)/lib/controller_manager/spawner ";
  return std::system((spawner_script + extra_args).c_str());
}

int call_unspawner(const std::string extra_args)
{
  std::string unspawner_script =
    std::string(coveragepy_script) +
    " $(ros2 pkg prefix controller_manager)/lib/controller_manager/unspawner ";
  return std::system((unspawner_script + extra_args).c_str());
}

void verify_ctrl_parameter(
  const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & ctrl_node, bool has_param_3)
{
  if (!ctrl_node->has_parameter("joint_names"))
  {
    ctrl_node->declare_parameter("joint_names", std::vector<std::string>({"random_joint"}));
  }
  ASSERT_THAT(
    ctrl_node->get_parameter("joint_names").as_string_array(),
    std::vector<std::string>({"joint1"}));

  if (!ctrl_node->has_parameter("param1"))
  {
    ctrl_node->declare_parameter("param1", -10.0);
  }
  ASSERT_THAT(ctrl_node->get_parameter("param1").as_double(), 1.0);

  if (!ctrl_node->has_parameter("param2"))
  {
    ctrl_node->declare_parameter("param2", -10.0);
  }
  ASSERT_THAT(ctrl_node->get_parameter("param2").as_double(), 2.0);

  if (!ctrl_node->has_parameter("param3"))
  {
    ctrl_node->declare_parameter("param3", -10.0);
  }
  ASSERT_THAT(ctrl_node->get_parameter("param3").as_double(), has_param_3 ? 3.0 : -10.0);
};

TEST_F(TestLoadController, spawner_with_no_arguments_errors)
{
  EXPECT_NE(call_spawner(""), 0) << "Missing mandatory arguments";
}

TEST_F(TestLoadController, spawner_without_manager_errors_with_given_timeout)
{
  EXPECT_NE(call_spawner("ctrl_1 --controller-manager-timeout 1.0"), 0)
    << "Wrong controller manager name";
}

TEST_F(TestLoadController, spawner_without_type_parameter_or_arg_errors)
{
  EXPECT_NE(call_spawner("ctrl_1 -c test_controller_manager"), 0) << "Missing .type parameter";
}

TEST_F(TestLoadController, spawner_empty_controller_ros_args_followed_by_remap)
{
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  ASSERT_EQ(
    call_spawner(
      "ctrl_1 -c test_controller_manager --controller-ros-args '' "
      "--controller-ros-args '-r /ctrl_1/set_bool:=/set_bool'"),
    0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  EXPECT_EQ(
    cm_->get_loaded_controllers()[0].c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  auto node = rclcpp::Node::make_shared("set_bool_client");
  auto set_bool_service = node->create_client<example_interfaces::srv::SetBool>("/set_bool");
  EXPECT_TRUE(set_bool_service->wait_for_service(std::chrono::seconds(2)));
}

TEST_F(TestLoadController, spawner_test_type_in_param)
{
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager"), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  {
    auto ctrl_1 = cm_->get_loaded_controllers()[0];
    ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
    ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(
      ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  // Try to spawn again, it should fail because already active
  EXPECT_NE(call_spawner("ctrl_1 -c test_controller_manager"), 0) << "Cannot configure from active";

  std::vector<std::string> start_controllers = {};
  std::vector<std::string> stop_controllers = {"ctrl_1"};
  cm_->switch_controller(
    start_controllers, stop_controllers,
    controller_manager_msgs::srv::SwitchController::Request::STRICT, true, rclcpp::Duration(0, 0));

  // We should be able to reconfigure and activate a configured controller
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager"), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  {
    auto ctrl_1 = cm_->get_loaded_controllers()[0];
    ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
    ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(
      ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  cm_->switch_controller(
    start_controllers, stop_controllers,
    controller_manager_msgs::srv::SwitchController::Request::STRICT, true, rclcpp::Duration(0, 0));
  cm_->unload_controller("ctrl_1");
  cm_->load_controller("ctrl_1");

  // We should be able to reconfigure and activate am unconfigured loaded controller
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  {
    auto ctrl_1 = cm_->get_loaded_controllers()[0];
    ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
    ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(
      ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  // Unload and reload
  EXPECT_EQ(call_unspawner("ctrl_1 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul) << "Controller should have been unloaded";
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul) << "Controller should have been loaded";
  {
    auto ctrl_1 = cm_->get_loaded_controllers()[0];
    ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
    ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(
      ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }
}

TEST_F(TestLoadController, multi_ctrls_test_type_in_param)
{
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_3.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(call_spawner("ctrl_1 ctrl_2 -c test_controller_manager"), 0);

  auto validate_loaded_controllers = [&]()
  {
    auto loaded_controllers = cm_->get_loaded_controllers();
    for (size_t i = 0; i < loaded_controllers.size(); i++)
    {
      auto ctrl = loaded_controllers[i];
      const std::string controller_name = "ctrl_" + std::to_string(i + 1);

      RCLCPP_ERROR(rclcpp::get_logger("test_controller_manager"), "%s", controller_name.c_str());
      auto it = std::find_if(
        loaded_controllers.begin(), loaded_controllers.end(),
        [&](const auto & controller) { return controller.info.name == controller_name; });
      ASSERT_TRUE(it != loaded_controllers.end());
      ASSERT_EQ(ctrl.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
      ASSERT_EQ(
        ctrl.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    }
  };

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);
  {
    validate_loaded_controllers();
  }

  // Try to spawn again multiple but one of them is already active, it should fail because already
  // active
  EXPECT_NE(call_spawner("ctrl_1 ctrl_3 -c test_controller_manager"), 0)
    << "Cannot configure from active";

  std::vector<std::string> start_controllers = {};
  std::vector<std::string> stop_controllers = {"ctrl_1"};
  cm_->switch_controller(
    start_controllers, stop_controllers,
    controller_manager_msgs::srv::SwitchController::Request::STRICT, true, rclcpp::Duration(0, 0));

  // We should be able to reconfigure and activate a configured controller
  EXPECT_EQ(call_spawner("ctrl_1 ctrl_3 -c test_controller_manager"), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul);
  {
    validate_loaded_controllers();
  }

  stop_controllers = {"ctrl_1", "ctrl_2"};
  cm_->switch_controller(
    start_controllers, stop_controllers,
    controller_manager_msgs::srv::SwitchController::Request::STRICT, true, rclcpp::Duration(0, 0));
  for (auto ctrl : stop_controllers)
  {
    cm_->unload_controller(ctrl);
    cm_->load_controller(ctrl);
  }

  // We should be able to reconfigure and activate am unconfigured loaded controller
  EXPECT_EQ(call_spawner("ctrl_1 ctrl_2 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul);
  {
    validate_loaded_controllers();
  }

  // Unload and reload
  EXPECT_EQ(call_unspawner("ctrl_1 ctrl_3 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul) << "Controller should have been unloaded";
  EXPECT_EQ(call_spawner("ctrl_1 ctrl_3 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul) << "Controller should have been loaded";
  {
    validate_loaded_controllers();
  }

  // Now unload everything and load them as a group in a single operation
  EXPECT_EQ(call_unspawner("ctrl_1 ctrl_2 ctrl_3 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul) << "Controller should have been unloaded";
  EXPECT_EQ(call_spawner("ctrl_1 ctrl_2 ctrl_3 -c test_controller_manager --activate-as-group"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul) << "Controller should have been loaded";
  {
    validate_loaded_controllers();
  }
}

TEST_F(TestLoadController, spawner_test_with_params_file_string_parameter)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");

  cm_->set_parameter(
    rclcpp::Parameter(
      "ctrl_with_parameters_and_type.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(
    rclcpp::Parameter("ctrl_with_parameters_and_type.params_file", test_file_path));

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner("ctrl_with_parameters_and_type --load-only -c test_controller_manager"), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string(), test_file_path);
  auto ctrl_node = ctrl_with_parameters_and_type.c->get_node();
  ASSERT_THAT(
    ctrl_with_parameters_and_type.info.parameters_files,
    std::vector<std::string>({test_file_path}));
  if (!ctrl_node->has_parameter("joint_names"))
  {
    ctrl_node->declare_parameter("joint_names", std::vector<std::string>({"random_joint"}));
  }
  ASSERT_THAT(
    ctrl_node->get_parameter("joint_names").as_string_array(),
    std::vector<std::string>({"joint0"}));

  if (!ctrl_node->has_parameter("interface_name"))
  {
    ctrl_node->declare_parameter("interface_name", "invalid_interface");
  }
  ASSERT_EQ(ctrl_node->get_parameter("interface_name").as_string(), "position");
}

TEST_F(TestLoadController, spawner_test_type_in_params_file)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager -p " +
      test_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string_array()[0],
    test_file_path);

  auto chain_ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.name, "chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.type,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter("chainable_ctrl_with_parameters_and_type.params_file").as_string_array()[0],
    test_file_path);

  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_no_type -c test_controller_manager --controller-manager-timeout "
      "1.0 -p " +
      test_file_path),
    256);
  // Will still be same as the current call will fail
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_1 = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_1.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string_array()[0],
    test_file_path);

  auto ctrl_2 = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(ctrl_2.info.name, "chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_2.info.type, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_2.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter("chainable_ctrl_with_parameters_and_type.params_file").as_string_array()[0],
    test_file_path);
}

TEST_F(TestLoadController, spawner_test_with_wildcard_entries_with_no_ctrl_name)
{
  const std::string test_file_path = std::string(PARAMETERS_FILE_PATH) +
                                     std::string("test_controller_spawner_wildcard_entries.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "wildcard_ctrl_1 wildcard_ctrl_2 wildcard_ctrl_3 -c test_controller_manager "
      "--controller-manager-timeout 1.0 "
      "-p " +
      test_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul);

  auto wildcard_ctrl_3 = cm_->get_loaded_controllers()[2];
  ASSERT_EQ(wildcard_ctrl_3.info.name, "wildcard_ctrl_3");
  ASSERT_EQ(wildcard_ctrl_3.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    wildcard_ctrl_3.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  verify_ctrl_parameter(wildcard_ctrl_3.c->get_node(), true);

  auto wildcard_ctrl_2 = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(wildcard_ctrl_2.info.name, "wildcard_ctrl_2");
  ASSERT_EQ(wildcard_ctrl_2.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    wildcard_ctrl_2.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  verify_ctrl_parameter(wildcard_ctrl_2.c->get_node(), false);

  auto wildcard_ctrl_1 = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(wildcard_ctrl_1.info.name, "wildcard_ctrl_1");
  ASSERT_EQ(wildcard_ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    wildcard_ctrl_1.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  verify_ctrl_parameter(wildcard_ctrl_1.c->get_node(), false);
}

TEST_F(TestLoadController, spawner_test_with_global_wildcard_entries)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) +
    std::string("test_controller_spawner_wildcard_entries_global.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "wildcard_ctrl -c test_controller_manager "
      "--controller-manager-timeout 1.0 "
      "-p " +
      test_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);

  auto wildcard_ctrl = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(wildcard_ctrl.info.name, "wildcard_ctrl");
  ASSERT_EQ(wildcard_ctrl.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    wildcard_ctrl.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  verify_ctrl_parameter(wildcard_ctrl.c->get_node(), true);
}

TEST_F(TestLoadController, spawner_test_failed_activation_of_controllers)
{
  constexpr auto kControllerManagerTimeout = "5.0";

  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_interfaces.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_joint1_command_interface ctrl_with_joint2_command_interface -c "
      "test_controller_manager "
      "--controller-manager-timeout " +
      std::string(kControllerManagerTimeout) +
      " "
      "-p " +
      test_file_path),
    0);

  ASSERT_TRUE(controller_manager::test::wait_for_loaded_controller_count(cm_, 2ul));

  const auto loaded_after_first_spawn = cm_->get_loaded_controllers();
  const auto it_ctrl_with_joint2_command_interface =
    controller_manager::test::find_loaded_controller_by_name(
      loaded_after_first_spawn, "ctrl_with_joint2_command_interface");
  ASSERT_NE(it_ctrl_with_joint2_command_interface, loaded_after_first_spawn.end());
  const auto ctrl_with_joint2_command_interface = *it_ctrl_with_joint2_command_interface;

  ASSERT_EQ(ctrl_with_joint2_command_interface.info.name, "ctrl_with_joint2_command_interface");
  ASSERT_EQ(
    ctrl_with_joint2_command_interface.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(
    ctrl_with_joint2_command_interface.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(
    ctrl_with_joint2_command_interface.c->command_interface_configuration().names.size(), 1ul);
  ASSERT_THAT(
    ctrl_with_joint2_command_interface.c->command_interface_configuration().names,
    std::vector<std::string>({"joint2/velocity"}));

  const auto it_ctrl_with_joint1_command_interface =
    controller_manager::test::find_loaded_controller_by_name(
      loaded_after_first_spawn, "ctrl_with_joint1_command_interface");
  ASSERT_NE(it_ctrl_with_joint1_command_interface, loaded_after_first_spawn.end());
  const auto ctrl_with_joint1_command_interface = *it_ctrl_with_joint1_command_interface;

  ASSERT_EQ(ctrl_with_joint1_command_interface.info.name, "ctrl_with_joint1_command_interface");
  ASSERT_EQ(
    ctrl_with_joint1_command_interface.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(
    ctrl_with_joint1_command_interface.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(
    ctrl_with_joint1_command_interface.c->command_interface_configuration().names.size(), 1ul);
  ASSERT_THAT(
    ctrl_with_joint1_command_interface.c->command_interface_configuration().names,
    std::vector<std::string>({"joint1/position"}));

  EXPECT_EQ(
    call_spawner(
      "ctrl_with_joint1_and_joint2_command_interfaces -c test_controller_manager "
      "--controller-manager-timeout " +
      std::string(kControllerManagerTimeout) +
      " "
      "-p " +
      test_file_path),
    256)
    << "Should fail as the ctrl_with_joint1_command_interface and "
       "ctrl_with_joint2_command_interface are active";

  ASSERT_TRUE(
    controller_manager::test::wait_for_loaded_controller(
      cm_, "ctrl_with_joint1_and_joint2_command_interfaces"))
    << "Expected the controller to be loaded, even if activation fails.";
  ASSERT_TRUE(controller_manager::test::wait_for_loaded_controller_count(cm_, 3ul));

  const auto loaded_after_failed_activation = cm_->get_loaded_controllers();
  const auto it_ctrl_with_joint1_and_joint2_command_interfaces =
    controller_manager::test::find_loaded_controller_by_name(
      loaded_after_failed_activation, "ctrl_with_joint1_and_joint2_command_interfaces");
  ASSERT_NE(
    it_ctrl_with_joint1_and_joint2_command_interfaces, loaded_after_failed_activation.end());
  const auto ctrl_with_joint1_and_joint2_command_interfaces =
    *it_ctrl_with_joint1_and_joint2_command_interfaces;

  ASSERT_EQ(
    ctrl_with_joint1_and_joint2_command_interfaces.info.name,
    "ctrl_with_joint1_and_joint2_command_interfaces");
  ASSERT_EQ(
    ctrl_with_joint1_and_joint2_command_interfaces.info.type,
    test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_joint1_and_joint2_command_interfaces.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(
    ctrl_with_joint1_and_joint2_command_interfaces.c->command_interface_configuration()
      .names.size(),
    2ul);
  ASSERT_THAT(
    ctrl_with_joint1_and_joint2_command_interfaces.c->command_interface_configuration().names,
    std::vector<std::string>({"joint1/position", "joint2/velocity"}));

  EXPECT_EQ(call_unspawner("ctrl_with_joint1_command_interface -c test_controller_manager"), 0);

  ASSERT_TRUE(controller_manager::test::wait_for_loaded_controller_count(cm_, 2ul));
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_joint1_and_joint2_command_interfaces -c test_controller_manager "
      "--controller-manager-timeout " +
      std::string(kControllerManagerTimeout) +
      " "
      "-p " +
      test_file_path),
    256)
    << "Should fail as the ctrl_with_joint2_command_interface is still active";

  EXPECT_EQ(call_unspawner("ctrl_with_joint2_command_interface -c test_controller_manager"), 0);

  ASSERT_TRUE(controller_manager::test::wait_for_loaded_controller_count(cm_, 1ul));
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_joint1_and_joint2_command_interfaces -c test_controller_manager "
      "--controller-manager-timeout " +
      std::string(kControllerManagerTimeout) +
      " "
      "-p " +
      test_file_path),
    0)
    << "Should pass as the ctrl_with_joint1_command_interface and "
       "ctrl_with_joint2_command_interface are inactive";
}

TEST_F(TestLoadController, unload_on_kill)
{
  // Launch spawner with unload on kill
  // timeout command will kill it after the specified time with signal SIGINT
  ControllerManagerRunner cm_runner(this);
  cm_->set_parameter(rclcpp::Parameter("ctrl_3.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  std::stringstream ss;
  ss << "timeout --signal=INT 5 "
     << std::string(coveragepy_script) +
          " $(ros2 pkg prefix controller_manager)/lib/controller_manager/spawner "
     << "ctrl_3 -c test_controller_manager --unload-on-kill";

  EXPECT_NE(std::system(ss.str().c_str()), 0)
    << "timeout should have killed spawner and returned non 0 code";

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul);
}

TEST_F(TestLoadController, unload_on_kill_activate_as_group)
{
  // Launch spawner with unload on kill
  // timeout command will kill it after the specified time with signal SIGINT
  ControllerManagerRunner cm_runner(this);
  cm_->set_parameter(rclcpp::Parameter("ctrl_3.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  std::stringstream ss;
  ss << "timeout --signal=INT 5 "
     << std::string(coveragepy_script) +
          " $(ros2 pkg prefix controller_manager)/lib/controller_manager/spawner "
     << "ctrl_3 ctrl_2 --activate-as-group -c test_controller_manager --unload-on-kill";

  EXPECT_NE(std::system(ss.str().c_str()), 0)
    << "timeout should have killed spawner and returned non 0 code";

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul);
}

TEST_F(TestLoadController, unload_on_kill_does_not_block_other_spawners)
{
  // Verifies that --unload-on-kill releases the file lock before entering the interrupt wait loop.
  ControllerManagerRunner cm_runner(this);
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  auto get_active_controller_names = [this]()
  {
    std::vector<std::string> active_controller_names;
    for (const auto & ctrl : cm_->get_loaded_controllers())
    {
      if (ctrl.c->get_lifecycle_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        active_controller_names.push_back(ctrl.info.name);
      }
    }
    return active_controller_names;
  };

  auto get_loaded_controller_names = [this]()
  {
    std::vector<std::string> loaded_controller_names;
    for (const auto & ctrl : cm_->get_loaded_controllers())
    {
      loaded_controller_names.push_back(ctrl.info.name);
    }
    return loaded_controller_names;
  };

  // Run Spawner A with --unload-on-kill in background, keep it alive long enough to ensure
  // Spawner B can verify lock release behavior.
  std::string spawner_a_cmd =
    "timeout --signal=INT 30 "
    "$(ros2 pkg prefix controller_manager)/lib/controller_manager/spawner "
    "ctrl_1 -c test_controller_manager --unload-on-kill";
  auto spawner_a_future = std::async(
    std::launch::async, [spawner_a_cmd]() { return std::system(spawner_a_cmd.c_str()); });

  // Wait until ctrl_1 is active, confirming Spawner A released the lock before the wait loop.
  auto wait_start = std::chrono::steady_clock::now();
  auto is_ctrl_1_active = [this]()
  {
    for (const auto & ctrl : cm_->get_loaded_controllers())
    {
      if (ctrl.info.name == "ctrl_1")
      {
        return ctrl.c->get_lifecycle_state().id() ==
               lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
      }
    }
    return false;
  };

  while (!is_ctrl_1_active())
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ASSERT_LT(std::chrono::steady_clock::now() - wait_start, std::chrono::seconds(10))
      << "Timed out waiting for ctrl_1 to become active via Spawner A";
  }

  EXPECT_EQ(spawner_a_future.wait_for(std::chrono::seconds(0)), std::future_status::timeout)
    << "Spawner A exited before Spawner B started; lock-contention scenario was not exercised";

  // Spawner B must not be blocked by Spawner A's lock. Keep B's timeout below A's lifetime so a
  // lock blockage cannot still pass after A eventually exits.
  // Avoid concurrent writes to the same .coverage file by not wrapping Spawner B with coverage.
  std::string spawner_b_cmd =
    "timeout --signal=INT 4 "
    "$(ros2 pkg prefix controller_manager)/lib/controller_manager/spawner "
    "ctrl_2 -c test_controller_manager";
  int spawner_b_exit_code = std::system(spawner_b_cmd.c_str());
  EXPECT_EQ(spawner_b_exit_code, 0)
    << "Spawner B should not be blocked by Spawner A's --unload-on-kill lock";
  ASSERT_THAT(get_active_controller_names(), testing::UnorderedElementsAre("ctrl_1", "ctrl_2"));

  EXPECT_EQ(spawner_a_future.wait_for(std::chrono::seconds(0)), std::future_status::timeout)
    << "Spawner A exited already; lock-contention scenario might not be exercised";

  // Interrupt Spawner A as soon as lock behavior is validated to avoid waiting for timeout.
  int interrupt_exit_code = std::system(
    "pkill -INT -f 'controller_manager/[s]pawner ctrl_1 -c test_controller_manager "
    "--unload-on-kill'");
  EXPECT_EQ(interrupt_exit_code, 0) << "Failed to interrupt Spawner A";

  // Wait for Spawner A to exit. Exit status after SIGINT is platform-dependent,
  // so validate behavior via controller state checks below.
  spawner_a_future.get();

  // After Spawner A is interrupted, ctrl_1 should be unloaded, leaving only ctrl_2 active.
  ASSERT_THAT(get_loaded_controller_names(), testing::UnorderedElementsAre("ctrl_2"));
  ASSERT_THAT(get_active_controller_names(), testing::UnorderedElementsAre("ctrl_2"));
}

TEST_F(TestLoadController, unload_on_kill_with_sigterm)
{
  // When a launch file shuts down because a required sibling process crashes,
  // it sends SIGINT and escalates to SIGTERM, --unload-on-kill must still
  // deactivate and unload the controller when SIGTERM is delivered.
  ControllerManagerRunner cm_runner(this);
  cm_->set_parameter(rclcpp::Parameter("ctrl_3.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  std::stringstream ss;
  ss << "timeout --signal=TERM 5 "
     << std::string(coveragepy_script) +
          " $(ros2 pkg prefix controller_manager)/lib/controller_manager/spawner "
     << "ctrl_3 -c test_controller_manager --unload-on-kill";

  EXPECT_NE(std::system(ss.str().c_str()), 0)
    << "timeout should have killed spawner and returned non 0 code";

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul);
}

TEST_F(TestLoadController, unload_on_kill_with_repeated_sigint)
{
  // Ctrl-C pressed repeatedly must not interrupt the cleanup and leave controllers loaded.
  ControllerManagerRunner cm_runner(this);
  cm_->set_parameter(rclcpp::Parameter("ctrl_3.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  // timeout is only a safety net in case the spawner never exits
  const std::string spawner_cmd =
    "timeout --signal=KILL 30 " + std::string(coveragepy_script) +
    " $(ros2 pkg prefix controller_manager)/lib/controller_manager/spawner "
    "ctrl_3 -c test_controller_manager --unload-on-kill";
  auto spawner_future =
    std::async(std::launch::async, [spawner_cmd]() { return std::system(spawner_cmd.c_str()); });

  auto is_ctrl_3_active = [this]()
  {
    for (const auto & ctrl : cm_->get_loaded_controllers())
    {
      if (ctrl.info.name == "ctrl_3")
      {
        return ctrl.c->get_lifecycle_state().id() ==
               lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
      }
    }
    return false;
  };
  const auto wait_start = std::chrono::steady_clock::now();
  while (!is_ctrl_3_active())
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ASSERT_LT(std::chrono::steady_clock::now() - wait_start, std::chrono::seconds(10))
      << "Timed out waiting for ctrl_3 to become active";
  }

  // Signal only once the spawner is parked in its "Waiting until interrupt" loop: a SIGINT that
  // lands while it is still finishing activation escapes the try/except that owns the cleanup.
  // Parked means state S and no CPU consumed between two samples; a fixed sleep only moves the
  // race. The probe needs /proc and pgrep, so on Windows the wait is a no-op.
#ifdef _WIN32
  const auto sample_state_and_ticks = [](std::string &) { return false; };
  constexpr bool proc_available = false;
#else
  const auto sample_state_and_ticks = [](std::string & out)
  {
    const char * cmd =
      "pid=$(pgrep -o -f '^python3 -m coverage run .*controller_manager/[s]pawner ctrl_3 ') && "
      "awk '{print $3, $14+$15}' /proc/$pid/stat 2>/dev/null";
    FILE * pipe = popen(cmd, "r");
    if (!pipe)
    {
      return false;
    }
    char buffer[64] = {0};
    const bool read_ok = fgets(buffer, sizeof(buffer), pipe) != nullptr;
    pclose(pipe);
    out = buffer;
    while (!out.empty() && (out.back() == '\n' || out.back() == ' '))
    {
      out.pop_back();
    }
    return read_ok && !out.empty();
  };
  constexpr bool proc_available = true;
#endif

  bool parked = !proc_available;
  for (int attempt = 0; attempt < 100 && !parked; ++attempt)
  {
    std::string first, second;
    if (sample_state_and_ticks(first))
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(150));
      parked = sample_state_and_ticks(second) && first == second && second.rfind("S ", 0) == 0;
    }
    if (!parked)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  ASSERT_TRUE(parked) << "The spawner never parked in its wait-for-interrupt loop";

  // Anchored so only the python process is signalled, not the wrapping shell or timeout. Only the
  // lookup is asserted: kill on an already reaped pid returns non-zero, so the loop may end early.
  EXPECT_EQ(
    std::system(
      "pid=$(pgrep -o -f '^python3 -m coverage run .*controller_manager/[s]pawner ctrl_3 ') && "
      "test -n \"$pid\" && "
      "{ for i in $(seq 1 200); do kill -INT $pid 2>/dev/null; done; true; }"),
    0)
    << "Failed to find the spawner process to interrupt";

  spawner_future.get();

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul);
}

TEST_F(TestLoadController, spawner_test_to_check_parameter_overriding)
{
  const std::string main_test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");
  const std::string overriding_test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_overriding_parameters.yaml");

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager -p " +
      main_test_file_path + " -p " + overriding_test_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_THAT(
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string_array(),
    std::vector<std::string>({main_test_file_path, overriding_test_file_path}));
  auto ctrl_node = ctrl_with_parameters_and_type.c->get_node();
  ASSERT_THAT(
    ctrl_with_parameters_and_type.info.parameters_files,
    std::vector<std::string>({main_test_file_path, overriding_test_file_path}));
  if (!ctrl_node->has_parameter("joint_names"))
  {
    ctrl_node->declare_parameter("joint_names", std::vector<std::string>({"random_joint"}));
  }
  ASSERT_THAT(
    ctrl_node->get_parameter("joint_names").as_string_array(),
    std::vector<std::string>({"joint10"}));

  if (!ctrl_node->has_parameter("interface_name"))
  {
    ctrl_node->declare_parameter("interface_name", "invalid_interface");
  }
  ASSERT_EQ(ctrl_node->get_parameter("interface_name").as_string(), "impedance")
    << "The parameter should be overridden";

  if (!ctrl_node->has_parameter("joint_offset"))
  {
    ctrl_node->declare_parameter("joint_offset", -M_PI);
  }
  ASSERT_EQ(ctrl_node->get_parameter("joint_offset").as_double(), 0.2);
}

TEST_F(TestLoadController, spawner_test_to_check_parameter_overriding_reverse)
{
  const std::string main_test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_overriding_parameters.yaml");
  const std::string overriding_test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager -p " +
      main_test_file_path + " -p " + overriding_test_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_THAT(
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string_array(),
    std::vector<std::string>({main_test_file_path, overriding_test_file_path}));
  auto ctrl_node = ctrl_with_parameters_and_type.c->get_node();
  ASSERT_THAT(
    ctrl_with_parameters_and_type.info.parameters_files,
    std::vector<std::string>({main_test_file_path, overriding_test_file_path}));
  if (!ctrl_node->has_parameter("joint_names"))
  {
    ctrl_node->declare_parameter("joint_names", std::vector<std::string>({"random_joint"}));
  }
  ASSERT_THAT(
    ctrl_node->get_parameter("joint_names").as_string_array(),
    std::vector<std::string>({"joint0"}));

  if (!ctrl_node->has_parameter("interface_name"))
  {
    ctrl_node->declare_parameter("interface_name", "invalid_interface");
  }
  ASSERT_EQ(ctrl_node->get_parameter("interface_name").as_string(), "position")
    << "The parameter should be overridden";

  if (!ctrl_node->has_parameter("joint_offset"))
  {
    ctrl_node->declare_parameter("joint_offset", -M_PI);
  }
  ASSERT_EQ(ctrl_node->get_parameter("joint_offset").as_double(), 0.2);
}

TEST_F(TestLoadController, spawner_forwards_ros_params_file_along_with_param_file)
{
  const std::string main_test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");
  const std::string spawner_ros_args_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_overriding_parameters.yaml");

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type --load-only -c test_controller_manager -p " +
      main_test_file_path + " --ros-args --params-file " + spawner_ros_args_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_THAT(
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string_array(),
    std::vector<std::string>({main_test_file_path, spawner_ros_args_file_path}));
  auto ctrl_node = ctrl_with_parameters_and_type.c->get_node();
  ASSERT_THAT(
    ctrl_with_parameters_and_type.info.parameters_files,
    std::vector<std::string>({main_test_file_path, spawner_ros_args_file_path}));

  if (!ctrl_node->has_parameter("interface_name"))
  {
    ctrl_node->declare_parameter("interface_name", "invalid_interface");
  }
  ASSERT_EQ(ctrl_node->get_parameter("interface_name").as_string(), "impedance")
    << "The ROS --params-file forwarded by spawner should be applied";
}

TEST_F(TestLoadController, spawner_test_fallback_controllers)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) +
    std::string("test_controller_spawner_with_fallback_controllers.yaml");

  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_3.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager --load-only -p " + test_file_path), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  {
    auto ctrl_1 = cm_->get_loaded_controllers()[0];
    ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
    ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_TRUE(ctrl_1.info.fallback_controllers_names.empty());
    ASSERT_EQ(
      ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    ASSERT_EQ(cm_->get_parameter("ctrl_1.params_file").as_string_array()[0], test_file_path);
  }

  // Try to spawn now the controller with fallback controllers inside the yaml
  EXPECT_EQ(
    call_spawner("ctrl_2 ctrl_3 -c test_controller_manager --load-only -p " + test_file_path), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul);
  {
    auto ctrl_1 = cm_->get_loaded_controllers()[0];
    ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
    ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_TRUE(ctrl_1.info.fallback_controllers_names.empty());
    ASSERT_EQ(
      ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    ASSERT_EQ(cm_->get_parameter("ctrl_1.params_file").as_string_array()[0], test_file_path);

    auto ctrl_2 = cm_->get_loaded_controllers()[1];
    ASSERT_EQ(ctrl_2.info.name, "ctrl_2");
    ASSERT_EQ(ctrl_2.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_THAT(
      ctrl_2.info.fallback_controllers_names, testing::ElementsAre("ctrl_6", "ctrl_7", "ctrl_8"));
    ASSERT_EQ(
      ctrl_2.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    ASSERT_EQ(cm_->get_parameter("ctrl_2.params_file").as_string_array()[0], test_file_path);

    auto ctrl_3 = cm_->get_loaded_controllers()[2];
    ASSERT_EQ(ctrl_3.info.name, "ctrl_3");
    ASSERT_EQ(ctrl_3.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_THAT(ctrl_3.info.fallback_controllers_names, testing::ElementsAre("ctrl_9"));
    ASSERT_EQ(
      ctrl_3.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    ASSERT_EQ(cm_->get_parameter("ctrl_3.params_file").as_string_array()[0], test_file_path);
  }
}

TEST_F(TestLoadController, spawner_with_many_controllers)
{
  std::stringstream ss;
  const size_t num_controllers = 50;
  const std::string controller_base_name = "ctrl_";
  for (size_t i = 0; i < num_controllers; i++)
  {
    const std::string controller_name = controller_base_name + std::to_string(static_cast<int>(i));
    cm_->set_parameter(
      rclcpp::Parameter(controller_name + ".type", test_controller::TEST_CONTROLLER_CLASS_NAME));
    ss << controller_name << " ";
  }

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(call_spawner(ss.str() + " -c test_controller_manager"), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), num_controllers);

  for (size_t i = 0; i < num_controllers; i++)
  {
    auto ctrl = cm_->get_loaded_controllers()[i];
    ASSERT_EQ(ctrl.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(ctrl.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }
}

TEST_F(TestLoadController, test_spawner_parsed_controller_ros_args)
{
  ControllerManagerRunner cm_runner(this);
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  std::stringstream ss;

  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);

  // Now as the controller is active, we can call check for the service
  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("set_bool_client");
  auto set_bool_service = node->create_client<example_interfaces::srv::SetBool>("/set_bool");
  ASSERT_FALSE(set_bool_service->wait_for_service(std::chrono::seconds(2)));
  ASSERT_FALSE(set_bool_service->service_is_ready());
  // Now check the service availability in the controller namespace
  auto ctrl_1_set_bool_service =
    node->create_client<example_interfaces::srv::SetBool>("/ctrl_1/set_bool");
  ASSERT_TRUE(ctrl_1_set_bool_service->wait_for_service(std::chrono::seconds(2)));
  ASSERT_TRUE(ctrl_1_set_bool_service->service_is_ready());

  // Now test the remapping of the service name with the controller_ros_args
  EXPECT_EQ(
    call_spawner(
      "ctrl_2 -c test_controller_manager --controller-ros-args '-r "
      "/ctrl_2/set_bool:=/set_bool' --controller-ros-args '--param "
      "run_cycle:=20 -p test_cycle:=-11.0'"),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  // Now as the controller is active, we can call check for the remapped service
  ASSERT_TRUE(set_bool_service->wait_for_service(std::chrono::seconds(2)));
  ASSERT_TRUE(set_bool_service->service_is_ready());
  // Now check the service availability in the controller namespace
  auto ctrl_2_set_bool_service =
    node->create_client<example_interfaces::srv::SetBool>("/ctrl_2/set_bool");
  ASSERT_FALSE(ctrl_2_set_bool_service->wait_for_service(std::chrono::seconds(2)));
  ASSERT_FALSE(ctrl_2_set_bool_service->service_is_ready());

  // Check the parameter run_cycle to have the right value
  ASSERT_EQ("ctrl_2", cm_->get_loaded_controllers()[1].info.name);
  auto ctrl_2 = cm_->get_loaded_controllers()[1].c->get_node();
  if (!ctrl_2->has_parameter("run_cycle"))
  {
    ctrl_2->declare_parameter("run_cycle", -200);
  }
  ASSERT_THAT(ctrl_2->get_parameter("run_cycle").as_int(), 20);
  if (!ctrl_2->has_parameter("test_cycle"))
  {
    ctrl_2->declare_parameter("test_cycle", 1231.0);
  }
  ASSERT_THAT(ctrl_2->get_parameter("test_cycle").as_double(), -11.0);
}

class TestLoadControllerWithoutRobotDescription
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
public:
  TestLoadControllerWithoutRobotDescription()
  : ControllerManagerFixture<controller_manager::ControllerManager>("")
  {
  }

  void SetUp() override
  {
    ControllerManagerFixture::SetUp();

    update_timer_ = cm_->create_wall_timer(
      std::chrono::milliseconds(10),
      [&]()
      {
        cm_->read(time_, PERIOD);
        cm_->update(time_, PERIOD);
        cm_->write(time_, PERIOD);
      });

    update_executor_ =
      std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);

    update_executor_->add_node(cm_);
    update_executor_spin_future_ =
      std::async(std::launch::async, [this]() -> void { update_executor_->spin(); });

    // This sleep is needed to prevent a too fast test from ending before the
    // executor has began to spin, which causes it to hang
    std::this_thread::sleep_for(50ms);

    // If a robot_description is already being published in the environment (e.g., by
    // robot_state_publisher), the CM's transient_local subscription will receive it immediately
    // and initialize the RM.  These tests require an uninitialized CM, so skip in that case.
    if (cm_->is_resource_manager_initialized())
    {
      GTEST_SKIP() << "Skipping WithoutRobotDescription tests: robot_description already received "
                      "from the environment (e.g. robot_state_publisher is running).";
    }
  }

  void TearDown() override { update_executor_->cancel(); }

  rclcpp::TimerBase::SharedPtr robot_description_sending_timer_;

protected:
  rclcpp::TimerBase::SharedPtr update_timer_;

  // Using a MultiThreadedExecutor so we can call update on a separate thread from service callbacks
  std::shared_ptr<rclcpp::Executor> update_executor_;
  std::future<void> update_executor_spin_future_;
};

TEST_F(TestLoadControllerWithoutRobotDescription, when_no_robot_description_spawner_times_out)
{
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager --controller-manager-timeout 1.0"), 256)
    << "could not spawn controller because not robot description and not services for controller "
       "manager are active";
}

TEST_F(
  TestLoadControllerWithoutRobotDescription,
  controller_starting_with_later_load_of_robot_description)
{
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  // Delay sending robot description
  robot_description_sending_timer_ = cm_->create_wall_timer(
    std::chrono::milliseconds(2500), [&]() { pass_robot_description_to_cm_and_rm(); });

  {
    ControllerManagerRunner cm_runner(this);
    EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager"), 0)
      << "could not activate control because not robot description";
  }

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  {
    auto ctrl_1 = cm_->get_loaded_controllers()[0];
    ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
    ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(
      ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }
}

class TestLoadControllerWithNamespacedCM
: public ControllerManagerFixture<controller_manager::ControllerManager>
{
public:
  TestLoadControllerWithNamespacedCM()
  : ControllerManagerFixture<controller_manager::ControllerManager>(
      ros2_control_test_assets::minimal_robot_urdf, "foo_namespace")
  {
  }

  void SetUp() override
  {
    ControllerManagerFixture::SetUp();

    update_timer_ = cm_->create_wall_timer(
      std::chrono::milliseconds(10),
      [&]()
      {
        cm_->read(time_, PERIOD);
        cm_->update(time_, PERIOD);
        cm_->write(time_, PERIOD);
      });

    update_executor_ =
      std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);

    update_executor_->add_node(cm_);
    update_executor_spin_future_ =
      std::async(std::launch::async, [this]() -> void { update_executor_->spin(); });

    // This sleep is needed to prevent a too fast test from ending before the
    // executor has began to spin, which causes it to hang
    std::this_thread::sleep_for(50ms);
  }

  void TearDown() override { update_executor_->cancel(); }

protected:
  rclcpp::TimerBase::SharedPtr update_timer_;

  // Using a MultiThreadedExecutor so we can call update on a separate thread from service callbacks
  std::shared_ptr<rclcpp::Executor> update_executor_;
  std::future<void> update_executor_spin_future_;
};

TEST_F(TestLoadControllerWithNamespacedCM, multi_ctrls_test_type_in_param)
{
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_3.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(
    call_spawner("ctrl_1 ctrl_2 -c test_controller_manager --controller-manager-timeout 1.0"), 256)
    << "Should fail without defining the namespace";
  EXPECT_EQ(
    call_spawner("ctrl_1 ctrl_2 -c test_controller_manager --ros-args -r __ns:=/foo_namespace"), 0);

  const auto all_node_names = cm_->get_node_names();
  ASSERT_THAT(
    all_node_names,
    testing::UnorderedElementsAreArray(
      {"/foo_namespace/test_controller_manager", "/foo_namespace/ctrl_1", "/foo_namespace/ctrl_2",
       "/ResourceManager", "/foo_namespace/testactuatorhardware",
       "/foo_namespace/testsensorhardware", "/foo_namespace/testsystemhardware"}));

  auto validate_loaded_controllers = [&]()
  {
    auto loaded_controllers = cm_->get_loaded_controllers();
    for (size_t i = 0; i < loaded_controllers.size(); i++)
    {
      auto ctrl = loaded_controllers[i];
      const std::string controller_name = "ctrl_" + std::to_string(i + 1);

      RCLCPP_ERROR(rclcpp::get_logger("test_controller_manager"), "%s", controller_name.c_str());
      auto it = std::find_if(
        loaded_controllers.begin(), loaded_controllers.end(),
        [&](const auto & controller) { return controller.info.name == controller_name; });
      ASSERT_TRUE(it != loaded_controllers.end());
      ASSERT_EQ(ctrl.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
      ASSERT_EQ(
        ctrl.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    }
  };

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);
  {
    validate_loaded_controllers();
  }

  // Try to spawn again multiple but one of them is already active, it should fail because already
  // active
  EXPECT_NE(
    call_spawner("ctrl_1 ctrl_3 -c test_controller_manager --ros-args -r __ns:=/foo_namespace"), 0)
    << "Cannot configure from active";

  std::vector<std::string> start_controllers = {};
  std::vector<std::string> stop_controllers = {"ctrl_1"};
  cm_->switch_controller(
    start_controllers, stop_controllers,
    controller_manager_msgs::srv::SwitchController::Request::STRICT, true, rclcpp::Duration(0, 0));

  // We should be able to reconfigure and activate a configured controller
  EXPECT_EQ(
    call_spawner("ctrl_1 ctrl_3 -c test_controller_manager --ros-args -r __ns:=/foo_namespace"), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul);
  {
    validate_loaded_controllers();
  }

  stop_controllers = {"ctrl_1", "ctrl_2"};
  cm_->switch_controller(
    start_controllers, stop_controllers,
    controller_manager_msgs::srv::SwitchController::Request::STRICT, true, rclcpp::Duration(0, 0));
  for (auto ctrl : stop_controllers)
  {
    cm_->unload_controller(ctrl);
    cm_->load_controller(ctrl);
  }

  // We should be able to reconfigure and activate am unconfigured loaded controller
  EXPECT_EQ(
    call_spawner("ctrl_1 ctrl_2 -c test_controller_manager --ros-args -r __ns:=/foo_namespace"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul);
  {
    validate_loaded_controllers();
  }

  // Unload and reload
  EXPECT_EQ(call_unspawner("ctrl_1 ctrl_3 -c foo_namespace/test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul) << "Controller should have been unloaded";
  EXPECT_EQ(
    call_spawner("ctrl_1 ctrl_3 -c test_controller_manager --ros-args -r __ns:=/foo_namespace"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul) << "Controller should have been loaded";
  {
    validate_loaded_controllers();
  }

  // Now unload everything and load them as a group in a single operation
  EXPECT_EQ(call_unspawner("ctrl_1 ctrl_2 ctrl_3 -c /foo_namespace/test_controller_manager"), 0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul) << "Controller should have been unloaded";
  EXPECT_EQ(
    call_spawner(
      "ctrl_1 ctrl_2 ctrl_3 -c test_controller_manager --activate-as-group --ros-args "
      "-r __ns:=/foo_namespace"),
    0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 3ul) << "Controller should have been loaded";
  {
    validate_loaded_controllers();
  }
}

TEST_F(TestLoadControllerWithNamespacedCM, spawner_test_type_in_params_file)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_type ns_chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --controller-manager-timeout 1.0 -p " +
      test_file_path),
    256)
    << "Should fail without the namespacing it";
  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_type ns_chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager -p " +
      test_file_path + " --ros-args -r __ns:=/foo_namespace"),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ns_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(ctrl_with_parameters_and_type.info.name + ".params_file")
      .as_string_array()[0],
    test_file_path);

  auto chain_ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.name, "ns_chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.type,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(chain_ctrl_with_parameters_and_type.info.name + ".params_file")
      .as_string_array()[0],
    test_file_path);

  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_no_type -c test_controller_manager -p " + test_file_path +
      " --ros-args -r __ns:=/foo_namespace"),
    256)
    << "Should fail as no type is defined!";
  // Will still be same as the current call will fail
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_1 = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_1.info.name, "ns_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(ctrl_1.info.name + ".params_file").as_string_array()[0], test_file_path);

  auto ctrl_2 = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(ctrl_2.info.name, "ns_chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_2.info.type, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_2.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(ctrl_2.info.name + ".params_file").as_string_array()[0], test_file_path);
}

TEST_F(
  TestLoadControllerWithNamespacedCM, spawner_test_type_in_params_file_deprecated_namespace_arg)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_type ns_chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --controller-manager-timeout 1.0 -p " +
      test_file_path),
    256)
    << "Should fail without the namespacing it";
  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_type ns_chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --namespace foo_namespace --controller-manager-timeout 1.0 -p " +
      test_file_path + " --ros-args -r __ns:=/random_namespace"),
    256)
    << "Should fail when parsed namespace through both way with different namespaces";
  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_type ns_chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --namespace foo_namespace --controller-manager-timeout 1.0 -p" +
      test_file_path + " --ros-args -r __ns:=/foo_namespace"),
    256)
    << "Should fail when parsed namespace through both ways even with same namespacing name";
  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_type ns_chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --namespace foo_namespace -p " +
      test_file_path),
    0)
    << "Should work when parsed through the deprecated arg";

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ns_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(ctrl_with_parameters_and_type.info.name + ".params_file")
      .as_string_array()[0],
    test_file_path);

  auto chain_ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.name, "ns_chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.type,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(chain_ctrl_with_parameters_and_type.info.name + ".params_file")
      .as_string_array()[0],
    test_file_path);

  EXPECT_EQ(
    call_spawner(
      "ns_ctrl_with_parameters_and_no_type -c test_controller_manager --namespace foo_namespace "
      "-p " +
      test_file_path),
    256)
    << "Should fail as no type is defined!";
  // Will still be same as the current call will fail
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_1 = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_1.info.name, "ns_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(ctrl_1.info.name + ".params_file").as_string_array()[0], test_file_path);

  auto ctrl_2 = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(ctrl_2.info.name, "ns_chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_2.info.type, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_2.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(
    cm_->get_parameter(ctrl_2.info.name + ".params_file").as_string_array()[0], test_file_path);
}

TEST_F(TestLoadControllerWithNamespacedCM, spawner_test_with_wildcard_entries_in_params_file)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "wildcard_ctrl_with_parameters_and_type wildcard_chainable_ctrl_with_parameters_and_type "
      "--load-only -c "
      "test_controller_manager --controller-manager-timeout 1.0 -p " +
      test_file_path),
    256)
    << "Should fail without the namespacing it due to timeout but can find the parameters";
  EXPECT_EQ(
    call_spawner(
      "wildcard_ctrl_with_parameters_and_type wildcard_chainable_ctrl_with_parameters_and_type "
      "--load-only -c "
      "test_controller_manager -p " +
      test_file_path + " --ros-args -r __ns:=/foo_namespace"),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "wildcard_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  auto chain_ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.name,
    "wildcard_chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.type,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  EXPECT_EQ(
    call_spawner(
      "wildcard_ctrl_with_parameters_and_no_type -c test_controller_manager -p " + test_file_path +
      " --ros-args -r __ns:=/foo_namespace"),
    256)
    << "Should fail as no type is defined!";
  // Will still be same as the current call will fail
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 2ul);

  auto ctrl_1 = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_1.info.name, "wildcard_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  auto ctrl_2 = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(ctrl_2.info.name, "wildcard_chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_2.info.type, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_2.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(
  TestLoadControllerWithNamespacedCM,
  spawner_test_fail_namespaced_controllers_with_non_wildcard_entries)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --controller-manager-timeout 1.0 -p " +
      test_file_path),
    256)
    << "Should fail without the namespacing it";
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --namespace foo_namespace -p " +
      test_file_path),
    256)
    << "Should fail even namespacing it as ctrl_with_parameters_and_type is not a wildcard entry";
  EXPECT_EQ(
    call_spawner(
      "chainable_ctrl_with_parameters_and_type --load-only -c "
      "test_controller_manager --namespace foo_namespace -p " +
      test_file_path),
    0)
    << "Should work as chainable_ctrl_with_parameters_and_type is a wildcard entry";

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(
    ctrl_with_parameters_and_type.info.type, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(TestLoadController, spawner_test_parsing_multiple_params_file)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");
  const std::string fallback_test_file_path =
    std::string(PARAMETERS_FILE_PATH) +
    std::string("test_controller_spawner_with_fallback_controllers.yaml");

  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type chainable_ctrl_with_parameters_and_type ctrl_2 ctrl_1 "
      "--load-only -c "
      "test_controller_manager -p " +
      test_file_path + " -p" + fallback_test_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 4ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  auto params_file_info =
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], test_file_path);

  auto chain_ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.name, "chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.type,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  params_file_info =
    cm_->get_parameter("chainable_ctrl_with_parameters_and_type.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], test_file_path);

  auto ctrl_2 = cm_->get_loaded_controllers()[2];
  ASSERT_EQ(ctrl_2.info.name, "ctrl_2");
  ASSERT_EQ(ctrl_2.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_2.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  params_file_info = cm_->get_parameter("ctrl_2.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], fallback_test_file_path);

  auto ctrl_1 = cm_->get_loaded_controllers()[3];
  ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
  ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  params_file_info = cm_->get_parameter("ctrl_1.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], fallback_test_file_path);
}

TEST_F(TestLoadController, spawner_test_parsing_same_params_file_multiple_times)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_type.yaml");
  const std::string fallback_test_file_path =
    std::string(PARAMETERS_FILE_PATH) +
    std::string("test_controller_spawner_with_fallback_controllers.yaml");

  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));
  cm_->set_parameter(rclcpp::Parameter("ctrl_2.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  // Provide controller type via the parsed file
  EXPECT_EQ(
    call_spawner(
      "ctrl_with_parameters_and_type chainable_ctrl_with_parameters_and_type ctrl_2 ctrl_1 "
      "--load-only -c "
      "test_controller_manager -p " +
      test_file_path + " -p" + fallback_test_file_path + " -p" + fallback_test_file_path + " -p" +
      test_file_path),
    0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 4ul);

  auto ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(ctrl_with_parameters_and_type.info.name, "ctrl_with_parameters_and_type");
  ASSERT_EQ(ctrl_with_parameters_and_type.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  auto params_file_info =
    cm_->get_parameter("ctrl_with_parameters_and_type.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], test_file_path);

  auto chain_ctrl_with_parameters_and_type = cm_->get_loaded_controllers()[1];
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.name, "chainable_ctrl_with_parameters_and_type");
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.info.type,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    chain_ctrl_with_parameters_and_type.c->get_lifecycle_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  params_file_info =
    cm_->get_parameter("chainable_ctrl_with_parameters_and_type.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], test_file_path);

  auto ctrl_2 = cm_->get_loaded_controllers()[2];
  ASSERT_EQ(ctrl_2.info.name, "ctrl_2");
  ASSERT_EQ(ctrl_2.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_2.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  params_file_info = cm_->get_parameter("ctrl_2.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], fallback_test_file_path);

  auto ctrl_1 = cm_->get_loaded_controllers()[3];
  ASSERT_EQ(ctrl_1.info.name, "ctrl_1");
  ASSERT_EQ(ctrl_1.info.type, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  params_file_info = cm_->get_parameter("ctrl_1.params_file").as_string_array();
  ASSERT_EQ(params_file_info.size(), 1ul);
  ASSERT_EQ(params_file_info[0], fallback_test_file_path);
}
<<<<<<< HEAD
=======

TEST_F(TestLoadController, spawner_test_reconfigure_controller)
{
  cm_->set_parameter(rclcpp::Parameter("ctrl_1.type", test_controller::TEST_CONTROLLER_CLASS_NAME));

  ControllerManagerRunner cm_runner(this);
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager --inactive"), 0);

  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  auto ctrl_1 = cm_->get_loaded_controllers()[0];
  ASSERT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(ctrl_1.c->command_interface_configuration().names.empty());

  // this parameter is only read in on_configure()
  ctrl_1.c->get_node()->set_parameter(
    rclcpp::Parameter("command_interfaces", std::vector<std::string>({"joint1/position"})));

  // not configured again, so the changed parameter is not applied
  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager --inactive"), 0);
  EXPECT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(ctrl_1.c->command_interface_configuration().names.empty());

  EXPECT_EQ(call_spawner("ctrl_1 -c test_controller_manager --inactive --reconfigure"), 0);
  EXPECT_EQ(
    ctrl_1.c->get_lifecycle_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_THAT(
    ctrl_1.c->command_interface_configuration().names,
    std::vector<std::string>({"joint1/position"}));

  cm_->unload_controller("ctrl_1");
}

TEST_F(TestLoadController, spawner_unload_on_configure_failure)
{
  const std::string test_file_path =
    std::string(PARAMETERS_FILE_PATH) + std::string("test_controller_spawner_with_interfaces.yaml");

  ControllerManagerRunner cm_runner(this);
  // With --no-unload-on-configure-failure, the controller stays loaded after a failed configure
  EXPECT_NE(
    call_spawner(
      "ctrl_failing_configure -c test_controller_manager --no-unload-on-configure-failure -p " +
      test_file_path),
    0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  EXPECT_EQ(cm_->get_loaded_controllers()[0].info.name, "ctrl_failing_configure");
  ASSERT_EQ(
    cm_->unload_controller("ctrl_failing_configure"), controller_interface::return_type::OK);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 0ul);

  // Unloading is the default; the controller spawned before the failing one is kept
  EXPECT_NE(
    call_spawner(
      "ctrl_with_joint1_command_interface ctrl_failing_configure -c test_controller_manager -p " +
      test_file_path),
    0);
  ASSERT_EQ(cm_->get_loaded_controllers().size(), 1ul);
  EXPECT_EQ(cm_->get_loaded_controllers()[0].info.name, "ctrl_with_joint1_command_interface");
}
>>>>>>> f5c1cea (Unload controllers that fail to configure in the spawner (#3899))
