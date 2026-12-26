// Copyright 2026 ros2_control Development Team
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

#include <functional>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/helpers.hpp"
#include "controller_manager/controller_manager.hpp"
#include "controller_manager_test_common.hpp"
#include "gmock/gmock.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "test_controller/test_controller.hpp"

using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;

namespace
{
constexpr char CONTROLLER_NAME[] = "remapped_controller";

class RemappedTestController : public test_controller::TestController
{
public:
  std::vector<hardware_interface::LoanedCommandInterface> & command_loans()
  {
    return command_interfaces_;
  }
  std::vector<hardware_interface::LoanedStateInterface> & state_loans()
  {
    return state_interfaces_;
  }
};

class TestableControllerManager : public controller_manager::ControllerManager
{
public:
  using controller_manager::ControllerManager::ControllerManager;
  using controller_manager::ControllerManager::resource_manager_;
};
}  // namespace

class TestInterfaceRemapping : public ControllerManagerFixture<TestableControllerManager>
{
public:
  void SetUp() override
  {
    ControllerManagerFixture::SetUp();
    controller_ = std::make_shared<RemappedTestController>();
    cm_->add_controller(controller_, CONTROLLER_NAME, test_controller::TEST_CONTROLLER_CLASS_NAME);
  }

  void set_remap(const std::string & param, const std::vector<std::string> & entries)
  {
    controller_->get_node()->set_parameter(rclcpp::Parameter(param, entries));
  }

  controller_interface::return_type switch_controllers(
    const std::vector<std::string> & activate, const std::vector<std::string> & deactivate)
  {
    auto switch_future = std::async(
      std::launch::async, &controller_manager::ControllerManager::switch_controller, cm_, activate,
      deactivate, controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0));
    ControllerManagerRunner cm_runner(this);
    return switch_future.get();
  }

  std::shared_ptr<RemappedTestController> controller_;
};

TEST_F(TestInterfaceRemapping, controller_sees_requested_names_and_cm_claims_targets)
{
  controller_->set_command_interface_configuration(
    {interface_configuration_type::INDIVIDUAL, {"joint2/effort"}});
  controller_->set_state_interface_configuration(
    {interface_configuration_type::INDIVIDUAL, {"joint2/effort", "joint3/position"}});
  set_remap("remap.command_interfaces", {"joint2/effort:=joint2/velocity"});
  set_remap("remap.state_interfaces", {"joint2/effort:=joint2/acceleration"});

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(CONTROLLER_NAME));
  ASSERT_EQ(controller_interface::return_type::OK, switch_controllers({CONTROLLER_NAME}, {}));
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, controller_->get_lifecycle_state().id());

  ASSERT_EQ(controller_->command_loans().size(), 1u);
  const auto & cmd = controller_->command_loans()[0];
  EXPECT_EQ(cmd.get_name(), "joint2/effort");
  EXPECT_EQ(cmd.get_prefix_name(), "joint2");
  EXPECT_EQ(cmd.get_interface_name(), "effort");
  EXPECT_EQ(cmd.get_handle_name(), "joint2/velocity");
  EXPECT_TRUE(cm_->resource_manager_->command_interface_is_claimed("joint2/velocity"));
  EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed("joint2/effort"));

  ASSERT_EQ(controller_->state_loans().size(), 2u);
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> ordered;
  ordered.reserve(1);
  // a controller ordering by joint name and interface type finds the remapped loan
  ASSERT_TRUE(
    controller_interface::get_ordered_interfaces(
      controller_->state_loans(), {"joint2"}, "effort", ordered));
  EXPECT_EQ(ordered[0].get().get_handle_name(), "joint2/acceleration");

  const auto spec = cm_->get_loaded_controllers()[0];
  EXPECT_THAT(spec.info.claimed_interfaces, ::testing::ElementsAre("joint2/velocity"));

  ASSERT_EQ(controller_interface::return_type::OK, switch_controllers({}, {CONTROLLER_NAME}));
  EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed("joint2/velocity"));
}

TEST_F(TestInterfaceRemapping, best_effort_checks_availability_of_target)
{
  controller_->set_command_interface_configuration(
    {interface_configuration_type::INDIVIDUAL_BEST_EFFORT, {"joint2/effort", "joint3/effort"}});
  set_remap("remap.command_interfaces", {"joint2/effort:=joint2/velocity"});

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(CONTROLLER_NAME));
  ASSERT_EQ(controller_interface::return_type::OK, switch_controllers({CONTROLLER_NAME}, {}));

  // joint3/effort is not exported and not remapped, so only the remapped one is claimed
  ASSERT_EQ(controller_->command_loans().size(), 1u);
  EXPECT_EQ(controller_->command_loans()[0].get_name(), "joint2/effort");
  EXPECT_EQ(controller_->command_loans()[0].get_handle_name(), "joint2/velocity");
}

TEST_F(TestInterfaceRemapping, remap_with_all_configuration_fails_configure)
{
  controller_->set_command_interface_configuration({interface_configuration_type::ALL, {}});
  set_remap("remap.command_interfaces", {"joint2/effort:=joint2/velocity"});

  EXPECT_EQ(controller_interface::return_type::ERROR, cm_->configure_controller(CONTROLLER_NAME));
}

TEST_F(TestInterfaceRemapping, swapped_and_identity_remaps_are_valid)
{
  controller_->set_command_interface_configuration(
    {interface_configuration_type::INDIVIDUAL,
     {"joint2/velocity", "joint3/velocity", "joint1/position"}});
  set_remap(
    "remap.command_interfaces",
    {"joint2/velocity:=joint3/velocity", "joint3/velocity:=joint2/velocity",
     "joint1/position:=joint1/position"});

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(CONTROLLER_NAME));
  ASSERT_EQ(controller_interface::return_type::OK, switch_controllers({CONTROLLER_NAME}, {}));

  ASSERT_EQ(controller_->command_loans().size(), 3u);
  for (const auto & loan : controller_->command_loans())
  {
    if (loan.get_name() == "joint2/velocity")
    {
      EXPECT_EQ(loan.get_handle_name(), "joint3/velocity");
    }
    else if (loan.get_name() == "joint3/velocity")
    {
      EXPECT_EQ(loan.get_handle_name(), "joint2/velocity");
    }
    else
    {
      EXPECT_EQ(loan.get_name(), "joint1/position");
      EXPECT_EQ(loan.get_handle_name(), "joint1/position");
    }
  }
}

TEST_F(TestInterfaceRemapping, remapped_target_can_be_handed_over_in_one_switch)
{
  controller_->set_command_interface_configuration(
    {interface_configuration_type::INDIVIDUAL, {"joint2/effort"}});
  set_remap("remap.command_interfaces", {"joint2/effort:=joint2/velocity"});
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(CONTROLLER_NAME));
  ASSERT_EQ(controller_interface::return_type::OK, switch_controllers({CONTROLLER_NAME}, {}));

  auto other = std::make_shared<test_controller::TestController>();
  other->set_command_interface_configuration(
    {interface_configuration_type::INDIVIDUAL, {"joint2/velocity"}});
  {
    // with an active controller, these wait for the update loop
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(other, "other_controller", test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller("other_controller"));
  }

  ASSERT_EQ(
    controller_interface::return_type::OK,
    switch_controllers({"other_controller"}, {CONTROLLER_NAME}));
  EXPECT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, other->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, controller_->get_lifecycle_state().id());
}

TEST_F(TestInterfaceRemapping, two_names_remapped_to_same_target_fails_configure)
{
  controller_->set_command_interface_configuration(
    {interface_configuration_type::INDIVIDUAL, {"joint2/effort", "joint2/velocity"}});
  set_remap("remap.command_interfaces", {"joint2/effort:=joint2/velocity"});

  EXPECT_EQ(controller_interface::return_type::ERROR, cm_->configure_controller(CONTROLLER_NAME));
}

TEST_F(TestInterfaceRemapping, remap_of_unrequested_interface_fails_configure)
{
  // joint2/effort is not requested, so the remap would mislabel the direct joint2/velocity claim
  controller_->set_command_interface_configuration(
    {interface_configuration_type::INDIVIDUAL, {"joint2/velocity"}});
  set_remap("remap.command_interfaces", {"joint2/effort:=joint2/velocity"});

  EXPECT_EQ(controller_interface::return_type::ERROR, cm_->configure_controller(CONTROLLER_NAME));
}

TEST_F(TestInterfaceRemapping, remap_target_also_requested_fails_configure_for_best_effort)
{
  // with best effort an unavailable target drops out at configure, so check the names statically
  controller_->set_state_interface_configuration(
    {interface_configuration_type::INDIVIDUAL_BEST_EFFORT, {"joint2/effort", "joint2/unknown"}});
  set_remap("remap.state_interfaces", {"joint2/effort:=joint2/unknown"});

  EXPECT_EQ(controller_interface::return_type::ERROR, cm_->configure_controller(CONTROLLER_NAME));
}

TEST_F(TestInterfaceRemapping, two_remaps_with_same_target_fail_configure)
{
  controller_->set_state_interface_configuration(
    {interface_configuration_type::INDIVIDUAL_BEST_EFFORT, {"joint2/effort", "joint2/torque"}});
  set_remap(
    "remap.state_interfaces", {"joint2/effort:=joint2/unknown", "joint2/torque:=joint2/unknown"});

  EXPECT_EQ(controller_interface::return_type::ERROR, cm_->configure_controller(CONTROLLER_NAME));
}
