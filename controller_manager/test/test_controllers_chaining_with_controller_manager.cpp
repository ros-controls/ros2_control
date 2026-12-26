// Copyright 2022 Stogl Robotics Consulting UG (haftungsbeschränkt)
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
#include <cstdint>
#include <future>
#include <iterator>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "controller_manager_test_common.hpp"
#include "gmock/gmock.h"
#include "lifecycle_msgs/msg/state.hpp"
#include "test_chainable_controller/test_chainable_controller.hpp"
#include "test_controller/test_controller.hpp"

// The tests in this file are implementing example of chained-control for DiffDrive robot example:
// https://github.com/ros-controls/roadmap/blob/9f32e215a84347aee0b519cb24d081f23bbbb224/design_drafts/cascade_control.md#motivation-purpose-and-use
// The controller have the names as stated in figure, but they are simply forwarding values without
// functionality that their name would suggest

class TestControllerChainingWithControllerManager;

class TestableTestChainableController : public test_chainable_controller::TestChainableController
{
  friend TestControllerChainingWithControllerManager;

  FRIEND_TEST(TestControllerChainingWithControllerManager, test_chained_controllers);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_auto_switch_to_chained_mode);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_activation_error_handling);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_activation_switching_error_handling);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_deactivation_error_handling);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager, test_chained_controllers_adding_in_random_order);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_valid_and_rejected_subset);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_all_config_uses_actual_loans);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_state_only_export_rollback);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_hook_exception_clears_state);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_regex_sees_activating_exports);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_persists_fallback_activation_claims);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_rolls_back_exports_on_asap_timeout);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_rolls_back_exports_on_non_asap_timeout);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_rolls_back_exports_on_perform_rejection);
};

class TestableControllerManager : public controller_manager::ControllerManager
{
  friend TestControllerChainingWithControllerManager;

  FRIEND_TEST(
    TestControllerChainingWithControllerManagerAndChainedControllersParameter,
    test_cm_reading_chained_controllers_parameter);
  FRIEND_TEST(
    TestControllerChainingWithControllerManagerAndChainedControllersParameter,
    test_cm_reading_chained_controllers_parameter_failure_group0);
  FRIEND_TEST(
    TestControllerChainingWithControllerManagerAndChainedControllersParameter,
    test_cm_reading_chained_controllers_parameter_failure_wrong_type);
  FRIEND_TEST(
    TestControllerChainingWithControllerManagerAndChainedControllersParameter,
    test_cm_reading_chained_controllers_parameter_failure_duplicated_controller);

  FRIEND_TEST(TestControllerChainingWithControllerManager, test_chained_controllers);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_auto_switch_to_chained_mode);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_activation_error_handling);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_activation_switching_error_handling);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_chained_controllers_deactivation_error_handling);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager, test_chained_controllers_adding_in_random_order);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_valid_and_rejected_subset);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_all_config_uses_actual_loans);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_state_only_export_rollback);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_hook_exception_clears_state);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_regex_sees_activating_exports);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_persists_fallback_activation_claims);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_rolls_back_exports_on_asap_timeout);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_rolls_back_exports_on_non_asap_timeout);
  FRIEND_TEST(
    TestControllerChainingWithControllerManager,
    test_check_claimed_reference_interfaces_rolls_back_exports_on_perform_rejection);

public:
  TestableControllerManager(
    std::unique_ptr<hardware_interface::ResourceManager> resource_manager,
    std::shared_ptr<rclcpp::Executor> executor,
    const std::string & manager_node_name = "controller_manager",
    const std::string & node_namespace = "",
    const rclcpp::NodeOptions & node_options = controller_manager::get_cm_node_options())
  : controller_manager::ControllerManager(
      std::move(resource_manager), executor, manager_node_name, node_namespace, node_options)
  {
  }
  TestableControllerManager(
    std::shared_ptr<rclcpp::Executor> executor, const std::string & urdf,
    bool activate_all_hw_components, const std::string & manager_node_name = "controller_manager",
    const std::string & node_namespace = "",
    const rclcpp::NodeOptions & options = controller_manager::get_cm_node_options())
  : ControllerManager(
      executor, urdf, activate_all_hw_components, manager_node_name, node_namespace, options)
  {
  }
};

class TestControllerChainingWithControllerManager
: public ControllerManagerFixture<TestableControllerManager>,
  public testing::WithParamInterface<Strictness>
{
public:
  void SetUp()
  {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    const std::regex velocity_pattern(R"(velocity\s*=\s*"-?[0-9]+(\.[0-9]+)?")");
    const std::string velocity_replacement = R"(velocity="10000.0")";
    const std::string diffbot_urdf_large_limits = std::regex_replace(
      ros2_control_test_assets::diffbot_urdf, velocity_pattern, velocity_replacement);

    rclcpp::NodeOptions node_options{};
    cm_ = std::make_shared<TestableControllerManager>(
      executor_, diffbot_urdf_large_limits, true, TEST_CM_NAME, "", node_options);

    run_updater_ = false;
  }

  void SetupControllers()
  {
    test_param = GetParam();

    pid_left_wheel_controller = std::make_shared<TestableTestChainableController>();
    pid_right_wheel_controller = std::make_shared<TestableTestChainableController>();
    diff_drive_controller = std::make_shared<TestableTestChainableController>();
    diff_drive_controller_two = std::make_shared<TestableTestChainableController>();
    position_tracking_controller = std::make_shared<test_controller::TestController>();
    position_tracking_controller_two = std::make_shared<test_controller::TestController>();
    odom_publisher_controller = std::make_shared<test_controller::TestController>();
    sensor_fusion_controller = std::make_shared<TestableTestChainableController>();
    robot_localization_controller = std::make_shared<TestableTestChainableController>();
    all_state_broadcaster = std::make_shared<test_controller::TestController>();

    // configure Left Wheel controller
    controller_interface::InterfaceConfiguration pid_left_cmd_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL, {"wheel_left/velocity"}};
    controller_interface::InterfaceConfiguration pid_left_state_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL, {"wheel_left/velocity"}};
    pid_left_wheel_controller->set_command_interface_configuration(pid_left_cmd_ifs_cfg);
    pid_left_wheel_controller->set_state_interface_configuration(pid_left_state_ifs_cfg);
    pid_left_wheel_controller->set_reference_interface_names({"velocity"});

    // configure Right Wheel controller
    controller_interface::InterfaceConfiguration pid_right_cmd_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL, {"wheel_right/velocity"}};
    controller_interface::InterfaceConfiguration pid_right_state_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL, {"wheel_right/velocity"}};
    pid_right_wheel_controller->set_command_interface_configuration(pid_right_cmd_ifs_cfg);
    pid_right_wheel_controller->set_state_interface_configuration(pid_right_state_ifs_cfg);
    pid_right_wheel_controller->set_reference_interface_names({"velocity"});

    // configure Diff Drive controller
    controller_interface::InterfaceConfiguration diff_drive_cmd_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {std::string(PID_LEFT_WHEEL) + "/velocity", std::string(PID_RIGHT_WHEEL) + "/velocity"}};
    controller_interface::InterfaceConfiguration diff_drive_state_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {"wheel_left/velocity", "wheel_right/velocity"}};
    diff_drive_controller->set_command_interface_configuration(diff_drive_cmd_ifs_cfg);
    diff_drive_controller->set_state_interface_configuration(diff_drive_state_ifs_cfg);
    diff_drive_controller->set_reference_interface_names({"vel_x", "vel_y", "rot_z"});
    diff_drive_controller->set_exported_state_interface_names({"odom_x", "odom_y"});

    // configure Diff Drive Two controller (Has same command interfaces as Diff Drive controller)
    diff_drive_controller_two->set_command_interface_configuration(diff_drive_cmd_ifs_cfg);
    diff_drive_controller_two->set_state_interface_configuration(diff_drive_state_ifs_cfg);
    diff_drive_controller_two->set_reference_interface_names({"vel_x", "vel_y", "rot_z"});
    diff_drive_controller_two->set_exported_state_interface_names({"odom_x", "odom_y"});

    // configure Position Tracking controller
    controller_interface::InterfaceConfiguration position_tracking_cmd_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {std::string(DIFF_DRIVE_CONTROLLER) + "/vel_x",
       std::string(DIFF_DRIVE_CONTROLLER) + "/vel_y"}};
    // in this simple example "vel_x" == "velocity left wheel" and "vel_y" == "velocity right wheel"
    position_tracking_controller->set_command_interface_configuration(
      position_tracking_cmd_ifs_cfg);

    // configure Odometry Publisher controller
    controller_interface::InterfaceConfiguration odom_and_fusion_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {std::string(DIFF_DRIVE_CONTROLLER) + "/odom_x",
       std::string(DIFF_DRIVE_CONTROLLER) + "/odom_y"}};
    odom_publisher_controller->set_state_interface_configuration(odom_and_fusion_ifs_cfg);

    // configure sensor fusion controller
    sensor_fusion_controller->set_imu_sensor_name("base_imu");
    sensor_fusion_controller->set_state_interface_configuration(odom_and_fusion_ifs_cfg);
    sensor_fusion_controller->set_exported_state_interface_names({"odom_x", "odom_y", "yaw"});

    // configure Robot Localization controller
    controller_interface::InterfaceConfiguration odom_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {std::string(SENSOR_FUSION_CONTROLLER) + "/odom_x",
       std::string(SENSOR_FUSION_CONTROLLER) + "/odom_y",
       std::string(SENSOR_FUSION_CONTROLLER) + "/yaw"}};
    robot_localization_controller->set_state_interface_configuration(odom_ifs_cfg);
    robot_localization_controller->set_exported_state_interface_names({"actual_pose"});

    // configure Position Tracking controller Two
    controller_interface::InterfaceConfiguration position_tracking_state_ifs_cfg = {
      controller_interface::interface_configuration_type::INDIVIDUAL,
      {std::string(ROBOT_LOCALIZATION_CONTROLLER) + "/actual_pose"}};
    // in this simple example "vel_x" == "velocity left wheel" and "vel_y" == "velocity right wheel"
    position_tracking_controller_two->set_command_interface_configuration(
      position_tracking_cmd_ifs_cfg);
    position_tracking_controller_two->set_state_interface_configuration(
      position_tracking_state_ifs_cfg);

    // Use ALL state interfaces
    all_state_broadcaster->set_state_interface_configuration(
      {controller_interface::interface_configuration_type::ALL, {}});
    all_state_broadcaster->set_command_interface_configuration(
      {controller_interface::interface_configuration_type::NONE, {}});
  }

  void CheckIfControllersAreAddedCorrectly()
  {
    EXPECT_EQ(10u, cm_->get_loaded_controllers().size());
    EXPECT_EQ(2, pid_left_wheel_controller.use_count());
    EXPECT_EQ(2, pid_right_wheel_controller.use_count());
    EXPECT_EQ(2, diff_drive_controller.use_count());
    EXPECT_EQ(2, diff_drive_controller_two.use_count());
    EXPECT_EQ(2, position_tracking_controller.use_count());
    EXPECT_EQ(2, sensor_fusion_controller.use_count());
    EXPECT_EQ(2, robot_localization_controller.use_count());
    EXPECT_EQ(2, odom_publisher_controller.use_count());
    EXPECT_EQ(2, position_tracking_controller_two.use_count());
    EXPECT_EQ(2, all_state_broadcaster.use_count());

    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      pid_left_wheel_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      pid_right_wheel_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      diff_drive_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      diff_drive_controller_two->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      position_tracking_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      sensor_fusion_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      robot_localization_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      odom_publisher_controller->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      position_tracking_controller_two->get_lifecycle_state().id());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
      all_state_broadcaster->get_lifecycle_state().id());
  }

  // order or controller configuration is not important therefore we can reuse the same method
  void ConfigureAndCheckControllers()
  {
    // Store initial values of command interfaces
    size_t number_of_cmd_itfs = cm_->resource_manager_->command_interface_keys().size();
    size_t number_of_state_itfs = cm_->resource_manager_->state_interface_keys().size();

    // configure chainable controller and check exported interfaces
    cm_->configure_controller(PID_LEFT_WHEEL);
    EXPECT_EQ(
      pid_left_wheel_controller->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 1);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs);
    for (const auto & interface : {"pid_left_wheel_controller/velocity"})
    {
      EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_available(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
    }

    cm_->configure_controller(PID_RIGHT_WHEEL);
    EXPECT_EQ(
      pid_right_wheel_controller->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 2);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs);
    for (const auto & interface : {"pid_right_wheel_controller/velocity"})
    {
      EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_available(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
    }

    cm_->configure_controller(DIFF_DRIVE_CONTROLLER);
    for (auto & x : cm_->resource_manager_->available_state_interfaces())
    {
      RCLCPP_ERROR_STREAM(cm_->get_logger(), x);
    }
    EXPECT_EQ(
      diff_drive_controller->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 5);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 2);
    for (const auto & interface :
         {"diff_drive_controller/vel_x", "diff_drive_controller/vel_y",
          "diff_drive_controller/rot_z"})
    {
      EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_available(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
    }
    for (const auto & interface : {"diff_drive_controller/odom_x", "diff_drive_controller/odom_y"})
    {
      EXPECT_TRUE(cm_->resource_manager_->state_interface_exists(interface));
      EXPECT_FALSE(cm_->resource_manager_->state_interface_is_available(interface));
    }

    cm_->configure_controller(DIFF_DRIVE_CONTROLLER_TWO);
    EXPECT_EQ(
      diff_drive_controller_two->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 8);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 4);
    for (const auto & interface :
         {"diff_drive_controller/vel_x", "diff_drive_controller/vel_y",
          "diff_drive_controller/rot_z"})
    {
      EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_available(interface));
      EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
    }
    for (const auto & interface : {"diff_drive_controller/odom_x", "diff_drive_controller/odom_y"})
    {
      EXPECT_TRUE(cm_->resource_manager_->state_interface_exists(interface));
      EXPECT_FALSE(cm_->resource_manager_->state_interface_is_available(interface));
    }

    cm_->configure_controller(POSITION_TRACKING_CONTROLLER);
    EXPECT_EQ(
      position_tracking_controller->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 8);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 4);

    cm_->configure_controller(SENSOR_FUSION_CONTROLLER);
    EXPECT_EQ(
      position_tracking_controller->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 8);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 7);

    cm_->configure_controller(ROBOT_LOCALIZATION_CONTROLLER);
    EXPECT_EQ(
      position_tracking_controller->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 8);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 8);

    cm_->configure_controller(ODOM_PUBLISHER_CONTROLLER);
    EXPECT_EQ(
      position_tracking_controller->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 8);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 8);

    cm_->configure_controller(POSITION_TRACKING_CONTROLLER_TWO);
    EXPECT_EQ(
      position_tracking_controller_two->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 8);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 8);

    cm_->configure_controller(ALL_STATE_BROADCASTER);
    EXPECT_EQ(
      all_state_broadcaster->get_lifecycle_state().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(cm_->resource_manager_->command_interface_keys().size(), number_of_cmd_itfs + 8);
    EXPECT_EQ(cm_->resource_manager_->state_interface_keys().size(), number_of_state_itfs + 8);
  }

  template <
    typename T, typename std::enable_if<
                  std::is_convertible<T *, controller_interface::ControllerInterfaceBase *>::value,
                  T>::type * = nullptr>
  void SetToChainedModeAndMakeInterfacesAvailable(
    std::shared_ptr<T> & controller, const std::string & controller_name,
    const std::vector<std::string> & exported_state_interfaces,
    const std::vector<std::string> & reference_interfaces)
  {
    if (!exported_state_interfaces.empty() || !reference_interfaces.empty())
    {
      controller->set_chained_mode(true);
      EXPECT_TRUE(controller->is_in_chained_mode());
      if (!reference_interfaces.empty())
      {
        // make reference interface command_interfaces available
        cm_->resource_manager_->make_controller_reference_interfaces_available(controller_name);
        for (const auto & interface : reference_interfaces)
        {
          EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
          EXPECT_TRUE(cm_->resource_manager_->command_interface_is_available(interface));
          EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
        }
      }
      if (!exported_state_interfaces.empty())
      {
        // make state interface state_interfaces available
        cm_->resource_manager_->make_controller_exported_state_interfaces_available(
          controller_name);
        for (const auto & interface : exported_state_interfaces)
        {
          EXPECT_TRUE(cm_->resource_manager_->state_interface_exists(interface));
          EXPECT_TRUE(cm_->resource_manager_->state_interface_is_available(interface));
        }
      }
    }
  }

  template <
    typename T, typename std::enable_if<
                  std::is_convertible<T *, controller_interface::ControllerInterfaceBase *>::value,
                  T>::type * = nullptr>
  void check_after_de_activate(
    std::shared_ptr<T> & controller, const std::vector<std::string> & claimed_command_itfs,
    size_t expected_internal_counter, const controller_interface::return_type expected_return,
    bool deactivated, bool claimed_interfaces_from_hw = false)
  {
    for (const auto & interface : claimed_command_itfs)
    {
      EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
      // successful xor deactivated
      if ((expected_return == controller_interface::return_type::OK) != deactivated)
      {
        EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface))
          << "The interface :'" << interface << "' should exist but it does not";
        EXPECT_TRUE(cm_->resource_manager_->command_interface_is_claimed(interface))
          << "The interface :'" << interface << "' should be claimed but it is not claimed";
      }
      else
      {
        if (claimed_interfaces_from_hw)
        {
          EXPECT_TRUE(cm_->resource_manager_->command_interface_is_available(interface))
            << "The interface : " << interface << " should be available but it is not available";
        }
        else
        {
          EXPECT_FALSE(cm_->resource_manager_->command_interface_is_available(interface))
            << "The interface : " << interface << " shouldn't be available but it is available";
        }
        EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
      }
    }
    if (expected_internal_counter != 0)
    {
      ASSERT_EQ(controller->internal_counter, expected_internal_counter);
    }
  }

  template <
    typename T, typename std::enable_if<
                  std::is_convertible<T *, controller_interface::ControllerInterfaceBase *>::value,
                  T>::type * = nullptr>
  void ActivateAndCheckController(
    std::shared_ptr<T> & controller, const std::string & controller_name,
    const std::vector<std::string> & claimed_command_itfs, size_t expected_internal_counter = 0u,
    const controller_interface::return_type expected_return = controller_interface::return_type::OK,
    const std::future_status expected_future_status = std::future_status::timeout)
  {
    switch_test_controllers(
      {controller_name}, {}, test_param.strictness, expected_future_status, expected_return);
    check_after_de_activate(
      controller, claimed_command_itfs, expected_internal_counter, expected_return, false);
  }

  void ActivateController(
    const std::string & controller_name,
    const controller_interface::return_type expected_return = controller_interface::return_type::OK,
    const std::future_status expected_future_status = std::future_status::timeout)
  {
    switch_test_controllers(
      {controller_name}, {}, test_param.strictness, expected_future_status, expected_return);
  }

  template <
    typename T, typename std::enable_if<
                  std::is_convertible<T *, controller_interface::ControllerInterfaceBase *>::value,
                  T>::type * = nullptr>
  void DeactivateAndCheckController(
    std::shared_ptr<T> & controller, const std::string & controller_name,
    const std::vector<std::string> & claimed_command_itfs, size_t expected_internal_counter = 0u,
    const bool claimed_interfaces_from_hw = false,
    const controller_interface::return_type expected_return = controller_interface::return_type::OK,
    const std::future_status expected_future_status = std::future_status::timeout)
  {
    switch_test_controllers(
      {}, {controller_name}, test_param.strictness, expected_future_status, expected_return);
    check_after_de_activate(
      controller, claimed_command_itfs, expected_internal_counter, expected_return, true,
      claimed_interfaces_from_hw);
  }

  void DeactivateController(
    const std::string & controller_name,
    const controller_interface::return_type expected_return = controller_interface::return_type::OK,
    const std::future_status expected_future_status = std::future_status::timeout)
  {
    switch_test_controllers(
      {}, {controller_name}, test_param.strictness, expected_future_status, expected_return);
  }

  void UpdateAllControllerAndCheck(
    const std::vector<double> & reference, size_t exp_internal_counter_pos_ctrl)
  {
    // test value that could cause bad-memory access --> cleaner error during writing tests
    ASSERT_EQ(reference.size(), 2u);

    position_tracking_controller->external_commands_for_testing_[0] = reference[0];
    position_tracking_controller->external_commands_for_testing_[1] = reference[1];

    cm_->update(time_, rclcpp::Duration::from_seconds(0.01));
    cm_->resource_manager_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));

    // check if all controllers are updated
    ASSERT_EQ(odom_publisher_controller->internal_counter, exp_internal_counter_pos_ctrl);
    ASSERT_EQ(robot_localization_controller->internal_counter, exp_internal_counter_pos_ctrl + 2);
    ASSERT_EQ(sensor_fusion_controller->internal_counter, exp_internal_counter_pos_ctrl + 4);
    ASSERT_EQ(position_tracking_controller->internal_counter, exp_internal_counter_pos_ctrl + 6);
    ASSERT_EQ(diff_drive_controller->internal_counter, exp_internal_counter_pos_ctrl + 8);
    ASSERT_EQ(pid_left_wheel_controller->internal_counter, exp_internal_counter_pos_ctrl + 12);
    ASSERT_EQ(pid_right_wheel_controller->internal_counter, exp_internal_counter_pos_ctrl + 10);

    // check if values are set properly in controllers
    ASSERT_EQ(
      diff_drive_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
      reference[0]);  // command from Position to
    ASSERT_EQ(
      diff_drive_controller->ordered_exported_reference_interfaces_[1]->get_optional().value(),
      reference[1]);  // DiffDrive is forwarded

    // Command of DiffDrive controller are references of PID controllers
    EXP_LEFT_WHEEL_REF = chained_ctrl_calculation(reference[0], EXP_LEFT_WHEEL_HW_STATE);
    EXP_RIGHT_WHEEL_REF = chained_ctrl_calculation(reference[1], EXP_RIGHT_WHEEL_HW_STATE);
    ASSERT_EQ(
      diff_drive_controller->command_interfaces_[0].get_optional().value(), EXP_LEFT_WHEEL_REF);
    ASSERT_EQ(
      diff_drive_controller->command_interfaces_[1].get_optional().value(), EXP_RIGHT_WHEEL_REF);
    ASSERT_EQ(
      pid_left_wheel_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
      EXP_LEFT_WHEEL_REF);
    ASSERT_EQ(
      pid_right_wheel_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
      EXP_RIGHT_WHEEL_REF);

    EXP_STATE_ODOM_X = chained_estimate_calculation(reference[0], EXP_LEFT_WHEEL_HW_STATE);
    EXP_STATE_ODOM_Y = chained_estimate_calculation(reference[1], EXP_RIGHT_WHEEL_HW_STATE);
    ASSERT_EQ(sensor_fusion_controller->ordered_exported_state_interfaces_.size(), 3u);
    ASSERT_EQ(robot_localization_controller->get_state_interface_data().size(), 3u);
    ASSERT_EQ(robot_localization_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);
    ASSERT_EQ(robot_localization_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);
    ASSERT_EQ(odom_publisher_controller->get_state_interface_data().size(), 2u);
    ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);
    ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);

    EXP_LEFT_WHEEL_CMD = chained_ctrl_calculation(EXP_LEFT_WHEEL_REF, EXP_LEFT_WHEEL_HW_STATE);
    EXP_LEFT_WHEEL_HW_STATE = hardware_calculation(EXP_LEFT_WHEEL_CMD);
    ASSERT_EQ(
      pid_left_wheel_controller->command_interfaces_[0].get_optional().value(), EXP_LEFT_WHEEL_CMD);
    ASSERT_EQ(
      pid_left_wheel_controller->state_interfaces_[0].get_optional().value(),
      EXP_LEFT_WHEEL_HW_STATE);
    // DiffDrive uses the same state
    ASSERT_EQ(
      diff_drive_controller->state_interfaces_[0].get_optional().value(), EXP_LEFT_WHEEL_HW_STATE);
    // The state doesn't change wrt to any data from the hardware calculation
    ASSERT_EQ(robot_localization_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);
    ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);

    EXP_RIGHT_WHEEL_CMD = chained_ctrl_calculation(EXP_RIGHT_WHEEL_REF, EXP_RIGHT_WHEEL_HW_STATE);
    EXP_RIGHT_WHEEL_HW_STATE = hardware_calculation(EXP_RIGHT_WHEEL_CMD);
    ASSERT_EQ(
      pid_right_wheel_controller->command_interfaces_[0].get_optional().value(),
      EXP_RIGHT_WHEEL_CMD);
    ASSERT_EQ(
      pid_right_wheel_controller->state_interfaces_[0].get_optional().value(),
      EXP_RIGHT_WHEEL_HW_STATE);
    // DiffDrive uses the same state
    ASSERT_EQ(
      diff_drive_controller->state_interfaces_[1].get_optional().value(), EXP_RIGHT_WHEEL_HW_STATE);
    // The state doesn't change wrt to any data from the hardware calculation
    ASSERT_EQ(robot_localization_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);
    ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);
  }

  // check data propagation through controllers and if individual controllers are working
  double chained_ctrl_calculation(double reference, double state) { return reference - state; }
  double chained_estimate_calculation(double reference, double state)
  {
    return (reference - state) * test_chainable_controller::CONTROLLER_DT;
  }
  double hardware_calculation(double command) { return command / 2.0; }

  // set controllers' names
  static constexpr char PID_LEFT_WHEEL[] = "pid_left_wheel_controller";
  static constexpr char PID_RIGHT_WHEEL[] = "pid_right_wheel_controller";
  static constexpr char DIFF_DRIVE_CONTROLLER[] = "diff_drive_controller";
  static constexpr char DIFF_DRIVE_CONTROLLER_TWO[] = "diff_drive_controller_two";
  static constexpr char POSITION_TRACKING_CONTROLLER[] = "position_tracking_controller";
  static constexpr char SENSOR_FUSION_CONTROLLER[] = "sensor_fusion_controller";
  static constexpr char ROBOT_LOCALIZATION_CONTROLLER[] = "robot_localization_controller";
  static constexpr char ODOM_PUBLISHER_CONTROLLER[] = "odometry_publisher_controller";
  static constexpr char POSITION_TRACKING_CONTROLLER_TWO[] = "position_tracking_controller_two";
  static constexpr char ALL_STATE_BROADCASTER[] = "all_state_broadcaster";

  const std::vector<std::string> PID_LEFT_WHEEL_REFERENCE_INTERFACES = {
    "pid_left_wheel_controller/velocity"};
  const std::vector<std::string> PID_RIGHT_WHEEL_REFERENCE_INTERFACES = {
    "pid_right_wheel_controller/velocity"};
  const std::vector<std::string> DIFF_DRIVE_REFERENCE_INTERFACES = {
    "diff_drive_controller/vel_x", "diff_drive_controller/vel_y", "diff_drive_controller/rot_z"};
  const std::vector<std::string> DIFF_DRIVE_STATE_INTERFACES = {
    "diff_drive_controller/odom_x", "diff_drive_controller/odom_y"};
  const std::vector<std::string> SENSOR_FUSION_ESIMTATED_INTERFACES = {
    "sensor_fusion_controller/odom_x", "sensor_fusion_controller/odom_y",
    "sensor_fusion_controller/yaw"};

  const std::vector<std::string> PID_LEFT_WHEEL_CLAIMED_INTERFACES = {"wheel_left/velocity"};
  const std::vector<std::string> PID_RIGHT_WHEEL_CLAIMED_INTERFACES = {"wheel_right/velocity"};
  const std::vector<std::string> DIFF_DRIVE_CLAIMED_INTERFACES = {
    "pid_left_wheel_controller/velocity", "pid_right_wheel_controller/velocity"};
  const std::vector<std::string> POSITION_CONTROLLER_CLAIMED_INTERFACES = {
    "diff_drive_controller/vel_x", "diff_drive_controller/vel_y"};

  // controllers objects
  std::shared_ptr<TestableTestChainableController> pid_left_wheel_controller;
  std::shared_ptr<TestableTestChainableController> pid_right_wheel_controller;
  std::shared_ptr<TestableTestChainableController> diff_drive_controller;
  std::shared_ptr<TestableTestChainableController> diff_drive_controller_two;
  std::shared_ptr<TestableTestChainableController> sensor_fusion_controller;
  std::shared_ptr<TestableTestChainableController> robot_localization_controller;
  std::shared_ptr<test_controller::TestController> odom_publisher_controller;
  std::shared_ptr<test_controller::TestController> position_tracking_controller;
  std::shared_ptr<test_controller::TestController> position_tracking_controller_two;
  std::shared_ptr<test_controller::TestController> all_state_broadcaster;

  testing::WithParamInterface<Strictness>::ParamType test_param;

  // expected values for tests - shared between multiple test runs
  double EXP_LEFT_WHEEL_CMD = 0.0;
  double EXP_LEFT_WHEEL_HW_STATE = 0.0;
  double EXP_RIGHT_WHEEL_CMD = 0.0;
  double EXP_RIGHT_WHEEL_HW_STATE = 0.0;
  double EXP_LEFT_WHEEL_REF = 0.0;
  double EXP_RIGHT_WHEEL_REF = 0.0;
  double EXP_STATE_ODOM_X = 0.0;
  double EXP_STATE_ODOM_Y = 0.0;

  // Expected behaviors struct used in chaining activation/deactivation tests
  struct ExpectedBehaviorStruct
  {
    controller_interface::return_type return_type;
    std::future_status future_status;
    uint8_t state;
  };
};

// The tests are implementing example of chained-control for DiffDrive robot shown here:
// https://github.com/ros-controls/roadmap/blob/9f32e215a84347aee0b519cb24d081f23bbbb224/design_drafts/cascade_control.md#motivation-purpose-and-use
// The controller have the names as stated in figure, but they are simply forwarding values without
// functionality that their name would suggest
TEST_P(TestControllerChainingWithControllerManager, test_chained_controllers)
{
  SetupControllers();

  // add all controllers - CONTROLLERS HAVE TO ADDED IN EXECUTION ORDER
  cm_->add_controller(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller_two, DIFF_DRIVE_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_left_wheel_controller, PID_LEFT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_right_wheel_controller, PID_RIGHT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller_two, POSITION_TRACKING_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    all_state_broadcaster, ALL_STATE_BROADCASTER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  CheckIfControllersAreAddedCorrectly();

  ConfigureAndCheckControllers();

  SetToChainedModeAndMakeInterfacesAvailable(
    pid_left_wheel_controller, PID_LEFT_WHEEL, {}, PID_LEFT_WHEEL_REFERENCE_INTERFACES);
  SetToChainedModeAndMakeInterfacesAvailable(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, {}, PID_RIGHT_WHEEL_REFERENCE_INTERFACES);
  SetToChainedModeAndMakeInterfacesAvailable(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_STATE_INTERFACES,
    DIFF_DRIVE_REFERENCE_INTERFACES);
  SetToChainedModeAndMakeInterfacesAvailable(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, SENSOR_FUSION_ESIMTATED_INTERFACES, {});

  EXPECT_THROW(
    cm_->resource_manager_->make_controller_reference_interfaces_available(
      POSITION_TRACKING_CONTROLLER),
    std::out_of_range);

  // Set ControllerManager into Debug-Mode output to have detailed output on updating controllers
  cm_->get_logger().set_level(rclcpp::Logger::Level::Debug);

  // Before starting check that the internal counters are set to zero
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 0u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 0u);
  ASSERT_EQ(diff_drive_controller->internal_counter, 0u);
  ASSERT_EQ(diff_drive_controller_two->internal_counter, 0u);
  ASSERT_EQ(position_tracking_controller->internal_counter, 0u);
  ASSERT_EQ(sensor_fusion_controller->internal_counter, 0u);
  ASSERT_EQ(odom_publisher_controller->internal_counter, 0u);
  ASSERT_EQ(robot_localization_controller->internal_counter, 0u);

  // activate controllers - CONTROLLERS HAVE TO ADDED REVERSE EXECUTION ORDER
  // (otherwise, interface will be missing)
  ActivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 1u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 1u);
  ActivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 1u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 1u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 3u);

  // Diff-Drive Controller claims the reference interfaces of PID controllers
  ActivateAndCheckController(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_CLAIMED_INTERFACES, 1u);
  ASSERT_EQ(diff_drive_controller->internal_counter, 1u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 3u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 5u);

  // Position-Tracking Controller uses reference interfaces of Diff-Drive Controller
  ActivateAndCheckController(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    POSITION_CONTROLLER_CLAIMED_INTERFACES, 1u);
  ASSERT_EQ(position_tracking_controller->internal_counter, 1u);
  ASSERT_EQ(diff_drive_controller->internal_counter, 3u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 5u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 7u);

  // Sensor Controller uses exported state interfaces of Diff-Drive Controller and IMU
  ActivateAndCheckController(sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 1u);
  ASSERT_EQ(sensor_fusion_controller->internal_counter, 1u);
  ASSERT_EQ(position_tracking_controller->internal_counter, 3u);
  ASSERT_EQ(diff_drive_controller->internal_counter, 5u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 7u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 9u);

  // Robot localization Controller uses exported state interfaces of Diff-Drive Controller
  ActivateAndCheckController(robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER, {}, 1u);
  ASSERT_EQ(robot_localization_controller->internal_counter, 1u);
  ASSERT_EQ(sensor_fusion_controller->internal_counter, 3u);
  ASSERT_EQ(position_tracking_controller->internal_counter, 5u);
  ASSERT_EQ(diff_drive_controller->internal_counter, 7u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 9u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 11u);

  // Odometry Publisher Controller uses exported state interfaces of Diff-Drive Controller
  ActivateAndCheckController(odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER, {}, 1u);
  // 'rot_z' reference interface is not claimed
  for (const auto & interface : {"diff_drive_controller/rot_z"})
  {
    EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
    EXPECT_TRUE(cm_->resource_manager_->command_interface_is_available(interface));
    EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
  }
  ASSERT_EQ(odom_publisher_controller->internal_counter, 1u);
  ASSERT_EQ(robot_localization_controller->internal_counter, 3u);
  ASSERT_EQ(sensor_fusion_controller->internal_counter, 5u);
  ASSERT_EQ(position_tracking_controller->internal_counter, 7u);
  ASSERT_EQ(diff_drive_controller->internal_counter, 9u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 11u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 13u);

  // update controllers
  std::vector<double> reference = {32.0, 128.0};

  // update 'Position Tracking' controller
  for (auto & value : diff_drive_controller->ordered_exported_reference_interfaces_)
  {
    ASSERT_EQ(value->get_optional().value(), 0.0);  // default reference values are 0.0
  }
  position_tracking_controller->external_commands_for_testing_[0] = reference[0];
  position_tracking_controller->external_commands_for_testing_[1] = reference[1];
  const rclcpp::Time zero_time(0, 0, RCL_ROS_TIME);
  position_tracking_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(position_tracking_controller->internal_counter, 8u);

  ASSERT_EQ(
    diff_drive_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
    reference[0]);  // position_controller
  ASSERT_EQ(
    diff_drive_controller->ordered_exported_reference_interfaces_[1]->get_optional().value(),
    reference[1]);  // is pass-through

  // update 'Diff Drive' Controller
  diff_drive_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(diff_drive_controller->internal_counter, 10u);
  // default reference values are 0.0 - they should be changed now
  EXP_LEFT_WHEEL_REF = chained_ctrl_calculation(reference[0], EXP_LEFT_WHEEL_HW_STATE);    // 32-0
  EXP_RIGHT_WHEEL_REF = chained_ctrl_calculation(reference[1], EXP_RIGHT_WHEEL_HW_STATE);  // 128-0
  ASSERT_EQ(
    pid_left_wheel_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
    EXP_LEFT_WHEEL_REF);
  ASSERT_EQ(
    pid_right_wheel_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
    EXP_RIGHT_WHEEL_REF);

  // run the update cycles of the robot localization and odom publisher controller
  sensor_fusion_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(sensor_fusion_controller->internal_counter, 6u);
  robot_localization_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(robot_localization_controller->internal_counter, 4u);
  odom_publisher_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(odom_publisher_controller->internal_counter, 2u);
  EXP_STATE_ODOM_X =
    chained_estimate_calculation(reference[0], EXP_LEFT_WHEEL_HW_STATE);  // 32-0 / dt
  EXP_STATE_ODOM_Y =
    chained_estimate_calculation(reference[1], EXP_RIGHT_WHEEL_HW_STATE);  // 128-0 / dt
  ASSERT_EQ(robot_localization_controller->get_state_interface_data().size(), 3u);
  ASSERT_EQ(robot_localization_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);
  ASSERT_EQ(robot_localization_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);
  ASSERT_EQ(odom_publisher_controller->get_state_interface_data().size(), 2u);
  ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);
  ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);

  // update PID controllers that are writing to hardware
  pid_left_wheel_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 14u);
  pid_right_wheel_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 12u);

  // update hardware ('read' is  sufficient for test hardware)
  cm_->resource_manager_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
  // 32 - 0
  EXP_LEFT_WHEEL_CMD = chained_ctrl_calculation(EXP_LEFT_WHEEL_REF, EXP_LEFT_WHEEL_HW_STATE);
  // 32 / 2
  EXP_LEFT_WHEEL_HW_STATE = hardware_calculation(EXP_LEFT_WHEEL_CMD);
  ASSERT_EQ(
    pid_left_wheel_controller->command_interfaces_[0].get_optional().value(), EXP_LEFT_WHEEL_CMD);
  ASSERT_EQ(
    pid_left_wheel_controller->state_interfaces_[0].get_optional().value(),
    EXP_LEFT_WHEEL_HW_STATE);
  // DiffDrive uses the same state
  ASSERT_EQ(
    diff_drive_controller->state_interfaces_[0].get_optional().value(), EXP_LEFT_WHEEL_HW_STATE);
  // The state doesn't change wrt to any data from the hardware calculation
  ASSERT_EQ(robot_localization_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);
  ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[0], EXP_STATE_ODOM_X);

  // 128 - 0
  EXP_RIGHT_WHEEL_CMD = chained_ctrl_calculation(EXP_RIGHT_WHEEL_REF, EXP_RIGHT_WHEEL_HW_STATE);
  // 128 / 2
  EXP_RIGHT_WHEEL_HW_STATE = hardware_calculation(EXP_RIGHT_WHEEL_CMD);
  ASSERT_EQ(
    pid_right_wheel_controller->command_interfaces_[0].get_optional().value(), EXP_RIGHT_WHEEL_CMD);
  ASSERT_EQ(
    pid_right_wheel_controller->state_interfaces_[0].get_optional().value(),
    EXP_RIGHT_WHEEL_HW_STATE);
  ASSERT_EQ(odom_publisher_controller->internal_counter, 2u);
  ASSERT_EQ(sensor_fusion_controller->internal_counter, 6u);
  ASSERT_EQ(robot_localization_controller->internal_counter, 4u);
  // DiffDrive uses the same state
  ASSERT_EQ(
    diff_drive_controller->state_interfaces_[1].get_optional().value(), EXP_RIGHT_WHEEL_HW_STATE);
  // The state doesn't change wrt to any data from the hardware calculation
  ASSERT_EQ(robot_localization_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);
  ASSERT_EQ(odom_publisher_controller->get_state_interface_data()[1], EXP_STATE_ODOM_Y);

  // update all controllers at once and see that all have expected values --> also checks the order
  // of controller execution

  reference = {1024.0, 4096.0};
  UpdateAllControllerAndCheck(reference, 3u);

  // TODO(destogl): Add here also slow disabling of controllers

  // TODO(destogl): Activate test parameter use
}

TEST_P(
  TestControllerChainingWithControllerManager, test_chained_controllers_auto_switch_to_chained_mode)
{
  SetupControllers();

  // add all controllers - CONTROLLERS HAVE TO ADDED IN EXECUTION ORDER
  cm_->add_controller(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller_two, DIFF_DRIVE_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_left_wheel_controller, PID_LEFT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_right_wheel_controller, PID_RIGHT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller_two, POSITION_TRACKING_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    all_state_broadcaster, ALL_STATE_BROADCASTER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  CheckIfControllersAreAddedCorrectly();

  ConfigureAndCheckControllers();

  // Set ControllerManager into Debug-Mode output to have detailed output on updating controllers
  cm_->get_logger().set_level(rclcpp::Logger::Level::Debug);
  rclcpp::get_logger("ControllerManager::utils").set_level(rclcpp::Logger::Level::Debug);

  // at beginning controllers are not in chained mode
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());

  // still not in chained mode because no preceding controller is activated
  ActivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 1u);
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());

  // DiffDrive (preceding) controller is activated --> PID controller in chained mode
  ActivateAndCheckController(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_CLAIMED_INTERFACES, 1u);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());

  // PositionController is activated --> all following controller in chained mode
  ActivateAndCheckController(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    POSITION_CONTROLLER_CLAIMED_INTERFACES, 1u);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_TRUE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  for (const auto & interface : {"diff_drive_controller/vel_x", "diff_drive_controller/vel_y"})
  {
    EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
    EXPECT_TRUE(cm_->resource_manager_->command_interface_is_available(interface));
    EXPECT_TRUE(cm_->resource_manager_->command_interface_is_claimed(interface));
  }
  for (const auto & interface : {"diff_drive_controller/odom_x", "diff_drive_controller/odom_y"})
  {
    EXPECT_TRUE(cm_->resource_manager_->state_interface_exists(interface));
    EXPECT_TRUE(cm_->resource_manager_->state_interface_is_available(interface));
  }

  // Sensor fusion Controller uses exported state interfaces of Diff-Drive Controller and IMU
  ActivateAndCheckController(sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 1u);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_TRUE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());

  // Robot localization Controller uses exported state interfaces of sensor fusion Controller
  ActivateAndCheckController(robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER, {}, 1u);

  // Odometry Publisher Controller uses exported state interfaces of Diff-Drive Controller
  ActivateAndCheckController(odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER, {}, 1u);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_TRUE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  ASSERT_EQ(robot_localization_controller->internal_counter, 3u);
  ASSERT_EQ(odom_publisher_controller->internal_counter, 1u);

  UpdateAllControllerAndCheck({32.0, 128.0}, 2u);
  UpdateAllControllerAndCheck({1024.0, 4096.0}, 3u);

  // Test switch 'from chained mode' when controllers are deactivated

  // PositionController is deactivated --> DiffDrive controller still continues in chained mode
  // As the DiffDriveController is in chained mode, right now we tend to also deactivate
  // the other controllers that rely on the DiffDriveController exported interfaces
  DeactivateAndCheckController(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    POSITION_CONTROLLER_CLAIMED_INTERFACES, 10u, true);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  // SensorFusionController continues to stay in the chained mode as it is still using the state
  // interfaces
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the robot localization controller and see that the sensor fusion controller is still
  // active but not in the chained mode
  DeactivateAndCheckController(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER, {}, 8u, true);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the odometry publisher controller
  DeactivateAndCheckController(odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER, {}, 8u, true);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the sensor_fusion controller and see that the diff_drive_controller is still active
  // but not in the chained mode
  DeactivateAndCheckController(sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 14u, true);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the diff_drive_controller as all it's following controllers that uses it's
  // interfaces are deactivated
  DeactivateAndCheckController(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_CLAIMED_INTERFACES, 20u, true);
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());

  // all controllers are deactivated --> chained mode is not changed
  DeactivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 26u, true);
  DeactivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 26u, true);
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());
}

TEST_P(
  TestControllerChainingWithControllerManager, test_chained_controllers_activation_error_handling)
{
  SetupControllers();

  // add all controllers - CONTROLLERS HAVE TO ADDED IN EXECUTION ORDER
  cm_->add_controller(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller_two, DIFF_DRIVE_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_left_wheel_controller, PID_LEFT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_right_wheel_controller, PID_RIGHT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller_two, POSITION_TRACKING_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    all_state_broadcaster, ALL_STATE_BROADCASTER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  CheckIfControllersAreAddedCorrectly();

  ConfigureAndCheckControllers();

  // Set ControllerManager into Debug-Mode output to have detailed output on updating controllers
  cm_->get_logger().set_level(rclcpp::Logger::Level::Debug);
  rclcpp::get_logger("ControllerManager::utils").set_level(rclcpp::Logger::Level::Debug);

  // at beginning controllers are not in chained mode
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());

  // Test Case 1: Trying to activate a preceding controller when following controller
  // is not activated --> return error (If STRICT); Preceding controller is still inactive.

  static std::unordered_map<int32_t, ExpectedBehaviorStruct> expected = {
    {controller_manager_msgs::srv::SwitchController::Request::STRICT,
     {controller_interface::return_type::ERROR, std::future_status::ready,
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE}},
    {controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT,
     {controller_interface::return_type::OK, std::future_status::timeout,
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE}}};

  // Attempt to activate preceding controller (diff-drive controller) with no check
  ActivateController(
    DIFF_DRIVE_CONTROLLER, expected.at(test_param.strictness).return_type,
    std::future_status::ready);

  // Check if the controller activated (Should not be activated)
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());

  ActivateController(
    SENSOR_FUSION_CONTROLLER, expected.at(test_param.strictness).return_type,
    std::future_status::ready);
  // Check if the controller activated (Should not be activated)
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());

  // Test Case 2: Try to activate a preceding controller the same time when trying to
  // deactivate a following controller (using switch_controller function)
  // --> return error; preceding controller is not activated,
  // BUT following controller IS deactivated

  // Activate and check the following controllers:
  // (pid_left_wheel_controller) (pid_right_wheel_controller)
  ActivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 1u);

  // Attempt to activate a preceding controller (diff-drive controller + remaining)
  // while trying to deactivate a following controller
  switch_test_controllers(
    {DIFF_DRIVE_CONTROLLER, ODOM_PUBLISHER_CONTROLLER, SENSOR_FUSION_CONTROLLER}, {PID_RIGHT_WHEEL},
    test_param.strictness, expected.at(test_param.strictness).future_status,
    expected.at(test_param.strictness).return_type);

  // Preceding controller should stay deactivated and following controller
  // should be deactivated (if BEST_EFFORT)
  // If STRICT, preceding controller should stay deactivated and following controller
  // should stay activated
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_chained_controllers_activation_switching_error_handling)
{
  // Test Case 3: In terms of current implementation.
  // Example: Need two diff drive controllers, one should be deactivated,
  // and the other should be activated. Following controller should stay in activated state.
  SetupControllers();

  // add all controllers - CONTROLLERS HAVE TO ADDED IN EXECUTION ORDER
  cm_->add_controller(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller_two, DIFF_DRIVE_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_left_wheel_controller, PID_LEFT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_right_wheel_controller, PID_RIGHT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller_two, POSITION_TRACKING_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    all_state_broadcaster, ALL_STATE_BROADCASTER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  CheckIfControllersAreAddedCorrectly();

  ConfigureAndCheckControllers();

  // Set ControllerManager into Debug-Mode output to have detailed output on updating controllers
  cm_->get_logger().set_level(rclcpp::Logger::Level::Debug);
  rclcpp::get_logger("ControllerManager::utils").set_level(rclcpp::Logger::Level::Debug);

  // Activate the following controller and the preceding controllers
  ActivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 1u);
  ActivateAndCheckController(robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER, {}, 1u);
  ActivateAndCheckController(odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER, {}, 1u);
  ActivateAndCheckController(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    POSITION_CONTROLLER_CLAIMED_INTERFACES, 1u);

  // Verify that the other preceding controller is deactivated (diff_drive_controller_two) and other
  // depending controllers are active
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller_two->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    robot_localization_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    position_tracking_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    position_tracking_controller_two->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    all_state_broadcaster->get_lifecycle_state().id());

  // Deactivate position_tracking_controller and activate position_tracking_controller_two
  switch_test_controllers(
    {POSITION_TRACKING_CONTROLLER_TWO, ALL_STATE_BROADCASTER}, {POSITION_TRACKING_CONTROLLER},
    test_param.strictness, std::future_status::timeout, controller_interface::return_type::OK);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    position_tracking_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    position_tracking_controller_two->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    all_state_broadcaster->get_lifecycle_state().id());

  // Now deactivate the position_tracking_controller_two and it should be in inactive state
  switch_test_controllers(
    {}, {POSITION_TRACKING_CONTROLLER_TWO, ALL_STATE_BROADCASTER}, test_param.strictness,
    std::future_status::timeout, controller_interface::return_type::OK);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    position_tracking_controller_two->get_lifecycle_state().id());

  // Activate it again and deactivate it others to see if we can deactivate it in a group
  switch_test_controllers(
    {POSITION_TRACKING_CONTROLLER_TWO}, {}, test_param.strictness, std::future_status::timeout,
    controller_interface::return_type::OK);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    position_tracking_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    position_tracking_controller_two->get_lifecycle_state().id());

  // Deactivate the first preceding controller (diff_drive_controller) and
  // activate the other preceding controller (diff_drive_controller_two)
  switch_test_controllers(
    {DIFF_DRIVE_CONTROLLER_TWO},
    {POSITION_TRACKING_CONTROLLER_TWO, DIFF_DRIVE_CONTROLLER, SENSOR_FUSION_CONTROLLER,
     ROBOT_LOCALIZATION_CONTROLLER, ODOM_PUBLISHER_CONTROLLER},
    test_param.strictness, std::future_status::timeout, controller_interface::return_type::OK);

  // Following controllers should stay active
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_right_wheel_controller->get_lifecycle_state().id());
  // The original preceding controller (diff_drive_controller) should be inactive while
  // the other preceding controller should be active (diff_drive_controller_two)
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller_two->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    position_tracking_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    position_tracking_controller_two->get_lifecycle_state().id());

  // Activate all the controllers again in group and deactivate the diff_drive_controller_two
  switch_test_controllers(
    {POSITION_TRACKING_CONTROLLER_TWO, DIFF_DRIVE_CONTROLLER, SENSOR_FUSION_CONTROLLER,
     ROBOT_LOCALIZATION_CONTROLLER, ODOM_PUBLISHER_CONTROLLER, ALL_STATE_BROADCASTER},
    {DIFF_DRIVE_CONTROLLER_TWO}, test_param.strictness, std::future_status::timeout,
    controller_interface::return_type::OK);

  // Now configure a second all state broadcaster and see if it succeeds

  auto all_state_broadcaster_two = std::make_shared<test_controller::TestController>();

  all_state_broadcaster_two->set_state_interface_configuration(
    {controller_interface::interface_configuration_type::ALL, {}});
  all_state_broadcaster_two->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::NONE, {}});
  {
    ControllerManagerRunner cm_runner(this);
    cm_->add_controller(
      all_state_broadcaster_two, "all_state_broadcaster_two",
      test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller("all_state_broadcaster_two"));
  }

  // Following controllers should stay active
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_right_wheel_controller->get_lifecycle_state().id());
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_TRUE(diff_drive_controller->is_in_chained_mode());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller_two->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    all_state_broadcaster->get_lifecycle_state().id());
  // This is false, because it only uses the state interfaces and exposes state interfaces
  EXPECT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    robot_localization_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    position_tracking_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    position_tracking_controller_two->get_lifecycle_state().id());
}

TEST_P(
  TestControllerChainingWithControllerManager, test_chained_controllers_deactivation_error_handling)
{
  SetupControllers();

  // add all controllers - CONTROLLERS HAVE TO ADDED IN EXECUTION ORDER
  cm_->add_controller(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller_two, DIFF_DRIVE_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_left_wheel_controller, PID_LEFT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_right_wheel_controller, PID_RIGHT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller_two, POSITION_TRACKING_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    all_state_broadcaster, ALL_STATE_BROADCASTER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  CheckIfControllersAreAddedCorrectly();

  ConfigureAndCheckControllers();

  // Set ControllerManager into Debug-Mode output to have detailed output on updating controllers
  cm_->get_logger().set_level(rclcpp::Logger::Level::Debug);
  rclcpp::get_logger("ControllerManager::utils").set_level(rclcpp::Logger::Level::Debug);

  // at beginning controllers are not in chained mode
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());

  // Activate following controllers
  ActivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 1u);

  // Test Case 5: Deactivating a preceding controller that is not active --> return error;
  // all controller stay in the same state

  // There is different error and timeout behavior depending on strictness
  static std::unordered_map<int32_t, ExpectedBehaviorStruct> expected = {
    {controller_manager_msgs::srv::SwitchController::Request::STRICT,
     {controller_interface::return_type::ERROR, std::future_status::ready,
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE}},
    {controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT,
     {controller_interface::return_type::OK, std::future_status::timeout,
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE}}};

  // Verify preceding controller (diff_drive_controller) is inactive
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Attempt to deactivate inactive controller (diff_drive_controller)
  DeactivateController(
    DIFF_DRIVE_CONTROLLER, expected.at(test_param.strictness).return_type,
    std::future_status::ready);
  DeactivateController(
    SENSOR_FUSION_CONTROLLER, expected.at(test_param.strictness).return_type,
    std::future_status::ready);
  DeactivateController(
    ODOM_PUBLISHER_CONTROLLER, expected.at(test_param.strictness).return_type,
    std::future_status::ready);
  DeactivateController(
    ROBOT_LOCALIZATION_CONTROLLER, expected.at(test_param.strictness).return_type,
    std::future_status::ready);

  // Check to see preceding controller (diff_drive_controller) is still inactive and
  // following controllers (pid_left_wheel_controller) (pid_left_wheel_controller) are still active
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_right_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Test Case 6: following controller is deactivated but preceding controller will be activated
  // --> return error; controllers stay in the same state

  switch_test_controllers(
    {DIFF_DRIVE_CONTROLLER}, {PID_LEFT_WHEEL, PID_RIGHT_WHEEL}, test_param.strictness,
    expected.at(test_param.strictness).future_status,
    expected.at(test_param.strictness).return_type);

  // Preceding controller should stay deactivated and following controller
  // should be deactivated (if BEST_EFFORT)
  // If STRICT, preceding controller should stay deactivated and following controller
  // should stay activated
  EXPECT_EQ(
    expected.at(test_param.strictness).state,
    pid_right_wheel_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    expected.at(test_param.strictness).state,
    pid_left_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());

  // Test Case 7: following controller deactivation but preceding controller is active
  // --> return error; controllers stay in the same state as they were

  // Activate all controllers for this test
  ActivateController(
    PID_LEFT_WHEEL, expected.at(test_param.strictness).return_type,
    expected.at(test_param.strictness).future_status);
  ActivateController(
    PID_RIGHT_WHEEL, expected.at(test_param.strictness).return_type,
    expected.at(test_param.strictness).future_status);
  ActivateController(
    DIFF_DRIVE_CONTROLLER, controller_interface::return_type::OK, std::future_status::timeout);

  // Expect all controllers to be active
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_right_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());

  // Attempt to deactivate following controllers
  switch_test_controllers(
    {}, {PID_LEFT_WHEEL, PID_RIGHT_WHEEL}, test_param.strictness, std::future_status::ready,
    expected.at(test_param.strictness).return_type);

  // All controllers should still be active
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_right_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());

  // Attempt to deactivate a following controller
  switch_test_controllers(
    {}, {PID_RIGHT_WHEEL}, test_param.strictness, std::future_status::ready,
    expected.at(test_param.strictness).return_type);

  // All controllers should still be active
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_chained_controllers_deactivation_switching_error_handling)
{
  SetupControllers();

  // add all controllers - CONTROLLERS HAVE TO ADDED IN EXECUTION ORDER
  cm_->add_controller(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller_two, DIFF_DRIVE_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_left_wheel_controller, PID_LEFT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_right_wheel_controller, PID_RIGHT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller_two, POSITION_TRACKING_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    all_state_broadcaster, ALL_STATE_BROADCASTER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  CheckIfControllersAreAddedCorrectly();

  ConfigureAndCheckControllers();
  // Set ControllerManager into Debug-Mode output to have detailed output on updating controllers
  cm_->get_logger().set_level(rclcpp::Logger::Level::Debug);
  rclcpp::get_logger("ControllerManager::utils").set_level(rclcpp::Logger::Level::Debug);

  // at beginning controllers are not in chained mode
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());

  // Activate the following controller and the preceding controllers
  ActivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 1u);
  ActivateAndCheckController(robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER, {}, 1u);
  ActivateAndCheckController(odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER, {}, 1u);
  ActivateAndCheckController(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    POSITION_CONTROLLER_CLAIMED_INTERFACES, 1u);

  // check once active that they are in chained mode
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());

  // Verify that initially all of them are in active state
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_left_wheel_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    pid_right_wheel_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    robot_localization_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    position_tracking_controller->get_lifecycle_state().id());

  // There is different error and timeout behavior depending on strictness
  static std::unordered_map<int32_t, ExpectedBehaviorStruct> expected = {
    {controller_manager_msgs::srv::SwitchController::Request::STRICT,
     {controller_interface::return_type::ERROR, std::future_status::ready,
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE}},
    {controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT,
     {controller_interface::return_type::OK, std::future_status::ready,
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE}}};

  // Test switch 'from chained mode' when controllers are deactivated and possible combination of
  // disabling controllers that use reference/state interfaces of the other controller. This is
  // important to check that deactivation is not trigger irrespective of the type
  // (reference/state) interface that is shared among the other controllers

  // PositionController is deactivated --> DiffDrive controller still continues in chained mode
  // As the DiffDriveController is in chained mode, right now we tend to also deactivate
  // the other controllers that rely on the DiffDriveController expected interfaces
  DeactivateAndCheckController(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    POSITION_CONTROLLER_CLAIMED_INTERFACES, 2u, true);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(diff_drive_controller->is_in_chained_mode());
  EXPECT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  // SensorFusionController continues to stay in the chained mode as it is still using the state
  // interfaces
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // DiffDrive (preceding) controller is activated --> PID controller in chained mod
  // Let's try to deactivate the diff_drive_control, it should fail as there are still other
  // controllers that use it's resources
  DeactivateController(
    DIFF_DRIVE_CONTROLLER, expected.at(test_param.strictness).return_type,
    expected.at(test_param.strictness).future_status);
  check_after_de_activate(
    diff_drive_controller, DIFF_DRIVE_CLAIMED_INTERFACES, 0u,
    controller_interface::return_type::ERROR, true, true);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  EXPECT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Trying to deactivate the sensor fusion controller, however, it won't be deactivated as the
  // robot localization controller is still active
  DeactivateAndCheckController(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 0u, true,
    expected.at(test_param.strictness).return_type,
    expected.at(test_param.strictness).future_status);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  EXPECT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the robot localization controller and see that the sensor fusion controller is still
  // active but not in the chained mode
  DeactivateAndCheckController(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER, {}, 0u);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the sensor_fusion controller and this should be successful as there are no other
  // controllers using it's interfaces
  DeactivateAndCheckController(sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 0u);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  ASSERT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the odometry publisher controller and now the diff_drive should continue active but
  // not in chained mode
  DeactivateAndCheckController(odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER, {}, 0u);
  EXPECT_TRUE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_TRUE(pid_right_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());

  // Deactivate the diff_drive_controller as all it's following controllers that uses it's
  // interfaces are deactivated
  DeactivateAndCheckController(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_CLAIMED_INTERFACES, 0u, true);
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());

  // all controllers are deactivated --> chained mode is not changed
  DeactivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 0u, true);
  DeactivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 0u, true);
  EXPECT_FALSE(pid_left_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(pid_right_wheel_controller->is_in_chained_mode());
  EXPECT_FALSE(diff_drive_controller->is_in_chained_mode());
  ASSERT_FALSE(sensor_fusion_controller->is_in_chained_mode());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    diff_drive_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    sensor_fusion_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    odom_publisher_controller->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    robot_localization_controller->get_lifecycle_state().id());
}

TEST_P(TestControllerChainingWithControllerManager, test_chained_controllers_adding_in_random_order)
{
  SetupControllers();

  // add all controllers in random order to test the sorting
  cm_->add_controller(
    pid_left_wheel_controller, PID_LEFT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    pid_right_wheel_controller, PID_RIGHT_WHEEL,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    diff_drive_controller_two, DIFF_DRIVE_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    sensor_fusion_controller, SENSOR_FUSION_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    position_tracking_controller_two, POSITION_TRACKING_CONTROLLER_TWO,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    all_state_broadcaster, ALL_STATE_BROADCASTER,
    test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);

  CheckIfControllersAreAddedCorrectly();

  ConfigureAndCheckControllers();

  SetToChainedModeAndMakeInterfacesAvailable(
    pid_left_wheel_controller, PID_LEFT_WHEEL, {}, PID_LEFT_WHEEL_REFERENCE_INTERFACES);
  SetToChainedModeAndMakeInterfacesAvailable(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, {}, PID_RIGHT_WHEEL_REFERENCE_INTERFACES);
  SetToChainedModeAndMakeInterfacesAvailable(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_STATE_INTERFACES,
    DIFF_DRIVE_REFERENCE_INTERFACES);

  EXPECT_THROW(
    cm_->resource_manager_->make_controller_reference_interfaces_available(
      POSITION_TRACKING_CONTROLLER),
    std::out_of_range);

  // Set ControllerManager into Debug-Mode output to have detailed output on updating controllers
  cm_->get_logger().set_level(rclcpp::Logger::Level::Debug);

  // activate controllers - CONTROLLERS HAVE TO ADDED REVERSE EXECUTION ORDER
  // (otherwise, interface will be missing)
  ActivateAndCheckController(
    pid_left_wheel_controller, PID_LEFT_WHEEL, PID_LEFT_WHEEL_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(
    pid_right_wheel_controller, PID_RIGHT_WHEEL, PID_RIGHT_WHEEL_CLAIMED_INTERFACES, 1u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 3u);

  // Diff-Drive Controller claims the reference interfaces of PID controllers
  ActivateAndCheckController(
    diff_drive_controller, DIFF_DRIVE_CONTROLLER, DIFF_DRIVE_CLAIMED_INTERFACES, 1u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 3u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 5u);

  // Position-Tracking Controller uses reference interfaces of Diff-Drive Controller
  ActivateAndCheckController(
    position_tracking_controller, POSITION_TRACKING_CONTROLLER,
    POSITION_CONTROLLER_CLAIMED_INTERFACES, 1u);
  ActivateAndCheckController(sensor_fusion_controller, SENSOR_FUSION_CONTROLLER, {}, 1u);
  ActivateAndCheckController(robot_localization_controller, ROBOT_LOCALIZATION_CONTROLLER, {}, 1u);
  ActivateAndCheckController(odom_publisher_controller, ODOM_PUBLISHER_CONTROLLER, {}, 1u);
  // 'rot_z' reference interface is not claimed
  for (const auto & interface : {"diff_drive_controller/rot_z"})
  {
    EXPECT_TRUE(cm_->resource_manager_->command_interface_exists(interface));
    EXPECT_TRUE(cm_->resource_manager_->command_interface_is_available(interface));
    EXPECT_FALSE(cm_->resource_manager_->command_interface_is_claimed(interface));
  }
  ASSERT_EQ(diff_drive_controller->internal_counter, 9u);
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 11u);
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 13u);

  // update controllers
  std::vector<double> reference = {32.0, 128.0};

  const rclcpp::Time zero_time(0, 0, RCL_ROS_TIME);
  sensor_fusion_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  robot_localization_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  odom_publisher_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));

  // update 'Position Tracking' controller
  for (auto & value : diff_drive_controller->ordered_exported_reference_interfaces_)
  {
    ASSERT_EQ(value->get_optional().value(), 0.0);  // default reference values are 0.0
  }
  position_tracking_controller->external_commands_for_testing_[0] = reference[0];
  position_tracking_controller->external_commands_for_testing_[1] = reference[1];
  position_tracking_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(position_tracking_controller->internal_counter, 8u);

  ASSERT_EQ(
    diff_drive_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
    reference[0]);  // position_controller
  ASSERT_EQ(
    diff_drive_controller->ordered_exported_reference_interfaces_[1]->get_optional().value(),
    reference[1]);  // is pass-through

  // update 'Diff Drive' Controller
  diff_drive_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(diff_drive_controller->internal_counter, 10u);
  // default reference values are 0.0 - they should be changed now
  EXP_LEFT_WHEEL_REF = chained_ctrl_calculation(reference[0], EXP_LEFT_WHEEL_HW_STATE);    // 32-0
  EXP_RIGHT_WHEEL_REF = chained_ctrl_calculation(reference[1], EXP_RIGHT_WHEEL_HW_STATE);  // 128-0
  ASSERT_EQ(
    pid_left_wheel_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
    EXP_LEFT_WHEEL_REF);
  ASSERT_EQ(
    pid_right_wheel_controller->ordered_exported_reference_interfaces_[0]->get_optional().value(),
    EXP_RIGHT_WHEEL_REF);

  // update PID controllers that are writing to hardware
  pid_left_wheel_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(pid_left_wheel_controller->internal_counter, 14u);
  pid_right_wheel_controller->update(zero_time, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(pid_right_wheel_controller->internal_counter, 12u);

  // update hardware ('read' is  sufficient for test hardware)
  cm_->resource_manager_->read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
  // 32 - 0
  EXP_LEFT_WHEEL_CMD = chained_ctrl_calculation(EXP_LEFT_WHEEL_REF, EXP_LEFT_WHEEL_HW_STATE);
  // 32 / 2
  EXP_LEFT_WHEEL_HW_STATE = hardware_calculation(EXP_LEFT_WHEEL_CMD);
  ASSERT_EQ(
    pid_left_wheel_controller->command_interfaces_[0].get_optional().value(), EXP_LEFT_WHEEL_CMD);
  ASSERT_EQ(
    pid_left_wheel_controller->state_interfaces_[0].get_optional().value(),
    EXP_LEFT_WHEEL_HW_STATE);
  // DiffDrive uses the same state
  ASSERT_EQ(
    diff_drive_controller->state_interfaces_[0].get_optional().value(), EXP_LEFT_WHEEL_HW_STATE);

  // 128 - 0
  EXP_RIGHT_WHEEL_CMD = chained_ctrl_calculation(EXP_RIGHT_WHEEL_REF, EXP_RIGHT_WHEEL_HW_STATE);
  // 128 / 2
  EXP_RIGHT_WHEEL_HW_STATE = hardware_calculation(EXP_RIGHT_WHEEL_CMD);
  ASSERT_EQ(
    pid_right_wheel_controller->command_interfaces_[0].get_optional().value(), EXP_RIGHT_WHEEL_CMD);
  ASSERT_EQ(
    pid_right_wheel_controller->state_interfaces_[0].get_optional().value(),
    EXP_RIGHT_WHEEL_HW_STATE);
  // DiffDrive uses the same state
  ASSERT_EQ(
    diff_drive_controller->state_interfaces_[1].get_optional().value(), EXP_RIGHT_WHEEL_HW_STATE);

  // update all controllers at once and see that all have expected values --> also checks the order
  // of controller execution

  reference = {1024.0, 4096.0};
  UpdateAllControllerAndCheck(reference, 3u);
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_chained_controllers_activation_with_mutually_claimed_interfaces)
{
  static constexpr char CONTROLLER_A[] = "chainable_controller_a";
  static constexpr char CONTROLLER_B[] = "chainable_controller_b";
  auto controller_a = std::make_shared<TestableTestChainableController>();
  auto controller_b = std::make_shared<TestableTestChainableController>();

  // A writes B's reference interface and B reads A's exported state interface, so both claims
  // order A before B and the activation check must not follow them in a circle
  controller_a->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(CONTROLLER_B) + "/reference"}});
  controller_a->set_exported_state_interface_names({"estimate"});
  controller_b->set_state_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(CONTROLLER_A) + "/estimate"}});
  controller_b->set_reference_interface_names({"reference"});

  // add the controllers against their execution order to test the sorting
  cm_->add_controller(
    controller_b, CONTROLLER_B, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    controller_a, CONTROLLER_A, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  EXPECT_EQ(controller_interface::return_type::OK, cm_->configure_controller(CONTROLLER_A));
  EXPECT_EQ(controller_interface::return_type::OK, cm_->configure_controller(CONTROLLER_B));

  switch_test_controllers({CONTROLLER_A, CONTROLLER_B}, {}, GetParam().strictness);

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, controller_a->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, controller_b->get_lifecycle_state().id());
  EXPECT_TRUE(controller_b->is_in_chained_mode());

  const auto controllers = cm_->get_loaded_controllers();
  ASSERT_EQ(controllers.size(), 2u);
  EXPECT_EQ(controllers[0].info.name, CONTROLLER_A);
  EXPECT_EQ(controllers[1].info.name, CONTROLLER_B);
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_independent_controllers_keep_load_order_after_configure)
{
  // Enough names that an unordered (hash-based) iteration is very unlikely to match load order
  const std::vector<std::string> load_order = {"zeta_ctrl",  "alpha_ctrl", "omega_ctrl",
                                               "beta_ctrl",  "kappa_ctrl", "delta_ctrl",
                                               "sigma_ctrl", "gamma_ctrl"};
  std::vector<std::shared_ptr<test_controller::TestController>> controllers;
  for (const auto & name : load_order)
  {
    controllers.push_back(std::make_shared<test_controller::TestController>());
    cm_->add_controller(controllers.back(), name, test_controller::TEST_CONTROLLER_CLASS_NAME);
  }
  for (const auto & name : load_order)
  {
    EXPECT_EQ(controller_interface::return_type::OK, cm_->configure_controller(name));
  }

  std::vector<std::string> update_order;
  for (const auto & ctrl : cm_->get_loaded_controllers())
  {
    update_order.push_back(ctrl.info.name);
  }
  EXPECT_EQ(update_order, load_order);
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_only_chained_controllers_are_reordered_independent_keep_load_order)
{
  static constexpr char PRECEDING[] = "chain_preceding_ctrl";
  static constexpr char FOLLOWING[] = "chain_following_ctrl";
  auto preceding = std::make_shared<test_controller::TestController>();
  auto following = std::make_shared<TestableTestChainableController>();
  // PRECEDING writes FOLLOWING's reference, so it must be updated before FOLLOWING
  preceding->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/reference"}});
  following->set_reference_interface_names({"reference"});

  // Load the chain against its execution order, interleaved with independent controllers
  const std::vector<std::string> independent = {"zeta_ctrl", "alpha_ctrl", "omega_ctrl",
                                                "beta_ctrl", "kappa_ctrl", "delta_ctrl"};
  std::vector<std::shared_ptr<test_controller::TestController>> independent_ctrls;
  auto add_independent = [&](const std::string & name)
  {
    independent_ctrls.push_back(std::make_shared<test_controller::TestController>());
    cm_->add_controller(
      independent_ctrls.back(), name, test_controller::TEST_CONTROLLER_CLASS_NAME);
  };
  add_independent(independent[0]);
  add_independent(independent[1]);
  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  add_independent(independent[2]);
  add_independent(independent[3]);
  cm_->add_controller(preceding, PRECEDING, test_controller::TEST_CONTROLLER_CLASS_NAME);
  add_independent(independent[4]);
  add_independent(independent[5]);

  // configure in load order (the reference interface is exported before it is claimed)
  for (const auto & name :
       {independent[0], independent[1], std::string(FOLLOWING), independent[2], independent[3],
        std::string(PRECEDING), independent[4], independent[5]})
  {
    EXPECT_EQ(controller_interface::return_type::OK, cm_->configure_controller(name));
  }

  std::vector<std::string> update_order;
  for (const auto & ctrl : cm_->get_loaded_controllers())
  {
    update_order.push_back(ctrl.info.name);
  }
  ASSERT_EQ(update_order.size(), independent.size() + 2u);

  // chain constraint is applied
  const auto pos = [&](const std::string & name)
  {
    return std::distance(
      update_order.begin(), std::find(update_order.begin(), update_order.end(), name));
  };
  EXPECT_LT(pos(PRECEDING), pos(FOLLOWING));

  // independent controllers are not reordered relative to each other
  std::vector<std::string> independent_order;
  std::copy_if(
    update_order.begin(), update_order.end(), std::back_inserter(independent_order),
    [&](const std::string & name)
    { return std::find(independent.begin(), independent.end(), name) != independent.end(); });
  EXPECT_EQ(independent_order, independent);
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_valid_and_rejected_subset)
{
  static constexpr char FOLLOWING[] = "following_jtc";
  static constexpr char PRECEDING_VEL_ONLY[] = "preceding_vel_only";
  static constexpr char PRECEDING_POS_VEL[] = "preceding_pos_vel";
  static constexpr char STATE_READER[] = "state_reader_ctrl";
  static constexpr char INDEPENDENT[] = "independent_ctrl";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding_vel_only = std::make_shared<test_controller::TestController>();
  auto preceding_pos_vel = std::make_shared<test_controller::TestController>();
  auto state_reader = std::make_shared<test_controller::TestController>();
  auto independent = std::make_shared<test_controller::TestController>();

  following->set_reference_interface_names({"position", "velocity", "effort"});
  following->set_exported_state_interface_names({"state_pos"});
  following->set_check_claimed_reference_interfaces_callback(
    [](const std::vector<std::string> & claimed)
    {
      const bool has_position =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/position") !=
        claimed.end();
      const bool has_velocity =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/velocity") !=
        claimed.end();
      return !has_velocity || has_position;
    });

  preceding_vel_only->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/velocity"}});

  preceding_pos_vel->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/position", std::string(FOLLOWING) + "/velocity"}});
  preceding_pos_vel->set_state_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/state_pos"}});

  state_reader->set_state_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/state_pos"}});

  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    preceding_vel_only, PRECEDING_VEL_ONLY, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    preceding_pos_vel, PRECEDING_POS_VEL, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(state_reader, STATE_READER, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(independent, INDEPENDENT, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_VEL_ONLY));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_POS_VEL));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(STATE_READER));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(INDEPENDENT));

  const bool is_strict =
    (GetParam().strictness == controller_manager_msgs::srv::SwitchController::Request::STRICT);

  // Activating inactive following + invalid preceding together:
  // STRICT rejects both and leaves reference interfaces unavailable;
  // BEST_EFFORT activates only following in non-chained mode.
  switch_test_controllers(
    {FOLLOWING, PRECEDING_VEL_ONLY}, {}, GetParam().strictness,
    is_strict ? std::future_status::ready : std::future_status::timeout,
    is_strict ? controller_interface::return_type::ERROR : controller_interface::return_type::OK);

  EXPECT_EQ(following->check_claimed_reference_interfaces_calls_, 1u);
  EXPECT_EQ(
    following->last_checked_reference_interfaces_,
    std::vector<std::string>({std::string(FOLLOWING) + "/velocity"}));
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    preceding_vel_only->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());
  if (is_strict)
  {
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, following->get_lifecycle_state().id());
    EXPECT_FALSE(
      cm_->resource_manager_->command_interface_is_available(std::string(FOLLOWING) + "/velocity"));
    switch_test_controllers({FOLLOWING}, {}, GetParam().strictness);
  }
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following->get_lifecycle_state().id());

  // State-only consumer must not trigger on_check_claimed_reference_interfaces.
  const size_t calls_before_state_reader = following->check_claimed_reference_interfaces_calls_;
  switch_test_controllers({STATE_READER}, {}, GetParam().strictness);
  EXPECT_EQ(following->check_claimed_reference_interfaces_calls_, calls_before_state_reader);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, state_reader->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());

  // Activating invalid preceding + independent controller while following is already active:
  // STRICT rejects both; BEST_EFFORT activates only independent and keeps following non-chained.
  switch_test_controllers(
    {PRECEDING_VEL_ONLY, INDEPENDENT}, {}, GetParam().strictness,
    is_strict ? std::future_status::ready : std::future_status::timeout,
    is_strict ? controller_interface::return_type::ERROR : controller_interface::return_type::OK);

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
    preceding_vel_only->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());
  EXPECT_EQ(
    is_strict ? lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE
              : lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    independent->get_lifecycle_state().id());

  // Activating valid preceding controller claiming both reference and exported state interfaces:
  // only reference interfaces are passed to on_check_claimed_reference_interfaces.
  switch_test_controllers({PRECEDING_POS_VEL}, {}, GetParam().strictness);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
    preceding_pos_vel->get_lifecycle_state().id());
  EXPECT_TRUE(following->is_in_chained_mode());
  EXPECT_THAT(
    following->last_checked_reference_interfaces_,
    ::testing::ElementsAre(
      std::string(FOLLOWING) + "/position", std::string(FOLLOWING) + "/velocity"));
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_multiple_preceding_and_partial_deactivation)
{
  static constexpr char FOLLOWING[] = "following_ctrl";
  static constexpr char PRECEDING_POS[] = "preceding_pos";
  static constexpr char PRECEDING_VEL[] = "preceding_vel";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding_pos = std::make_shared<test_controller::TestController>();
  auto preceding_vel = std::make_shared<test_controller::TestController>();

  following->set_reference_interface_names({"position", "velocity"});
  following->set_check_claimed_reference_interfaces_callback(
    [](const std::vector<std::string> & claimed)
    {
      const bool has_position =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/position") !=
        claimed.end();
      const bool has_velocity =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/velocity") !=
        claimed.end();
      return !has_velocity || has_position;
    });

  preceding_pos->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/position"}});
  preceding_vel->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/velocity"}});

  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding_pos, PRECEDING_POS, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding_vel, PRECEDING_VEL, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_POS));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_VEL));

  // Activating both preceding controllers together provides both position and velocity.
  switch_test_controllers({FOLLOWING, PRECEDING_POS, PRECEDING_VEL}, {}, GetParam().strictness);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_pos->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_vel->get_lifecycle_state().id());
  EXPECT_TRUE(following->is_in_chained_mode());
  EXPECT_THAT(
    following->last_checked_reference_interfaces_,
    ::testing::UnorderedElementsAre(
      std::string(FOLLOWING) + "/position", std::string(FOLLOWING) + "/velocity"));

  // Deactivating only preceding_pos leaves only velocity claimed -> rejected in both STRICT and
  // BEST_EFFORT (since the sole requested transition was refused).
  switch_test_controllers(
    {}, {PRECEDING_POS}, GetParam().strictness, std::future_status::ready,
    controller_interface::return_type::ERROR);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_pos->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_vel->get_lifecycle_state().id());
  EXPECT_TRUE(following->is_in_chained_mode());

  // Deactivating only preceding_vel leaves position claimed -> accepted, stays in chained mode.
  switch_test_controllers({}, {PRECEDING_VEL}, GetParam().strictness);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, preceding_vel->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_pos->get_lifecycle_state().id());
  EXPECT_TRUE(following->is_in_chained_mode());
  EXPECT_THAT(
    following->last_checked_reference_interfaces_,
    ::testing::ElementsAre(std::string(FOLLOWING) + "/position"));

  // Deactivating the last preceding controller leaves no references claimed -> check not called
  // and following controller leaves chained mode.
  const size_t calls_before_final_deact = following->check_claimed_reference_interfaces_calls_;
  switch_test_controllers({}, {PRECEDING_POS}, GetParam().strictness);
  EXPECT_EQ(following->check_claimed_reference_interfaces_calls_, calls_before_final_deact);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, preceding_pos->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_all_config_uses_actual_loans)
{
  static constexpr char ALL_CTRL[] = "all_cmd_ctrl";
  static constexpr char FOLLOWING[] = "following_all_check";
  static constexpr char PRECEDING_POS[] = "preceding_pos_all_check";
  static constexpr char PRECEDING_VEL[] = "preceding_vel_all_check";

  auto all_ctrl = std::make_shared<test_controller::TestController>();
  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding_pos = std::make_shared<test_controller::TestController>();
  auto preceding_vel = std::make_shared<test_controller::TestController>();

  all_ctrl->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::ALL, {}});
  following->set_reference_interface_names({"position", "velocity"});
  following->set_check_claimed_reference_interfaces_callback(
    [](const std::vector<std::string> & claimed)
    {
      const bool has_position =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/position") !=
        claimed.end();
      const bool has_velocity =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/velocity") !=
        claimed.end();
      return !has_velocity || has_position;
    });
  preceding_pos->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/position"}});
  preceding_vel->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/velocity"}});

  cm_->add_controller(all_ctrl, ALL_CTRL, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding_pos, PRECEDING_POS, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding_vel, PRECEDING_VEL, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(ALL_CTRL));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_POS));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_VEL));

  // Activate ALL_CTRL before FOLLOWING's reference interfaces exist.
  switch_test_controllers({ALL_CTRL}, {}, GetParam().strictness);
  ASSERT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, all_ctrl->get_lifecycle_state().id());

  // Activate FOLLOWING and both preceding controllers; ALL_CTRL never acquired FOLLOWING's refs.
  switch_test_controllers({FOLLOWING, PRECEDING_POS, PRECEDING_VEL}, {}, GetParam().strictness);
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_pos->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_vel->get_lifecycle_state().id());

  // Deactivating PRECEDING_POS leaves only PRECEDING_VEL claiming velocity (ALL_CTRL does not
  // hold FOLLOWING/position), so the check must reject it in both STRICT and BEST_EFFORT.
  switch_test_controllers(
    {}, {PRECEDING_POS}, GetParam().strictness, std::future_status::ready,
    controller_interface::return_type::ERROR);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_pos->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_vel->get_lifecycle_state().id());
  EXPECT_THAT(
    following->last_checked_reference_interfaces_,
    ::testing::ElementsAre(std::string(FOLLOWING) + "/velocity"));
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_state_only_export_rollback)
{
  static constexpr char PROVIDER_G[] = "provider_g";
  static constexpr char INTERMEDIATE_F[] = "intermediate_f";
  static constexpr char STATE_READER_S[] = "state_reader_s";

  auto provider_g = std::make_shared<TestableTestChainableController>();
  auto intermediate_f = std::make_shared<TestableTestChainableController>();
  auto state_reader_s = std::make_shared<test_controller::TestController>();

  provider_g->set_reference_interface_names({"position", "velocity"});
  provider_g->set_check_claimed_reference_interfaces_callback([](const std::vector<std::string> &)
                                                              { return false; });

  intermediate_f->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(PROVIDER_G) + "/velocity"}});
  intermediate_f->set_exported_state_interface_names({"state_out"});

  state_reader_s->set_state_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(INTERMEDIATE_F) + "/state_out"}});

  cm_->add_controller(
    provider_g, PROVIDER_G, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    intermediate_f, INTERMEDIATE_F, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(state_reader_s, STATE_READER_S, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PROVIDER_G));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(INTERMEDIATE_F));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(STATE_READER_S));

  switch_test_controllers({PROVIDER_G}, {}, GetParam().strictness);
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, provider_g->get_lifecycle_state().id());

  // Activating F and S makes F/state_out provisionally available before G rejects F.
  switch_test_controllers(
    {INTERMEDIATE_F, STATE_READER_S}, {}, GetParam().strictness, std::future_status::ready,
    controller_interface::return_type::ERROR);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, intermediate_f->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, state_reader_s->get_lifecycle_state().id());
  EXPECT_FALSE(cm_->resource_manager_->state_interface_is_available(
    std::string(INTERMEDIATE_F) + "/state_out"));
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_hook_exception_clears_state)
{
  static constexpr char FOLLOWING[] = "following_exc";
  static constexpr char PRECEDING[] = "preceding_exc";
  static constexpr char INDEPENDENT[] = "independent_exc";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding = std::make_shared<test_controller::TestController>();
  auto independent = std::make_shared<test_controller::TestController>();

  following->set_reference_interface_names({"velocity"});
  following->set_exported_state_interface_names({"state_out"});
  following->set_check_claimed_reference_interfaces_callback(
    [](const std::vector<std::string> &) -> bool { throw std::runtime_error("boom"); });
  preceding->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/velocity"}});

  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding, PRECEDING, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(independent, INDEPENDENT, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(INDEPENDENT));

  // Default handle_exceptions=true: exception returns ERROR and leaves CM usable.
  switch_test_controllers(
    {FOLLOWING, PRECEDING}, {}, GetParam().strictness, std::future_status::ready,
    controller_interface::return_type::ERROR);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, following->get_lifecycle_state().id());
  EXPECT_FALSE(
    cm_->resource_manager_->command_interface_is_available(std::string(FOLLOWING) + "/velocity"));
  EXPECT_FALSE(
    cm_->resource_manager_->state_interface_is_available(std::string(FOLLOWING) + "/state_out"));

  // Subsequent switch must succeed (request lists were cleared).
  switch_test_controllers({INDEPENDENT}, {}, GetParam().strictness);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, independent->get_lifecycle_state().id());
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_deactivation_veto_keeps_following_active)
{
  static constexpr char PROVIDER_G[] = "provider_g_deact";
  static constexpr char FOLLOWING_F[] = "following_f_deact";
  static constexpr char PRECEDING_P[] = "preceding_p_deact";
  static constexpr char PRECEDING_Q[] = "preceding_q_deact";

  auto provider_g = std::make_shared<TestableTestChainableController>();
  auto following_f = std::make_shared<TestableTestChainableController>();
  auto preceding_p = std::make_shared<test_controller::TestController>();
  auto preceding_q = std::make_shared<test_controller::TestController>();

  provider_g->set_reference_interface_names({"position", "velocity"});
  provider_g->set_check_claimed_reference_interfaces_callback(
    [](const std::vector<std::string> & claimed)
    {
      const bool has_position =
        std::find(claimed.begin(), claimed.end(), std::string(PROVIDER_G) + "/position") !=
        claimed.end();
      const bool has_velocity =
        std::find(claimed.begin(), claimed.end(), std::string(PROVIDER_G) + "/velocity") !=
        claimed.end();
      return !has_velocity || has_position;
    });
  following_f->set_reference_interface_names({"ref"});
  preceding_p->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING_F) + "/ref", std::string(PROVIDER_G) + "/position"}});
  preceding_q->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(PROVIDER_G) + "/velocity"}});

  cm_->add_controller(
    provider_g, PROVIDER_G, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(
    following_f, FOLLOWING_F, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding_p, PRECEDING_P, test_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding_q, PRECEDING_Q, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PROVIDER_G));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING_F));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_P));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_Q));

  switch_test_controllers(
    {PROVIDER_G, FOLLOWING_F, PRECEDING_P, PRECEDING_Q}, {}, GetParam().strictness);
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_p->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following_f->get_lifecycle_state().id());

  // Stopping P and F together must retain BOTH P and F when G vetoes velocity-only claims.
  switch_test_controllers(
    {}, {PRECEDING_P, FOLLOWING_F}, GetParam().strictness, std::future_status::ready,
    controller_interface::return_type::ERROR);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_p->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following_f->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_q->get_lifecycle_state().id());
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_regex_sees_activating_exports)
{
  static constexpr char FOLLOWING[] = "following_regex";
  static constexpr char PRECEDING[] = "preceding_regex";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding = std::make_shared<test_controller::TestController>();

  following->set_reference_interface_names({"position", "velocity"});
  following->set_check_claimed_reference_interfaces_callback(
    [](const std::vector<std::string> & claimed)
    {
      const bool has_position =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/position") !=
        claimed.end();
      const bool has_velocity =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/velocity") !=
        claimed.end();
      return !has_velocity || has_position;
    });
  preceding->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::REGEX,
     {std::string(FOLLOWING) + "/velocity"}});

  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding, PRECEDING, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING));

  const bool is_strict =
    (GetParam().strictness == controller_manager_msgs::srv::SwitchController::Request::STRICT);

  // Activating both together: PRECEDING uses REGEX, so FOLLOWING's exports must be provisionally
  // available during preflight so FOLLOWING sees and rejects the velocity-only claim.
  switch_test_controllers(
    {FOLLOWING, PRECEDING}, {}, GetParam().strictness,
    is_strict ? std::future_status::ready : std::future_status::timeout,
    is_strict ? controller_interface::return_type::ERROR : controller_interface::return_type::OK);

  EXPECT_EQ(following->check_claimed_reference_interfaces_calls_, 1u);
  EXPECT_THAT(
    following->last_checked_reference_interfaces_,
    ::testing::ElementsAre(std::string(FOLLOWING) + "/velocity"));
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, preceding->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());
  if (is_strict)
  {
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, following->get_lifecycle_state().id());
    EXPECT_FALSE(
      cm_->resource_manager_->command_interface_is_available(std::string(FOLLOWING) + "/velocity"));
  }
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_persists_fallback_activation_claims)
{
  static constexpr char FOLLOWING[] = "following_fb";
  static constexpr char PRECEDING_POS[] = "preceding_pos_fb";
  static constexpr char FAILING[] = "failing_fb";
  static constexpr char FALLBACK_VEL[] = "fallback_vel_fb";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding_pos = std::make_shared<test_controller::TestController>();
  auto failing = std::make_shared<TestableTestChainableController>();
  failing->set_reference_interface_names({"dummy"});
  auto fallback_vel = std::make_shared<test_controller::TestController>();

  following->set_reference_interface_names({"position", "velocity"});
  following->set_check_claimed_reference_interfaces_callback(
    [](const std::vector<std::string> & claimed)
    {
      const bool has_position =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/position") !=
        claimed.end();
      const bool has_velocity =
        std::find(claimed.begin(), claimed.end(), std::string(FOLLOWING) + "/velocity") !=
        claimed.end();
      return !has_velocity || has_position;
    });
  preceding_pos->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/position"}});
  fallback_vel->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/velocity"}});

  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding_pos, PRECEDING_POS, test_controller::TEST_CONTROLLER_CLASS_NAME);
  controller_manager::ControllerSpec failing_spec;
  failing_spec.c = failing;
  failing_spec.info.name = FAILING;
  failing_spec.info.type = test_chainable_controller::TEST_CONTROLLER_CLASS_NAME;
  failing_spec.info.fallback_controllers_names = {FALLBACK_VEL};
  cm_->add_controller(failing_spec);
  cm_->add_controller(fallback_vel, FALLBACK_VEL, test_controller::TEST_CONTROLLER_CLASS_NAME);

  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING_POS));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FALLBACK_VEL));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FAILING));

  switch_test_controllers({FOLLOWING, PRECEDING_POS, FAILING}, {}, GetParam().strictness);
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, following->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_pos->get_lifecycle_state().id());
  ASSERT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, failing->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, fallback_vel->get_lifecycle_state().id());

  // Force FAILING to return ERROR in update() so FALLBACK_VEL activates via the RT fallback path.
  failing->update_return_value = controller_interface::return_type::ERROR;
  cm_->update(time_, rclcpp::Duration::from_seconds(0.01));
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, failing->get_lifecycle_state().id());
  ASSERT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, fallback_vel->get_lifecycle_state().id());

  // Stopping PRECEDING_POS must see FALLBACK_VEL's persisted velocity claim and reject the switch.
  switch_test_controllers(
    {}, {PRECEDING_POS}, GetParam().strictness, std::future_status::ready,
    controller_interface::return_type::ERROR);
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, preceding_pos->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, fallback_vel->get_lifecycle_state().id());
  EXPECT_TRUE(following->is_in_chained_mode());
  EXPECT_THAT(
    following->last_checked_reference_interfaces_,
    ::testing::ElementsAre(std::string(FOLLOWING) + "/velocity"));
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_rolls_back_exports_on_asap_timeout)
{
  static constexpr char FOLLOWING[] = "following_asap_timeout";
  static constexpr char PRECEDING[] = "preceding_asap_timeout";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding = std::make_shared<test_controller::TestController>();
  following->set_reference_interface_names({"position"});
  following->set_exported_state_interface_names({"state"});
  preceding->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/position"}});

  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding, PRECEDING, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING));

  // Do not run update(), so the ASAP switch times out after provisional preflight exposure.
  ASSERT_EQ(
    controller_interface::return_type::ERROR, cm_->switch_controller(
                                                {FOLLOWING, PRECEDING}, {}, GetParam().strictness,
                                                true, rclcpp::Duration::from_nanoseconds(1)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, following->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, preceding->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());
  EXPECT_FALSE(
    cm_->resource_manager_->command_interface_is_available(std::string(FOLLOWING) + "/position"));
  EXPECT_FALSE(
    cm_->resource_manager_->state_interface_is_available(std::string(FOLLOWING) + "/state"));
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_rolls_back_exports_on_non_asap_timeout)
{
  static constexpr char FOLLOWING[] = "following_non_asap_timeout";
  static constexpr char PRECEDING[] = "preceding_non_asap_timeout";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding = std::make_shared<test_controller::TestController>();
  following->set_reference_interface_names({"position"});
  following->set_exported_state_interface_names({"state"});
  preceding->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/position"}});

  cm_->add_controller(following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  cm_->add_controller(preceding, PRECEDING, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(PRECEDING));

  // Do not run update(), so the non-ASAP switch times out waiting for ready_to_switch.
  ASSERT_EQ(
    controller_interface::return_type::ERROR, cm_->switch_controller(
                                                {FOLLOWING, PRECEDING}, {}, GetParam().strictness,
                                                false, rclcpp::Duration::from_nanoseconds(1)));

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, following->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, preceding->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());
  EXPECT_FALSE(
    cm_->resource_manager_->command_interface_is_available(std::string(FOLLOWING) + "/position"));
  EXPECT_FALSE(
    cm_->resource_manager_->state_interface_is_available(std::string(FOLLOWING) + "/state"));
}

TEST_P(
  TestControllerChainingWithControllerManager,
  test_check_claimed_reference_interfaces_rolls_back_exports_on_perform_rejection)
{
  const std::regex plugin_regex(R"((<plugin>.*?</plugin>\s*))");
  const std::string replacement = "$1<param name=\"fail_on_perform_mode_switch\">true</param>\n";
  const std::string failing_urdf =
    std::regex_replace(ros2_control_test_assets::minimal_robot_urdf, plugin_regex, replacement);

  auto failing_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto failing_cm = std::make_shared<TestableControllerManager>(
    failing_executor, failing_urdf, true, "failing_perform_cm", "", rclcpp::NodeOptions{});

  static constexpr char FOLLOWING[] = "following_perform_reject";
  static constexpr char PRECEDING[] = "preceding_perform_reject";

  auto following = std::make_shared<TestableTestChainableController>();
  auto preceding = std::make_shared<test_controller::TestController>();
  following->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL, {"joint1/position"}});
  following->set_reference_interface_names({"position"});
  following->set_exported_state_interface_names({"state"});
  preceding->set_command_interface_configuration(
    {controller_interface::interface_configuration_type::INDIVIDUAL,
     {std::string(FOLLOWING) + "/position"}});

  failing_cm->add_controller(
    following, FOLLOWING, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME);
  failing_cm->add_controller(preceding, PRECEDING, test_controller::TEST_CONTROLLER_CLASS_NAME);
  ASSERT_EQ(controller_interface::return_type::OK, failing_cm->configure_controller(FOLLOWING));
  ASSERT_EQ(controller_interface::return_type::OK, failing_cm->configure_controller(PRECEDING));

  auto future = std::async(
    std::launch::async,
    [&]()
    {
      return failing_cm->switch_controller(
        {FOLLOWING, PRECEDING}, {}, GetParam().strictness, true, rclcpp::Duration::from_seconds(5));
    });
  while (future.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready)
  {
    failing_cm->update(time_, rclcpp::Duration::from_seconds(0.01));
  }
  ASSERT_EQ(controller_interface::return_type::ERROR, future.get());

  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, following->get_lifecycle_state().id());
  EXPECT_EQ(
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, preceding->get_lifecycle_state().id());
  EXPECT_FALSE(following->is_in_chained_mode());
  EXPECT_FALSE(failing_cm->resource_manager_->command_interface_is_available(
    std::string(FOLLOWING) + "/position"));
  EXPECT_FALSE(
    failing_cm->resource_manager_->state_interface_is_available(std::string(FOLLOWING) + "/state"));
}

INSTANTIATE_TEST_SUITE_P(
  test_strict_best_effort, TestControllerChainingWithControllerManager,
  testing::Values(strict, best_effort));
