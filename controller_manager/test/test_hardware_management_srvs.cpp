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
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "controller_manager/controller_spec.hpp"
#include "controller_manager_msgs/msg/hardware_component_state.hpp"
#include "controller_manager_msgs/msg/hardware_interface.hpp"
#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "controller_manager_test_common.hpp"
#include "gmock/gmock.h"
#include "hardware_interface/types/lifecycle_state_names.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/parameter.hpp"
#include "test_chainable_controller/test_chainable_controller.hpp"
#include "test_controller/test_controller.hpp"

using ::testing::_;
using ::testing::Return;

using hardware_interface::lifecycle_state_names::ACTIVE;
using hardware_interface::lifecycle_state_names::FINALIZED;
using hardware_interface::lifecycle_state_names::INACTIVE;
using hardware_interface::lifecycle_state_names::UNCONFIGURED;
using hardware_interface::lifecycle_state_names::UNKNOWN;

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

using LFC_STATE = lifecycle_msgs::msg::State;

using namespace std::chrono_literals;  // NOLINT

class TestControllerManagerHWManagementSrvs : public TestControllerManagerSrvs
{
public:
  void SetUp() override
  {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    cm_ = std::make_shared<controller_manager::ControllerManager>(executor_, TEST_CM_NAME);
    run_updater_ = false;

    SetUpSrvsCMExecutor();
    cm_->set_parameter(
      rclcpp::Parameter(
        "hardware_components_initial_state.unconfigured",
        std::vector<std::string>({TEST_SYSTEM_HARDWARE_NAME})));
    cm_->set_parameter(
      rclcpp::Parameter(
        "hardware_components_initial_state.inactive",
        std::vector<std::string>({TEST_SENSOR_HARDWARE_NAME})));

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    auto msg = std_msgs::msg::String();
    msg.data = ros2_control_test_assets::minimal_robot_urdf;
    cm_->robot_description_callback(msg);
  }

  void check_component_fileds(
    const controller_manager_msgs::msg::HardwareComponentState & component,
    const std::string & name, const std::string & type, const std::string & plugin_name,
    const uint8_t state_id, const std::string & state_label)
  {
    EXPECT_EQ(component.name, name) << "Component has unexpected name.";
    EXPECT_EQ(component.type, type)
      << "Component " << name << " from plugin " << plugin_name << " has wrong type.";
    EXPECT_EQ(component.plugin_name, plugin_name)
      << "Component " << name << " (" << type << ") has unexpected plugin_name.";
    EXPECT_EQ(component.state.id, state_id)
      << "Component " << name << " (" << type << ") from plugin " << plugin_name
      << " has wrong state_id.";
    EXPECT_EQ(component.state.label, state_label)
      << "Component " << name << " (" << type << ") from plugin " << plugin_name
      << " has wrong state_label.";
  }

  void list_hardware_components_and_check(
    const std::vector<uint8_t> & hw_state_ids, const std::vector<std::string> & hw_state_labels,
    const std::vector<std::vector<std::vector<bool>>> & hw_itfs_available_status,
    const std::vector<std::vector<std::vector<bool>>> & hw_itfs_claimed_status)
  {
    rclcpp::executors::SingleThreadedExecutor srv_executor;
    rclcpp::Node::SharedPtr list_srv_node = std::make_shared<rclcpp::Node>("list_srv_client");
    srv_executor.add_node(list_srv_node);
    rclcpp::Client<controller_manager_msgs::srv::ListHardwareComponents>::SharedPtr list_client =
      list_srv_node->create_client<controller_manager_msgs::srv::ListHardwareComponents>(
        std::string(TEST_CM_NAME) + "/list_hardware_components");
    auto request =
      std::make_shared<controller_manager_msgs::srv::ListHardwareComponents::Request>();

    auto result = call_service_and_wait(*list_client, request, srv_executor);

    auto check_interfaces =
      [](
        const std::vector<controller_manager_msgs::msg::HardwareInterface> & interfaces,
        const std::vector<std::string> & interface_names,
        const std::vector<bool> is_available_status, const std::vector<bool> is_claimed_status)
    {
      for (auto i = 0ul; i < interfaces.size(); ++i)
      {
        auto it = std::find(interface_names.begin(), interface_names.end(), interfaces[i].name);
        EXPECT_NE(it, interface_names.end());
        EXPECT_EQ(interfaces[i].is_available, is_available_status[i])
          << "At " << interfaces[i].name;
        EXPECT_EQ(interfaces[i].is_claimed, is_claimed_status[i]) << "At " << interfaces[i].name;
      }
    };

    for (const auto & component : result->component)
    {
      if (component.name == TEST_ACTUATOR_HARDWARE_NAME)
      {
        ASSERT_FALSE(component.is_async);
        ASSERT_EQ(100u, component.rw_rate);
        check_component_fileds(
          component, TEST_ACTUATOR_HARDWARE_NAME, TEST_ACTUATOR_HARDWARE_TYPE,
          TEST_ACTUATOR_HARDWARE_PLUGIN_NAME, hw_state_ids[0], hw_state_labels[0]);
        check_interfaces(
          component.command_interfaces, TEST_ACTUATOR_HARDWARE_COMMAND_INTERFACES,
          hw_itfs_available_status[0][0], hw_itfs_claimed_status[0][0]);
        check_interfaces(
          component.state_interfaces, TEST_ACTUATOR_HARDWARE_STATE_INTERFACES,
          hw_itfs_available_status[0][1], hw_itfs_claimed_status[0][1]);
      }
      if (component.name == TEST_SENSOR_HARDWARE_NAME)
      {
        ASSERT_FALSE(component.is_async);
        ASSERT_EQ(100u, component.rw_rate);
        check_component_fileds(
          component, TEST_SENSOR_HARDWARE_NAME, TEST_SENSOR_HARDWARE_TYPE,
          TEST_SENSOR_HARDWARE_PLUGIN_NAME, hw_state_ids[1], hw_state_labels[1]);
        check_interfaces(
          component.command_interfaces, TEST_SENSOR_HARDWARE_COMMAND_INTERFACES,
          hw_itfs_available_status[1][0], hw_itfs_claimed_status[1][0]);
        check_interfaces(
          component.state_interfaces, TEST_SENSOR_HARDWARE_STATE_INTERFACES,
          hw_itfs_available_status[1][1], hw_itfs_claimed_status[1][1]);
      }
      if (component.name == TEST_SYSTEM_HARDWARE_NAME)
      {
        ASSERT_FALSE(component.is_async);
        ASSERT_EQ(100u, component.rw_rate);
        check_component_fileds(
          component, TEST_SYSTEM_HARDWARE_NAME, TEST_SYSTEM_HARDWARE_TYPE,
          TEST_SYSTEM_HARDWARE_PLUGIN_NAME, hw_state_ids[2], hw_state_labels[2]);
        check_interfaces(
          component.command_interfaces, TEST_SYSTEM_HARDWARE_COMMAND_INTERFACES,
          hw_itfs_available_status[2][0], hw_itfs_claimed_status[2][0]);
        check_interfaces(
          component.state_interfaces, TEST_SYSTEM_HARDWARE_STATE_INTERFACES,
          hw_itfs_available_status[2][1], hw_itfs_claimed_status[2][1]);
      }
    }
  }

  bool set_hardware_component_state(
    const std::string & hardware_name, const uint8_t target_state_id,
    const std::string & target_state_label)
  {
    rclcpp::executors::SingleThreadedExecutor srv_executor;
    rclcpp::Node::SharedPtr mha_srv_node = std::make_shared<rclcpp::Node>("mha_srv_client");
    srv_executor.add_node(mha_srv_node);
    rclcpp::Client<controller_manager_msgs::srv::SetHardwareComponentState>::SharedPtr mha_client =
      mha_srv_node->create_client<controller_manager_msgs::srv::SetHardwareComponentState>(
        std::string(TEST_CM_NAME) + "/set_hardware_component_state");
    auto request =
      std::make_shared<controller_manager_msgs::srv::SetHardwareComponentState::Request>();

    request->name = hardware_name;
    request->target_state.id = target_state_id;
    request->target_state.label = target_state_label;

    auto result = call_service_and_wait(*mha_client, request, srv_executor);
    return result->ok;
  }
};

TEST_F(TestControllerManagerHWManagementSrvs, list_hardware_components)
{
  // Default status after start:
  // checks if "hardware_components_initial_state.unconfigured" and
  // "hardware_components_initial_state.inactive" are correctly read

  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_ACTIVE, LFC_STATE::PRIMARY_STATE_INACTIVE,
       LFC_STATE::PRIMARY_STATE_UNCONFIGURED}),
    std::vector<std::string>({ACTIVE, INACTIVE, UNCONFIGURED}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},  // actuator
      {{}, {true}},                        // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));
}

// TODO(destogl): Add tests for testing controller starting/stopping depending on hw state
TEST_F(TestControllerManagerHWManagementSrvs, selective_activate_deactivate_components_set_state)
{
  using lifecycle_msgs::msg::State;

  // Default status after start
  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_ACTIVE, LFC_STATE::PRIMARY_STATE_INACTIVE,
       LFC_STATE::PRIMARY_STATE_UNCONFIGURED}),
    std::vector<std::string>({ACTIVE, INACTIVE, UNCONFIGURED}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},  // actuator
      {{}, {true}},                        // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  // Activate sensor
  set_hardware_component_state(TEST_SENSOR_HARDWARE_NAME, State::PRIMARY_STATE_ACTIVE, "");
  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_ACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_UNCONFIGURED}),
    std::vector<std::string>({ACTIVE, ACTIVE, UNCONFIGURED}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},  // actuator
      {{}, {true}},                        // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  // Activate system directly - it should do configure automatically; ID is determined from label
  set_hardware_component_state(TEST_SYSTEM_HARDWARE_NAME, 0, ACTIVE);
  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_ACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({ACTIVE, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  // Deactivate actuator
  set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, INACTIVE);
  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_INACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({INACTIVE, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  // Double activate system
  set_hardware_component_state(TEST_SYSTEM_HARDWARE_NAME, LFC_STATE::PRIMARY_STATE_ACTIVE, ACTIVE);
  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_INACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({INACTIVE, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  // Set sensor to UNCONFIGURED - inactive and cleanup transitions has to be automatically done
  set_hardware_component_state(
    TEST_SENSOR_HARDWARE_NAME, LFC_STATE::PRIMARY_STATE_UNCONFIGURED, UNCONFIGURED);
  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_INACTIVE, LFC_STATE::PRIMARY_STATE_UNCONFIGURED,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({INACTIVE, UNCONFIGURED, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {false}},                                                           // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));
}

class TestControllerManagerHWManagementSrvsWithoutParams
: public TestControllerManagerHWManagementSrvs
{
public:
  void SetUp() override
  {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    cm_ = std::make_shared<controller_manager::ControllerManager>(executor_, TEST_CM_NAME);
    run_updater_ = false;

    auto msg = std_msgs::msg::String();
    msg.data = ros2_control_test_assets::minimal_robot_urdf;
    cm_->robot_description_callback(msg);

    SetUpSrvsCMExecutor();
  }

  /// Loads the test controller with real interfaces and activates it.
  /**
   * joint1/position lives on TestActuatorHardware and joint2/velocity on TestSystemHardware, so
   * the controller depends on both components. Without interfaces it would not depend on any
   * hardware component and the scenario could not be exercised.
   */
  void load_and_activate_controller_with_interfaces()
  {
    load_and_activate_controller("test_hardware_management_controller_params.yaml");
  }

  /// Loads the test controller with state interfaces only and activates it.
  /**
   * joint1/position is read from TestActuatorHardware. The controller holds no command interface,
   * so it survives deactivation while the state interfaces remain available.
   */
  void load_and_activate_state_only_controller()
  {
    load_and_activate_controller("test_hardware_management_state_only_controller_params.yaml");
  }

  void load_and_activate_controller(const std::string & parameters_file)
  {
    hardware_interface::ControllerInfo controller_info;
    controller_info.name = test_controller::TEST_CONTROLLER_NAME;
    controller_info.type = test_controller::TEST_CONTROLLER_CLASS_NAME;
    controller_info.parameters_files = {std::string(PARAMETERS_FILE_PATH) + parameters_file};

    auto loaded_ctrl = std::make_shared<test_controller::TestController>();
    controller_manager::ControllerSpec controller_spec;
    controller_spec.info = controller_info;
    controller_spec.c = loaded_ctrl;
    ASSERT_NE(nullptr, cm_->add_controller(controller_spec));

    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
    ASSERT_EQ(
      controller_interface::return_type::OK,
      cm_->switch_controller(
        {test_controller::TEST_CONTROLLER_NAME}, {},
        controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
        rclcpp::Duration(0, 0)));

    auto loaded = cm_->get_loaded_controllers();
    ASSERT_EQ(1u, loaded.size());
    ASSERT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, loaded[0].c->get_lifecycle_state().id());
  }

  /// Asserts that the controller was stopped and no longer holds any interface.
  void expect_controller_stopped() const
  {
    auto loaded = cm_->get_loaded_controllers();
    ASSERT_EQ(1u, loaded.size());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, loaded[0].c->get_lifecycle_state().id())
      << "Controller stayed active although its hardware component left the active state";
  }

  /// Asserts that the controller is still running.
  void expect_controller_active() const
  {
    auto loaded = cm_->get_loaded_controllers();
    ASSERT_EQ(1u, loaded.size());
    EXPECT_EQ(
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, loaded[0].c->get_lifecycle_state().id())
      << "Controller was stopped although it only reads state interfaces of the component";
  }
};

TEST_F(TestControllerManagerHWManagementSrvsWithoutParams, test_default_activation_of_all_hardware)
{
  // "hardware_components_initial_state.unconfigured" and
  // "hardware_components_initial_state.inactive" are not set (empty). Therefore, all hardware
  // components are active.
  list_hardware_components_and_check(
    // actuator, sensor, system
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_ACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({ACTIVE, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      // is available
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // is claimed
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));
}

// Regression test for https://github.com/ros-controls/ros2_control/issues/3444
//
// Deactivating a hardware component through the service has to have the same
// effect on the controllers that depend on it as a hardware self-deactivation
// does: the controllers must be stopped so that they no longer run and no
// longer keep the interfaces claimed.
TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams,
  manual_hardware_deactivation_stops_dependent_controllers)
{
  load_and_activate_controller_with_interfaces();

  // Manually deactivate the actuator hardware that provides joint1.
  ASSERT_TRUE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, INACTIVE));

  // The hardware is inactive ...
  list_hardware_components_and_check(
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_INACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({INACTIVE, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // Nothing must stay claimed once the owning hardware is inactive.
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  // ... and the controller that depended on it must have been stopped.
  expect_controller_stopped();

  // Re-activating the hardware must not silently re-activate the controller:
  // the user has to switch it on explicitly.
  ASSERT_TRUE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, ACTIVE));
  expect_controller_stopped();
}

// A controller that only reads the state interfaces of a component does not send anything into
// hardware that stopped listening, so it must keep running when the component is deactivated
// manually. The state interfaces stay available in the inactive state, which is what broadcasters
// like the joint state broadcaster rely on: ros2_control_demo_example_13 keeps its joint state
// broadcasters active across the deactivation of the hardware they read from.
TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams,
  manual_hardware_deactivation_keeps_state_only_controller_active)
{
  load_and_activate_state_only_controller();

  ASSERT_TRUE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, INACTIVE));

  list_hardware_components_and_check(
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_INACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({INACTIVE, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      // The commanding interfaces are free again, the ones that are only read stay untouched.
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  expect_controller_active();
}

TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams,
  hardware_cleanup_stops_state_only_controller_on_inactive_component)
{
  load_and_activate_state_only_controller();
  ASSERT_TRUE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, INACTIVE));
  expect_controller_active();

  ASSERT_TRUE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, UNCONFIGURED));
  expect_controller_stopped();
}

TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams, hardware_shutdown_stops_state_only_controller)
{
  load_and_activate_state_only_controller();

  ASSERT_TRUE(set_hardware_component_state(
    TEST_ACTUATOR_HARDWARE_NAME, LFC_STATE::PRIMARY_STATE_FINALIZED, FINALIZED));
  expect_controller_stopped();
}

TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams,
  hardware_cleanup_rejects_stopping_reader_with_active_preceding_controller)
{
  const std::string reader_name = "chainable_reader";
  const std::string preceding_name = "preceding_controller";
  const auto individual = controller_interface::interface_configuration_type::INDIVIDUAL;
  auto reader = std::make_shared<test_chainable_controller::TestChainableController>();
  reader->set_state_interface_configuration({individual, {"joint1/position"}});
  reader->set_reference_interface_names({"reference"});
  ASSERT_NE(
    nullptr, cm_->add_controller(
               reader, reader_name, test_chainable_controller::TEST_CONTROLLER_CLASS_NAME));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(reader_name));

  auto preceding = std::make_shared<test_controller::TestController>();
  preceding->set_command_interface_configuration({individual, {reader_name + "/reference"}});
  ASSERT_NE(
    nullptr,
    cm_->add_controller(preceding, preceding_name, test_controller::TEST_CONTROLLER_CLASS_NAME));
  ASSERT_EQ(controller_interface::return_type::OK, cm_->configure_controller(preceding_name));
  const auto strict_switch = controller_manager_msgs::srv::SwitchController::Request::STRICT;
  ASSERT_EQ(
    controller_interface::return_type::OK,
    cm_->switch_controller(
      {reader_name, preceding_name}, {}, strict_switch, true, rclcpp::Duration(0, 0)));

  // BEST_EFFORT reports success even when the reader cannot be stopped.
  ASSERT_EQ(
    controller_interface::return_type::OK,
    cm_->switch_controller({}, {reader_name}, BEST_EFFORT, true, rclcpp::Duration(0, 0)));
  ASSERT_EQ(reader->get_lifecycle_id(), LFC_STATE::PRIMARY_STATE_ACTIVE);

  // The hardware service must reject the transition while that same stop is blocked.
  EXPECT_FALSE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, UNCONFIGURED));
  EXPECT_EQ(reader->get_lifecycle_id(), LFC_STATE::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(preceding->get_lifecycle_id(), LFC_STATE::PRIMARY_STATE_ACTIVE);

  // After stopping the preceding controller, the same request can stop the reader and clean up.
  ASSERT_EQ(
    controller_interface::return_type::OK,
    cm_->switch_controller({}, {preceding_name}, strict_switch, true, rclcpp::Duration(0, 0)));
  ASSERT_TRUE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, UNCONFIGURED));
  EXPECT_EQ(reader->get_lifecycle_id(), LFC_STATE::PRIMARY_STATE_INACTIVE);
}

// The same has to hold for the targets that also remove the component's interfaces from the
// available list (unconfigured and finalized go through cleanup/shutdown). Stopping the controllers
// only after the transition does not work for those: prepare_command_mode_switch() rejects a
// stop-request for interfaces that are no longer available, which leaves the controllers active on
// interfaces that no longer exist.
// The controller -> hardware cache in the resource manager is append-only, so it still holds
// controllers that have been unloaded in the meantime. Those must not stop the service from
// deactivating the component: nothing depends on it any more.
TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams,
  manual_hardware_deactivation_after_controller_unload)
{
  load_and_activate_controller_with_interfaces();

  ASSERT_EQ(
    controller_interface::return_type::OK,
    cm_->switch_controller(
      {}, {test_controller::TEST_CONTROLLER_NAME},
      controller_manager_msgs::srv::SwitchController::Request::STRICT, true,
      rclcpp::Duration(0, 0)));
  ASSERT_EQ(
    controller_interface::return_type::OK,
    cm_->unload_controller(test_controller::TEST_CONTROLLER_NAME));
  ASSERT_EQ(0u, cm_->get_loaded_controllers().size());

  EXPECT_TRUE(set_hardware_component_state(TEST_ACTUATOR_HARDWARE_NAME, 0, INACTIVE));

  list_hardware_components_and_check(
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_INACTIVE, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({INACTIVE, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      {{true, true}, {true, true, true}},                                      // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));
}

TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams,
  manual_hardware_unconfigured_stops_dependent_controllers)
{
  load_and_activate_controller_with_interfaces();

  ASSERT_TRUE(set_hardware_component_state(
    TEST_ACTUATOR_HARDWARE_NAME, LFC_STATE::PRIMARY_STATE_UNCONFIGURED, UNCONFIGURED));

  // The interfaces of the component are gone from the available list ...
  list_hardware_components_and_check(
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_UNCONFIGURED, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({UNCONFIGURED, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      {{false, false}, {false, false, false}},                                 // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    // ... and none of them may stay claimed by a controller that is still running.
    std::vector<std::vector<std::vector<bool>>>({
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  expect_controller_stopped();
}

TEST_F(
  TestControllerManagerHWManagementSrvsWithoutParams,
  manual_hardware_finalized_stops_dependent_controllers)
{
  load_and_activate_controller_with_interfaces();

  ASSERT_TRUE(set_hardware_component_state(
    TEST_ACTUATOR_HARDWARE_NAME, LFC_STATE::PRIMARY_STATE_FINALIZED, FINALIZED));

  list_hardware_components_and_check(
    std::vector<uint8_t>(
      {LFC_STATE::PRIMARY_STATE_FINALIZED, LFC_STATE::PRIMARY_STATE_ACTIVE,
       LFC_STATE::PRIMARY_STATE_ACTIVE}),
    std::vector<std::string>({FINALIZED, ACTIVE, ACTIVE}),
    std::vector<std::vector<std::vector<bool>>>({
      {{false, false}, {false, false, false}},                                 // actuator
      {{}, {true}},                                                            // sensor
      {{true, true, true, true}, {true, true, true, true, true, true, true}},  // system
    }),
    std::vector<std::vector<std::vector<bool>>>({
      {{false, false}, {false, false, false}},  // actuator
      {{}, {false}},                            // sensor
      {{false, false, false, false}, {false, false, false, false, false, false, false}},  // system
    }));

  expect_controller_stopped();
}
