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

#ifndef CONTROLLER_INTERFACE__CONTROLLER_INTERFACE_BASE_HPP_
#define CONTROLLER_INTERFACE__CONTROLLER_INTERFACE_BASE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "controller_interface/controller_interface_params.hpp"
#include "hardware_interface/handle.hpp"
// re-exported for derived controllers (REGISTER_ROS2_CONTROL_INTROSPECTION)
#include "hardware_interface/introspection.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "joint_limits/joint_limits.hpp"

#include "pal_statistics/pal_statistics_utils.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/version.h"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace controller_interface
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

enum class return_type : std::uint8_t
{
  OK = 0,
  ERROR = 1,
};

/**
 * @brief Indicating which interfaces are to be claimed.
 *
 * One might either claim all available command/state interfaces,
 * specifying a set of individual interfaces or none at all.
 * @enum ALL - Claim all available interfaces.
 * @enum INDIVIDUAL - Claim only the specified individual interfaces.
 * @enum NONE - Claim no interfaces.
 * @enum INDIVIDUAL_BEST_EFFORT - Claim the available interfaces from the specified individual
 * interfaces.
 * @enum REGEX - Claim interfaces matching the specified regular expressions. Each entry must fully
 * match the interface name, so plain interface names can be mixed with patterns. Entries matching
 * no available interface are skipped, and an interface matched by several entries is claimed once.
 */
enum class interface_configuration_type : std::uint8_t
{
  ALL = 0,
  INDIVIDUAL = 1,
  NONE = 2,
  INDIVIDUAL_BEST_EFFORT = 3,
  REGEX = 10
};

/**
 * @brief Configuring what command/state interfaces to claim.
 */
struct InterfaceConfiguration
{
  interface_configuration_type type = interface_configuration_type::NONE;
  std::vector<std::string> names = {};
};

/// Source of the time passed to the update method of a controller.
/**
 * @enum NOW - ROS time sampled right before the controller is triggered.
 * @enum CYCLE_START - Time at which the update of the controller manager started, shared by all the
 * controllers using it.
 */
enum class UpdateTimeSource : std::uint8_t
{
  NOW,
  CYCLE_START,
};

struct ControllerUpdateStats
{
  void reset()
  {
    total_triggers = 0;
    failed_triggers = 0;
  }

  unsigned int total_triggers;
  unsigned int failed_triggers;
};

/**
 * @brief Struct to store the status of the controller update method.
 * The status contains information if the update was triggered successfully, the result of the
 * update method and the execution duration of the update method. The status is used to provide
 * feedback to the controller_manager.
 * @var successful: true if the update was triggered successfully, false if not.
 * @var result: return_type::OK if update is successfully, otherwise return_type::ERROR.
 * @var execution_time: duration of the execution of the update method.
 * @var period: period of the update method.
 */
struct ControllerUpdateStatus
{
  bool successful = true;
  return_type result = return_type::OK;
  std::optional<std::chrono::nanoseconds> execution_time = std::nullopt;
  std::optional<rclcpp::Duration> period = std::nullopt;
};

/**
 * @brief Base interface class  for an controller. The interface may not be used to implement a
 * controller. The class provides definitions for `ControllerInterface` and
 * `ChainableControllerInterface` that should be implemented and extended for a specific controller.
 */
class ControllerInterfaceBase : public rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface
{
public:
  ControllerInterfaceBase();

  virtual ~ControllerInterfaceBase();

  /**
   * @brief Get configuration for controller's required command interfaces.
   *
   * Method used by the controller_manager to get the set of command interfaces used by the
   * controller. Each controller can use individual method to determine interface names that in
   * simples case have the following format: `<joint>/<interface>`. The method is called only in
   * `inactive` or `active` state, i.e., `on_configure` has to be called first. The configuration is
   * used to check if controller can be activated and to claim interfaces from hardware. The claimed
   * interfaces are populated in the @ref ControllerInterfaceBase::command_interfaces_
   * "command_interfaces_" member.
   *
   * @returns configuration of command interfaces.
   */
  virtual InterfaceConfiguration command_interface_configuration() const = 0;

  /**
   * @brief Get configuration for controller's required state interfaces.
   *
   * Method used by the controller_manager to get the set of state interface used by the controller.
   * Each controller can use individual method to determine interface names that in simples case
   * have the following format: `<joint>/<interface>`.
   * The method is called only in `inactive` or `active` state, i.e., `on_configure` has to be
   * called first.
   * The configuration is used to check if controller can be activated and to claim interfaces from
   * hardware.
   * The claimed interfaces are populated in the
   * @ref ControllerInterfaceBase::state_interfaces_ "state_interfaces_" member.
   *
   * @returns configuration of state interfaces.
   */
  virtual InterfaceConfiguration state_interface_configuration() const = 0;

  /**
   * @brief Method that assigns the Loaned interfaces to the controller.
   *
   * Method used by the controller_manager to assign the interfaces to the controller.
   * @note When this method is overridden, the user has to also implement the `release_interfaces`
   * method by overriding it to release the interfaces.
   *
   * @param[in] command_interfaces vector of command interfaces to be assigned to the controller.
   * @param[in] state_interfaces vector of state interfaces to be assigned to the controller.
   */
  virtual void assign_interfaces(
    std::vector<hardware_interface::LoanedCommandInterface> && command_interfaces,
    std::vector<hardware_interface::LoanedStateInterface> && state_interfaces);

  /**
   * @brief Method that releases the Loaned interfaces from the controller.
   *
   * Method used by the controller_manager to release the interfaces from the controller.
   */
  virtual void release_interfaces();

  [[deprecated(
    "Use the init(const controller_interface::ControllerInterfaceParams & params) method instead. "
    "This method will be removed in the future ROS 2 releases.")]]
  return_type init(
    const std::string & controller_name, const std::string & urdf, unsigned int cm_update_rate,
    const std::string & node_namespace, const rclcpp::NodeOptions & node_options);

  return_type init(const controller_interface::ControllerInterfaceParams & params);

  /**
   * @brief Custom configure method to read additional parameters for controller-nodes
   *
   * Override default implementation for configure of LifecycleNode to get parameters.
   */
  const rclcpp_lifecycle::State & configure();

  /**
   * @brief Extending interface with initialization method which is individual for each controller
   */
  virtual CallbackReturn on_init() = 0;

  /**
   * @brief Control step update. Command interfaces are updated based on on reference inputs and
   * current states.
   * @note This method needs to be real-time safe and thread-safe to be called in the control loop.
   *
   * @param[in] time The current time, or the start time of the controller manager's update,
   * depending on the `update_time_source` parameter
   * @param[in] period The measured time since the last update of the controller, or the constant
   * 1 / update_rate, depending on the `update_period_source` parameter
   * @returns return_type::OK if update is successfully, otherwise return_type::ERROR.
   */
  virtual return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) = 0;

  /**
   * @brief Trigger update method. This method is used by the controller_manager to trigger the
   * update method of the controller. The method is used to trigger the update method of the
   * controller synchronously or asynchronously, based on the controller configuration.
   * @note This method needs to be real-time safe and thread-safe to be called in the control loop.
   *
   * @param[in] time The time to pass to the update method, see get_update_time_source()
   * @param[in] period The measured time since the last update of the controller. The update method
   * gets 1 / update_rate instead if the `update_period_source` parameter is `nominal`; the period
   * in the returned status is always the measured one.
   * @returns ControllerUpdateStatus. The status contains information if the update was triggered
   * successfully, the result of the update method and the execution duration of the update method.
   */
  ControllerUpdateStatus trigger_update(const rclcpp::Time & time, const rclcpp::Duration & period);

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> get_node();

  std::shared_ptr<const rclcpp_lifecycle::LifecycleNode> get_node() const;

  /**
   * @brief Get the current lifecycle state of the controller node.
   * @note Accessing members of the returned rclcpp_lifecycle::State is not real-time safe and
   * should not be called in the control loop.
   * @note This method needs to be real-time safe and thread-safe to be called in the control loop.
   *
   * @returns lifecycle state of the controller node.
   */
  const rclcpp_lifecycle::State & get_lifecycle_state() const;

  /**
   * @brief Get the lifecycle id of the controller node that is cached internally
   * to avoid calls to get_lifecycle_state() in the real-time control loop.
   * @note This method needs to be real-time safe and thread-safe to be called in the control loop.
   *
   * @returns lifecycle id of the controller node.
   */
  uint8_t get_lifecycle_id() const;

  unsigned int get_update_rate() const;

  /**
   * @brief Time the controller manager has to pass to trigger_update(), from the
   * `update_time_source` parameter. Parsed on configure.
   * @note This method is real-time safe.
   */
  UpdateTimeSource get_update_time_source() const;

  /**
   * @brief Command interface remapping parsed from the `remap.command_interfaces` parameter.
   *
   * Each parameter entry has the form `"<requested>:=<target>"`. The controller manager claims
   * `<target>` instead of `<requested>`, and the loan still reports `<requested>`, so the
   * controller is unaware of the remapping. Parsed on configure.
   *
   * @returns map from requested interface name to the interface name that is claimed.
   */
  const std::unordered_map<std::string, std::string> & get_command_interfaces_remap() const;

  /**
   * @brief State interface remapping parsed from the `remap.state_interfaces` parameter.
   * @see get_command_interfaces_remap()
   */
  const std::unordered_map<std::string, std::string> & get_state_interfaces_remap() const;

  bool is_async() const;

  const std::string & get_robot_description() const;

  /**
   * @brief Get the unordered map of joint limits that are defined in the robot description.
   */
  const std::unordered_map<std::string, joint_limits::JointLimits> & get_hard_joint_limits() const;

  /**
   * @brief Get the unordered map of soft joint limits that are defined in the robot description.
   */
  const std::unordered_map<std::string, joint_limits::SoftJointLimits> & get_soft_joint_limits()
    const;

  /**
   * @brief Method used by the controller_manager for base NodeOptions to instantiate the Lifecycle
   * node of the controller upon loading the controller.
   *
   * @note The controller_manager will modify these NodeOptions in case a params file is passed
   * by the spawner to load the controller parameters or when controllers are loaded in simulation
   * (see ros2_control#1311, ros2_controllers#698 , ros2_controllers#795,ros2_controllers#966 for
   * more details)
   *
   * @returns NodeOptions required for the configuration of the controller lifecycle node
   */
  virtual rclcpp::NodeOptions define_custom_node_options() const
  {
    rclcpp::NodeOptions node_options;
// @note The versions conditioning is added here to support the source-compatibility with Humble
#if RCLCPP_VERSION_MAJOR >= 21
    node_options.enable_logger_service(true);
#else
    node_options.allow_undeclared_parameters(true);
    node_options.automatically_declare_parameters_from_overrides(true);
#endif
    return node_options;
  }

  /**
   * @brief Declare and initialize a parameter with a type.
   *
   * Wrapper function for templated node's declare_parameter() which checks if
   * parameter is already declared.
   * For use in all components that inherit from ControllerInterfaceBase
   *
   * \deprecated Declare the parameters with generate_parameter_library, or call
   * get_node()->declare_parameter() directly.
   */
  template <typename ParameterT>
  [[deprecated(
    "Declare parameters with generate_parameter_library or get_node()->declare_parameter() "
    "instead. This method will be removed in the future ROS 2 releases.")]]
  auto auto_declare(const std::string & name, const ParameterT & default_value)
  {
    if (!get_node()->has_parameter(name))
    {
      return get_node()->declare_parameter<ParameterT>(name, default_value);
    }
    else
    {
      return get_node()->get_parameter(name).get_value<ParameterT>();
    }
  }

  // Methods for chainable controller types with default values so we can put all controllers into
  // one list in Controller Manager

  /**
   * @brief Get information if a controller is chainable.
   *
   * Get information if a controller is chainable.
   *
   * @returns true is controller is chainable and false if it is not.
   */
  virtual bool is_chainable() const = 0;

  /**
   * @brief Export interfaces for a chainable controller that can be used as command interface of
   * other controllers.
   *
   * @returns list of command interfaces for preceding controllers.
   */
  virtual std::vector<hardware_interface::CommandInterface::SharedPtr>
  export_reference_interfaces() = 0;

  /**
   * @brief Export interfaces for a chainable controller that can be used as state interface by
   * other controllers.
   *
   * @returns list of state interfaces for preceding controllers.
   */
  virtual std::vector<hardware_interface::StateInterface::ConstSharedPtr>
  export_state_interfaces() = 0;

  /**
   * @brief Set chained mode of a chainable controller. This method triggers internal processes to
   * switch a chainable controller to "chained" mode and vice-versa. Setting controller to "chained"
   * mode usually involves the usage of the controller's reference interfaces by the other
   * controllers
   *
   * @returns true if mode is switched successfully and false if not.
   */
  virtual bool set_chained_mode(bool chained_mode) = 0;

  /**
   * @brief Get information if a controller is currently in chained mode.
   *
   * Get information about controller if it is currently used in chained mode. In chained mode only
   * internal interfaces are available and all subscribers are expected to be disabled. This
   * prevents concurrent writing to controller's inputs from multiple sources.
   *
   * @returns true is controller is in chained mode and false if it is not.
   */
  virtual bool is_in_chained_mode() const = 0;

  /**
   * @brief Method to wait for any running async update cycle to finish after finishing the current
   * cycle. This is needed to be called before deactivating the controller by the
   * controller_manager, so that the interfaces still exist when the controller finishes its cycle
   * and then it's exits.
   *
   * @note **The method is not real-time safe and shouldn't be called in the control loop.**
   *
   * If the controller is running in async mode, the method will wait for the current async update
   * to finish. If the controller is not running in async mode, the method will do nothing.
   */
  void wait_for_trigger_update_to_finish();

  /**
   * @brief Method to prepare the controller for deactivation. This method is called by the
   * controller manager before deactivating the controller. The method is used to prepare the
   * controller for deactivation, e.g., to stop triggering the update cycles further. This method is
   * especially needed for controllers running in async mode and different frequency than the
   * control manager.
   *
   * @note **The method is not real-time safe and shouldn't be called in the RT control loop.**
   *
   * If the controller is running in async mode, the method will stop the async update cycles. If
   * the controller is not running in async mode, the method will do nothing.
   */
  void prepare_for_deactivation();

  std::string get_name() const;

  /**
   * @brief Enable or disable introspection of the controller.
   *
   * @param[in] enable Enable introspection if true, disable otherwise.
   */
  void enable_introspection(bool enable);

protected:
  /**
   * @brief Loaned command interfaces.
   * @note The order of these interfaces is determined by the return value of
   * @ref command_interface_configuration():
   * If interface_configuration_type::INDIVIDUAL is specified, the order matches that of the
   * returned vector.
   * If interface_configuration_type::ALL is specified, the order is determined by the internal
   * memory of the resource_manager and may not be deterministic. To obtain a consistent order, use
   * @ref get_ordered_interfaces() from @ref helpers.hpp.
   * If interface_configuration_type::INDIVIDUAL_BEST_EFFORT or REGEX is specified, the order might
   * not matched the requested one, as it depends on the available interfaces in the resource
   * manager. Use the @ref get_ordered_interfaces() from @ref helpers.hpp to obtain a consistent
   * order.
   */
  std::vector<hardware_interface::LoanedCommandInterface> command_interfaces_;
  /**
   * @brief Loaned state interfaces.
   * @note The order of these interfaces is determined by the return value of
   * @ref state_interface_configuration():
   * If interface_configuration_type::INDIVIDUAL is specified, the order matches that of the
   * returned vector.
   * If interface_configuration_type::ALL is specified, the order is determined by the internal
   * memory of the resource_manager and may not be deterministic. To obtain a consistent order, use
   * @ref get_ordered_interfaces() from @ref helpers.hpp.
   * If interface_configuration_type::INDIVIDUAL_BEST_EFFORT or REGEX is specified, the order might
   * not matched the requested one, as it depends on the available interfaces in the resource
   * manager. Use the @ref get_ordered_interfaces() from @ref helpers.hpp to obtain a consistent
   * order.
   */
  std::vector<hardware_interface::LoanedStateInterface> state_interfaces_;

private:
  /**
   * @brief Method to stop the async handler thread. This method is called before the controller
   * cleanup, error and shutdown lifecycle transitions.
   */
  void stop_async_handler_thread();

  struct ControllerInterfaceBaseImpl;
  std::unique_ptr<ControllerInterfaceBaseImpl> impl_;

protected:
  pal_statistics::RegistrationsRAII stats_registrations_;
};

using ControllerInterfaceBaseSharedPtr = std::shared_ptr<ControllerInterfaceBase>;

}  // namespace controller_interface

#endif  // CONTROLLER_INTERFACE__CONTROLLER_INTERFACE_BASE_HPP_
