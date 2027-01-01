// Copyright (c) 2024, Stogl Robotics Consulting UG (haftungsbeschränkt)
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

/// @author Denis Stogl

#ifndef JOINT_LIMITS__JOINT_LIMITER_INTERFACE_HPP_
#define JOINT_LIMITS__JOINT_LIMITER_INTERFACE_HPP_

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "joint_limits/joint_limits.hpp"
#include "joint_limits/joint_limits_rosparam.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"

namespace joint_limits
{

template <typename JointLimitsStateDataType>
class JointLimiterInterface
{
public:
  JointLimiterInterface() = default;

  virtual ~JointLimiterInterface() = default;

  /**
   * @brief Initialize every JointLimiter.
   *
   * Initialization of JointLimiter for defined joints with their names.
   * Robot description topic provides a topic name where URDF of the robot can be found.
   * This is needed to use joint limits from URDF (not implemented yet!).
   * Override this method only if initialization and reading joint limits should be adapted.
   * Otherwise, initialize your custom limiter in `on_init` method.
   *
   * @param[in] joint_names names of joints where limits should be applied.
   * @param[in] param_itf node parameters interface object to access parameters.
   * @param[in] logging_itf node logging interface to log if error happens.
   * @param[in] robot_description_topic string of a topic where robot description is accessible.
   */
  virtual bool init(
    const std::vector<std::string> & joint_names,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & param_itf,
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging_itf,
    const std::string & robot_description_topic = "/robot_description")
  {
    number_of_joints_ = joint_names.size();
    joint_names_ = joint_names;
    joint_limits_.resize(number_of_joints_);
    node_param_itf_ = param_itf;
    node_logging_itf_ = logging_itf;

    bool result = true;

    // TODO(destogl): get limits from URDF

    if (has_parameter_interface())
    {
      for (size_t i = 0; i < number_of_joints_; ++i)
      {
        if (!declare_parameters(joint_names[i], node_param_itf_, node_logging_itf_))
        {
          RCLCPP_ERROR(
            node_logging_itf_->get_logger(),
            "JointLimiter: Joint '%s': parameter declaration has failed", joint_names[i].c_str());
          result = false;
          break;
        }
        if (!get_joint_limits(joint_names[i], node_param_itf_, node_logging_itf_, joint_limits_[i]))
        {
          RCLCPP_ERROR(
            node_logging_itf_->get_logger(),
            "JointLimiter: Joint '%s': getting parameters has failed", joint_names[i].c_str());
          result = false;
          break;
        }
        RCLCPP_INFO(
          node_logging_itf_->get_logger(), "Limits for joint %zu (%s) are:\n%s", i,
          joint_names[i].c_str(), joint_limits_[i].to_string().c_str());
      }
      updated_limits_.set(joint_limits_);

      auto on_parameter_event_callback = [this](const std::vector<rclcpp::Parameter> & parameters)
      {
        rcl_interfaces::msg::SetParametersResult set_parameters_result;
        set_parameters_result.successful = true;

        std::vector<joint_limits::JointLimits> updated_joint_limits = joint_limits_;
        bool changed = false;

        for (size_t i = 0; i < number_of_joints_; ++i)
        {
          changed |= joint_limits::check_for_limits_update(
            joint_names_[i], parameters, node_logging_itf_, updated_joint_limits[i]);
        }

        if (changed)
        {
          updated_limits_.set(updated_joint_limits);
          RCLCPP_INFO(node_logging_itf_->get_logger(), "Limits are dynamically updated!");
        }

        return set_parameters_result;
      };

      parameter_callback_ =
        node_param_itf_->add_on_set_parameters_callback(on_parameter_event_callback);
    }

    if (result)
    {
      result = on_init();
    }

    (void)robot_description_topic;  // avoid linters output

    return result;
  }

  /**
   * @brief Initialize joints from directly provided names and limits.
   *
   * When parameter and logging interfaces are provided, hard limit parameters
   * (`joint_limits.<joint>.*`) are declared using the provided limits as defaults and
   * can only tighten those limits. Values that are invalid on start up are replaced by
   * the provided limits, runtime updates that would loosen the limits or contain invalid
   * values are rejected by the parameter callback.
   */
  virtual bool init(
    const std::vector<std::string> & joint_names,
    const std::vector<joint_limits::JointLimits> & joint_limits,
    const std::vector<joint_limits::SoftJointLimits> & soft_joint_limits,
    const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & param_itf,
    const rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr & logging_itf)
  {
    number_of_joints_ = joint_names.size();
    joint_names_ = joint_names;
    joint_limits_ = joint_limits;
    soft_joint_limits_ = soft_joint_limits;
    node_param_itf_ = param_itf;
    node_logging_itf_ = logging_itf;

    if (number_of_joints_ != joint_limits_.size())
    {
      if (has_logging_interface())
      {
        RCLCPP_ERROR(
          node_logging_itf_->get_logger(),
          "JointLimiter: Number of joint names and limits do not match: %zu != %zu",
          number_of_joints_, joint_limits_.size());
      }
      return false;
    }

    for (size_t i = 0; i < number_of_joints_; ++i)
    {
      std::string reason;
      if (!joint_limits::is_valid_joint_limits(joint_limits_[i], reason))
      {
        if (has_logging_interface())
        {
          RCLCPP_ERROR(
            node_logging_itf_->get_logger(), "JointLimiter: Joint '%s': invalid limits: %s",
            joint_names_[i].c_str(), reason.c_str());
        }
        return false;
      }
    }

    // The callback needs the hardware limits and the latest accepted request. Keep this state
    // out of the class to avoid changing the ABI of the limiter interface.
    struct ParameterState
    {
      std::vector<joint_limits::JointLimits> hardware_limits;
      std::vector<joint_limits::JointLimits> requested_limits;
    };
    auto parameter_state = std::make_shared<ParameterState>();
    parameter_state->hardware_limits = joint_limits_;
    parameter_state->requested_limits = joint_limits_;

    if (has_parameter_interface() && has_logging_interface())
    {
      for (size_t i = 0; i < number_of_joints_; ++i)
      {
        if (!declare_parameters(
              joint_names_[i], node_param_itf_, node_logging_itf_,
              parameter_state->hardware_limits[i]))
        {
          RCLCPP_ERROR(
            node_logging_itf_->get_logger(),
            "JointLimiter: Joint '%s': parameter declaration has failed", joint_names_[i].c_str());
          return false;
        }
        joint_limits::JointLimits requested_limits = parameter_state->hardware_limits[i];
        if (!get_joint_limits(
              joint_names_[i], node_param_itf_, node_logging_itf_, requested_limits))
        {
          RCLCPP_ERROR(
            node_logging_itf_->get_logger(),
            "JointLimiter: Joint '%s': getting parameters has failed", joint_names_[i].c_str());
          return false;
        }
        std::string reason;
        if (!joint_limits::is_valid_joint_limits(requested_limits, reason))
        {
          RCLCPP_ERROR(
            node_logging_itf_->get_logger(),
            "JointLimiter: Joint '%s': invalid limits in parameters: %s. "
            "The affected limits are taken from the hardware instead.",
            joint_names_[i].c_str(), reason.c_str());
        }
        else if (!joint_limits::is_within_hardware_limits(
                   parameter_state->hardware_limits[i], requested_limits, reason))
        {
          RCLCPP_ERROR(
            node_logging_itf_->get_logger(),
            "JointLimiter: Joint '%s': parameters would loosen the hardware limits: %s. "
            "Requested values are clamped to the hardware limits.",
            joint_names_[i].c_str(), reason.c_str());
        }
        const auto effective_limits = joint_limits::merge_limits_tighten_only(
          parameter_state->hardware_limits[i], requested_limits);
        parameter_state->requested_limits[i] = effective_limits;
        joint_limits_[i] = effective_limits;
        RCLCPP_INFO(
          node_logging_itf_->get_logger(), "Limits for joint %zu (%s) are:\n%s", i,
          joint_names_[i].c_str(), joint_limits_[i].to_string().c_str());
      }
    }

    // Always hand the initial limits over to the real-time thread, also when no node
    // interfaces are available and the limits came directly from the robot description.
    updated_limits_.set(joint_limits_);

    if (has_parameter_interface() && has_logging_interface())
    {
      auto on_parameter_event_callback =
        [this, parameter_state](const std::vector<rclcpp::Parameter> & parameters)
      {
        rcl_interfaces::msg::SetParametersResult set_parameters_result;
        set_parameters_result.successful = true;

        std::vector<joint_limits::JointLimits> updated_joint_limits =
          parameter_state->requested_limits;
        bool changed = false;

        for (size_t i = 0; i < number_of_joints_; ++i)
        {
          joint_limits::JointLimits requested_limits = updated_joint_limits[i];
          if (!joint_limits::check_for_limits_update(
                joint_names_[i], parameters, node_logging_itf_, requested_limits))
          {
            continue;
          }
          std::string reason;
          if (!joint_limits::is_valid_joint_limits(requested_limits, reason))
          {
            set_parameters_result.successful = false;
            set_parameters_result.reason =
              fmt::format("Joint '{}': invalid limits: {}", joint_names_[i], reason);
            return set_parameters_result;
          }
          if (!joint_limits::is_within_hardware_limits(
                parameter_state->hardware_limits[i], requested_limits, reason))
          {
            set_parameters_result.successful = false;
            set_parameters_result.reason = fmt::format(
              "Joint '{}': parameters would loosen the hardware limits: {}", joint_names_[i],
              reason);
            return set_parameters_result;
          }
          updated_joint_limits[i] = joint_limits::merge_limits_tighten_only(
            parameter_state->hardware_limits[i], requested_limits);
          changed = true;
        }

        if (changed)
        {
          parameter_state->requested_limits = updated_joint_limits;
          updated_limits_.set(updated_joint_limits);
          RCLCPP_INFO(node_logging_itf_->get_logger(), "Limits are dynamically updated!");
        }

        return set_parameters_result;
      };

      parameter_callback_ =
        node_param_itf_->add_on_set_parameters_callback(on_parameter_event_callback);
    }

    return on_init();
  }

  /**
   * @brief Initialize joints using a Node pointer.
   *
   * For details see other init method.
   */
  virtual bool init(
    const std::vector<std::string> & joint_names, const rclcpp::Node::SharedPtr & node,
    const std::string & robot_description_topic = "/robot_description")
  {
    return init(
      joint_names, node->get_node_parameters_interface(), node->get_node_logging_interface(),
      robot_description_topic);
  }

  /**
   * @brief Initialize joints using a LifecycleNode pointer.
   *
   * For details see other init method.
   */
  virtual bool init(
    const std::vector<std::string> & joint_names,
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & lifecycle_node,
    const std::string & robot_description_topic = "/robot_description")
  {
    return init(
      joint_names, lifecycle_node->get_node_parameters_interface(),
      lifecycle_node->get_node_logging_interface(), robot_description_topic);
  }

  virtual bool configure(const JointLimitsStateDataType & current_joint_states)
  {
    return on_configure(current_joint_states);
  }

  /**
   * @brief Enforce joint limits to desired joint state for multiple physical quantities.
   *
   * Generic enforce method that calls implementation-specific `on_enforce` method.
   *
   * @param[in] current_joint_states current joint states a robot is in.
   * @param[in,out] desired_joint_states joint state that should be adjusted to obey the limits.
   * @param[in] dt time delta to calculate missing integrals and derivation in joint limits.
   * @return true if limits are enforced, otherwise false.
   */
  virtual bool enforce(
    const JointLimitsStateDataType & current_joint_states,
    JointLimitsStateDataType & desired_joint_states, const rclcpp::Duration & dt)
  {
    auto joint_limits_op = updated_limits_.try_get();
    if (joint_limits_op.has_value())
    {
      joint_limits_ = joint_limits_op.value();
      return on_enforce(current_joint_states, desired_joint_states, dt);
    }
    else
    {
      return false;
    }
  }

  virtual void reset_internals() = 0;

protected:
  /**
   * @brief Initialize the limiter's internal states and libraries.
   *
   * Implementation-specific initialization of limiter's internal states and libraries.
   * @return true if initialization was successful, otherwise false.
   */
  virtual bool on_init() = 0;

  /**
   * @brief Configure the limiter's internal states and libraries.
   *
   * Implementation-specific configuration of limiter's internal states and libraries.
   * @return true if initialization was successful, otherwise false.
   */
  virtual bool on_configure(const JointLimitsStateDataType & current_joint_states) = 0;

  /**
   * @brief Enforce joint limits for multiple dependent physical quantities.
   *
   * Filter-specific implementation of the joint limits enforce algorithm for multiple dependent
   * physical quantities.
   *
   * @param[in] current_joint_states current joint states a robot is in.
   * @param[in,out] desired_joint_states joint state that should be adjusted to obey the limits.
   * @param[in] dt time delta to calculate missing integrals and derivation in joint limits.
   * @return true if limits are enforced, otherwise false.
   */
  virtual bool on_enforce(
    const JointLimitsStateDataType & current_joint_states,
    JointLimitsStateDataType & desired_joint_states, const rclcpp::Duration & dt) = 0;

  /**
   * @brief Checks if the logging interface is set.
   *
   * @return true if the logging interface is available, otherwise false.
   *
   * @note this way of interfacing would be useful for instances where the logging interface is not
   * available, for example in the ResourceManager or ResourceStorage classes.
   */
  bool has_logging_interface() const { return node_logging_itf_ != nullptr; }

  /**
   * @brief Checks if the parameter interface is set.
   *
   * @return true if the parameter interface is available, otherwise false.
   *
   * @note this way of interfacing would be useful for instances where the logging interface is
   * not available, for example in the ResourceManager or ResourceStorage classes.
   */
  bool has_parameter_interface() const { return node_param_itf_ != nullptr; }

  size_t number_of_joints_;
  std::vector<std::string> joint_names_;
  std::vector<joint_limits::JointLimits> joint_limits_;
  std::vector<joint_limits::SoftJointLimits> soft_joint_limits_;
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_param_itf_;
  rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr node_logging_itf_;

private:
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  realtime_tools::RealtimeThreadSafeBox<std::vector<joint_limits::JointLimits>> updated_limits_;
};

}  // namespace joint_limits

#endif  // JOINT_LIMITS__JOINT_LIMITER_INTERFACE_HPP_
