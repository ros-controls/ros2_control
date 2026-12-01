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

#include "controller_interface/controller_interface_base.hpp"

#include <atomic>
#include <functional>
#include <memory>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "hardware_interface/types/lifecycle_state_names.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace controller_interface
{
namespace
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using LifecycleId = std::atomic<uint8_t>;

// The lifecycle id cache lives outside of ControllerInterfaceBase to keep the ABI of humble.
// Calling get_current_state() of a humble lifecycle node from several threads is not thread-safe
// (https://github.com/ros-controls/ros2_control/issues/1917), so the real-time loop must not
// access the lifecycle node while another thread runs a lifecycle transition.
std::shared_mutex lifecycle_ids_mutex;
std::unordered_map<const ControllerInterfaceBase *, std::shared_ptr<LifecycleId>> lifecycle_ids;

/// Wrap a transition callback to cache the state the transition ends in for the callback's
/// result, according to the default state machine of rcl_lifecycle.
std::function<CallbackReturn(const rclcpp_lifecycle::State &)> cache_resulting_state(
  const std::shared_ptr<LifecycleId> & lifecycle_id,
  std::function<CallbackReturn(const rclcpp_lifecycle::State &)> callback, uint8_t on_success,
  uint8_t on_failure,
  uint8_t on_error = lifecycle_msgs::msg::State::TRANSITION_STATE_ERRORPROCESSING)
{
  return [lifecycle_id, callback, on_success, on_failure,
          on_error](const rclcpp_lifecycle::State & previous_state)
  {
    try
    {
      const auto ret = callback(previous_state);
      lifecycle_id->store(
        ret == CallbackReturn::SUCCESS   ? on_success
        : ret == CallbackReturn::FAILURE ? on_failure
                                         : on_error);
      return ret;
    }
    catch (...)
    {
      // rclcpp_lifecycle catches the exception and handles it like a returned ERROR
      lifecycle_id->store(on_error);
      throw;
    }
  };
}
}  // namespace

ControllerInterfaceBase::~ControllerInterfaceBase()
{
  // check if node is initialized and we still have a valid context
  if (
    node_.get() && get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED &&
    rclcpp::ok())
  {
    RCLCPP_DEBUG(
      get_node()->get_logger(),
      "Calling shutdown transition of controller node '%s' due to destruction.",
      get_node()->get_name());
    node_->shutdown();
  }
  std::unique_lock lock(lifecycle_ids_mutex);
  lifecycle_ids.erase(this);
}

return_type ControllerInterfaceBase::init(
  const std::string & controller_name, const std::string & namespace_,
  const rclcpp::NodeOptions & node_options)
{
  node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    controller_name, namespace_, node_options, false);  // disable LifecycleNode service interfaces
  const auto lifecycle_id = std::make_shared<LifecycleId>(node_->get_current_state().id());
  {
    std::unique_lock lock(lifecycle_ids_mutex);
    lifecycle_ids[this] = lifecycle_id;
  }

  try
  {
    auto_declare<int>("update_rate", 0);
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return return_type::ERROR;
  }

  switch (on_init())
  {
    case LifecycleNodeInterface::CallbackReturn::SUCCESS:
      break;
    case LifecycleNodeInterface::CallbackReturn::ERROR:
    case LifecycleNodeInterface::CallbackReturn::FAILURE:
      RCLCPP_DEBUG(
        get_node()->get_logger(),
        "Calling shutdown transition of controller node '%s' due to init failure.",
        get_node()->get_name());
      node_->shutdown();
      // no transition callbacks are registered yet to update the cached id
      lifecycle_id->store(node_->get_current_state().id());
      return return_type::ERROR;
  }

  using lifecycle_msgs::msg::State;
  using std::placeholders::_1;
  node_->register_on_configure(cache_resulting_state(
    lifecycle_id, std::bind(&ControllerInterfaceBase::on_configure, this, _1),
    State::PRIMARY_STATE_INACTIVE, State::PRIMARY_STATE_UNCONFIGURED));

  node_->register_on_cleanup(cache_resulting_state(
    lifecycle_id, std::bind(&ControllerInterfaceBase::on_cleanup, this, _1),
    State::PRIMARY_STATE_UNCONFIGURED, State::PRIMARY_STATE_INACTIVE));

  node_->register_on_activate(cache_resulting_state(
    lifecycle_id, std::bind(&ControllerInterfaceBase::on_activate, this, _1),
    State::PRIMARY_STATE_ACTIVE, State::PRIMARY_STATE_INACTIVE));

  node_->register_on_deactivate(cache_resulting_state(
    lifecycle_id, std::bind(&ControllerInterfaceBase::on_deactivate, this, _1),
    State::PRIMARY_STATE_INACTIVE, State::PRIMARY_STATE_ACTIVE));

  node_->register_on_shutdown(cache_resulting_state(
    lifecycle_id, std::bind(&ControllerInterfaceBase::on_shutdown, this, _1),
    State::PRIMARY_STATE_FINALIZED, State::PRIMARY_STATE_FINALIZED));

  node_->register_on_error(cache_resulting_state(
    lifecycle_id, std::bind(&ControllerInterfaceBase::on_error, this, _1),
    State::PRIMARY_STATE_UNCONFIGURED, State::PRIMARY_STATE_FINALIZED,
    State::PRIMARY_STATE_FINALIZED));

  return return_type::OK;
}

const rclcpp_lifecycle::State & ControllerInterfaceBase::configure()
{
  // TODO(destogl): this should actually happen in "on_configure" but I am not sure how to get
  // overrides correctly in combination with std::bind. The goal is to have the following calls:
  // 1. CM: controller.get_node()->configure()
  // 2. LifecycleNode: ControllerInterfaceBase::on_configure()
  // 3. ControllerInterfaceBase: <controller>::on_configure()
  // Then we don't need to do state-machine related checks.
  //
  // Other solution is to add check into the LifecycleNode if a transition is valid to trigger
  if (get_lifecycle_id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
  {
    update_rate_ = static_cast<unsigned int>(get_node()->get_parameter("update_rate").as_int());
  }

  return get_node()->configure();
}

void ControllerInterfaceBase::assign_interfaces(
  std::vector<hardware_interface::LoanedCommandInterface> && command_interfaces,
  std::vector<hardware_interface::LoanedStateInterface> && state_interfaces)
{
  command_interfaces_ = std::forward<decltype(command_interfaces)>(command_interfaces);
  state_interfaces_ = std::forward<decltype(state_interfaces)>(state_interfaces);
}

void ControllerInterfaceBase::release_interfaces()
{
  command_interfaces_.clear();
  state_interfaces_.clear();
}

const rclcpp_lifecycle::State & ControllerInterfaceBase::get_state() const
{
  if (!node_.get())
  {
    throw std::runtime_error("Lifecycle node hasn't been initialized yet!");
  }
  return node_->get_current_state();
}

uint8_t ControllerInterfaceBase::get_lifecycle_id() const
{
  // shortcut: a shared lock in the real-time loop, the cache can't be a member on humble (ABI)
  std::shared_lock lock(lifecycle_ids_mutex);
  const auto it = lifecycle_ids.find(this);
  if (it == lifecycle_ids.end())
  {
    throw std::runtime_error("Lifecycle node hasn't been initialized yet!");
  }
  return it->second->load();
}

std::shared_ptr<rclcpp_lifecycle::LifecycleNode> ControllerInterfaceBase::get_node()
{
  if (!node_.get())
  {
    throw std::runtime_error("Lifecycle node hasn't been initialized yet!");
  }
  return node_;
}

std::shared_ptr<rclcpp_lifecycle::LifecycleNode> ControllerInterfaceBase::get_node() const
{
  if (!node_.get())
  {
    throw std::runtime_error("Lifecycle node hasn't been initialized yet!");
  }
  return node_;
}

unsigned int ControllerInterfaceBase::get_update_rate() const { return update_rate_; }

}  // namespace controller_interface
