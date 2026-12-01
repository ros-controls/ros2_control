// Copyright 2025 ros2_control Development Team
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

#include "hardware_interface/hardware_component_interface.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "hardware_interface/helpers.hpp"
#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/statistics_types.hpp"
#include "rcl/arguments.h"
#include "rclcpp/node_options.hpp"
#include "rclcpp/qos.hpp"

namespace hardware_interface
{

namespace
{
/// Measures the period of the read/write cycles actually executed. For async components this runs
/// in the async thread, as the trigger time seen by the RT loop says nothing about overruns.
struct CycleTracker
{
  static constexpr int64_t UNSET = std::numeric_limits<int64_t>::min();

  /// Called with the time of the cycle being executed (from the async thread for async components).
  void record(const rclcpp::Time & time)
  {
    const int64_t now_ns = time.nanoseconds();
    const int64_t prev_ns = last_time_ns.exchange(now_ns, std::memory_order_relaxed);
    if (prev_ns != UNSET && now_ns > prev_ns)
    {
      pending_period_ns.store(now_ns - prev_ns, std::memory_order_relaxed);
    }
  }

  /// Called from the RT thread; returns the latest period only once per completed cycle.
  /// A single exchange hands the period over, so a concurrent record() can't make it report the
  /// same period twice.
  std::optional<std::chrono::nanoseconds> consume()
  {
    const int64_t period = pending_period_ns.exchange(UNSET, std::memory_order_relaxed);
    if (period == UNSET)
    {
      return std::nullopt;
    }
    return std::chrono::nanoseconds(period);
  }

  /// Forget the last cycle time and the pending period, so neither a pause nor a cycle executed
  /// before it shows up in the statistics after the transition.
  void reset()
  {
    last_time_ns.store(UNSET, std::memory_order_relaxed);
    pending_period_ns.store(UNSET, std::memory_order_relaxed);
  }

  std::atomic<int64_t> last_time_ns{UNSET};
  std::atomic<int64_t> pending_period_ns{UNSET};
};
}  // namespace

class HardwareComponentInterface::HardwareComponentInterfaceImpl
{
public:
  HardwareComponentInterfaceImpl() : logger_(rclcpp::get_logger("hardware_component_interface")) {}

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  rclcpp::Node::SharedPtr hardware_component_node_ = nullptr;
  // interface names to Handle accessed through getters/setters
  std::unordered_map<std::string, StateInterface::SharedPtr> hardware_states_;
  std::unordered_map<std::string, CommandInterface::SharedPtr> hardware_commands_;
  std::atomic<uint8_t> lifecycle_id_cache_ = lifecycle_msgs::msg::State::PRIMARY_STATE_UNKNOWN;
  std::atomic<return_type> read_return_info_ = return_type::OK;
  std::atomic<return_type> write_return_info_ = return_type::OK;
  CycleTracker read_cycle_;
  CycleTracker write_cycle_;
  // Reads and writes completed by the async thread, so that trigger_read() and trigger_write()
  // report the execution time of each one once, rather than the last one on every call
  ros2_control::CompletedExecutionRecord read_execution_record_;
  ros2_control::CompletedExecutionRecord write_execution_record_;

  std::shared_ptr<rclcpp::Publisher<control_msgs::msg::HardwareStatus>> hardware_status_publisher_;
  realtime_tools::RealtimeThreadSafeBox<std::optional<control_msgs::msg::HardwareStatus>>
    hardware_status_box_;
  rclcpp::TimerBase::SharedPtr hardware_status_timer_;
};

HardwareComponentInterface::HardwareComponentInterface()
: lifecycle_state_(
    rclcpp_lifecycle::State(
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNKNOWN, lifecycle_state_names::UNKNOWN)),
  impl_(std::make_unique<HardwareComponentInterfaceImpl>())
{
}

HardwareComponentInterface::~HardwareComponentInterface()
{
  if (async_handler_)
  {
    async_handler_->stop_thread();
  }
  async_handler_.reset();
}

CallbackReturn HardwareComponentInterface::init(
  const hardware_interface::HardwareComponentParams & params)
{
  impl_->clock_ = params.clock;
  impl_->logger_ = params.logger;
  info_ = params.hardware_info;
  if (params.hardware_info.is_async)
  {
    realtime_tools::AsyncFunctionHandlerParams async_thread_params;
    async_thread_params.thread_priority = info_.async_params.thread_priority;
    async_thread_params.scheduling_policy =
      realtime_tools::AsyncSchedulingPolicy(info_.async_params.scheduling_policy);
    async_thread_params.cpu_affinity_cores = info_.async_params.cpu_affinity_cores;
    async_thread_params.clock = params.clock;
    async_thread_params.logger = get_logger();
    async_thread_params.exec_rate = params.hardware_info.rw_rate;
    async_thread_params.print_warnings = info_.async_params.print_warnings;
    RCLCPP_INFO(
      get_logger(), "Starting async handler with scheduler priority: %d and policy : %s",
      info_.async_params.thread_priority,
      async_thread_params.scheduling_policy.to_string().c_str());
    async_handler_ = std::make_unique<realtime_tools::AsyncFunctionHandler<return_type>>();
    const bool is_sensor_type = (info_.type == "sensor");
    async_handler_->init(
      [this, is_sensor_type](const rclcpp::Time & time, const rclcpp::Duration & period)
      {
        impl_->read_cycle_.record(time);
        const auto read_start_time = std::chrono::steady_clock::now();
        const auto ret_read = read(time, period);
        const auto read_end_time = std::chrono::steady_clock::now();
        impl_->read_return_info_.store(ret_read, std::memory_order_release);
        impl_->read_execution_record_.publish(
          std::chrono::duration_cast<std::chrono::nanoseconds>(read_end_time - read_start_time));
        if (ret_read != return_type::OK)
        {
          return ret_read;
        }
        if (
          !is_sensor_type && impl_->lifecycle_id_cache_.load(std::memory_order_acquire) ==
                               lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        {
          impl_->write_cycle_.record(time);
          const auto write_start_time = std::chrono::steady_clock::now();
          const auto ret_write = write(time, period);
          const auto write_end_time = std::chrono::steady_clock::now();
          impl_->write_return_info_.store(ret_write, std::memory_order_release);
          impl_->write_execution_record_.publish(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
              write_end_time - write_start_time));
          return ret_write;
        }
        return return_type::OK;
      },
      async_thread_params);
    async_handler_->start_thread();
  }

  if (auto locked_executor = params.executor.lock())
  {
    std::string node_name = hardware_interface::to_lower_case(params.hardware_info.name);
    std::replace(node_name.begin(), node_name.end(), '/', '_');

    auto options = define_custom_node_options();
    // extend (not replace) the plugin's custom arguments, then append the ones from the CM
    std::vector<std::string> node_arguments = options.arguments();
    if (!ros2_control::has_item(node_arguments, std::string(RCL_ROS_ARGS_FLAG)))
    {
      node_arguments.push_back(RCL_ROS_ARGS_FLAG);
    }
    node_arguments.insert(node_arguments.end(), {RCL_REMAP_FLAG, "__node:=" + node_name});
    if (
      !params.node_options_args.empty() &&
      !ros2_control::has_item(params.node_options_args, std::string(RCL_ROS_ARGS_FLAG)))
    {
      node_arguments.push_back(RCL_ROS_ARGS_FLAG);
    }
    node_arguments.insert(
      node_arguments.end(), params.node_options_args.begin(), params.node_options_args.end());
    options.arguments(node_arguments);
    // only the explicitly forwarded arguments apply, as for the controllers
    options.use_global_arguments(false);

    impl_->hardware_component_node_ =
      std::make_shared<rclcpp::Node>(node_name, params.node_namespace, options);
    locked_executor->add_node(impl_->hardware_component_node_->get_node_base_interface());
  }
  else
  {
    RCLCPP_WARN(
      params.logger,
      "Executor is not available during hardware component initialization for '%s'. Skipping "
      "node creation!",
      params.hardware_info.name.c_str());
  }

  double publish_rate = 0.0;
  auto it = info_.hardware_parameters.find("status_publish_rate");
  if (it != info_.hardware_parameters.end())
  {
    try
    {
      publish_rate = hardware_interface::stod(it->second);
    }
    catch (const std::invalid_argument &)
    {
      RCLCPP_WARN(
        get_logger(), "Invalid 'status_publish_rate' parameter. Using default %.1f Hz.",
        publish_rate);
    }
  }

  if (publish_rate > 0.0)
  {
    control_msgs::msg::HardwareStatus status_msg_template;
    if (init_hardware_status_message(status_msg_template) != CallbackReturn::SUCCESS)
    {
      RCLCPP_ERROR(get_logger(), "User-defined 'init_hardware_status_message' failed.");
      return CallbackReturn::ERROR;
    }

    if (!status_msg_template.hardware_device_states.empty())
    {
      if (!impl_->hardware_component_node_)
      {
        RCLCPP_WARN(
          get_logger(),
          "Hardware status message was configured, but no node is available for the publisher. "
          "Publisher will not be created.");
      }
      else
      {
        try
        {
          impl_->hardware_status_publisher_ =
            impl_->hardware_component_node_->create_publisher<control_msgs::msg::HardwareStatus>(
              "~/hardware_status", rclcpp::SystemDefaultsQoS());

          impl_->hardware_status_timer_ = impl_->hardware_component_node_->create_wall_timer(
            std::chrono::duration<double>(1.0 / publish_rate),
            [this]()
            {
              std::optional<control_msgs::msg::HardwareStatus> msg_to_publish_opt;
              impl_->hardware_status_box_.get(msg_to_publish_opt);

              if (msg_to_publish_opt.has_value() && impl_->hardware_status_publisher_)
              {
                control_msgs::msg::HardwareStatus & msg = msg_to_publish_opt.value();
                if (update_hardware_status_message(msg) != return_type::OK)
                {
                  RCLCPP_WARN_THROTTLE(
                    get_logger(), *impl_->clock_, 1000,
                    "User's update_hardware_status_message() failed for '%s'.", info_.name.c_str());
                  return;
                }
                msg.header.stamp = this->get_clock()->now();
                impl_->hardware_status_publisher_->publish(msg);
              }
            });
          impl_->hardware_status_box_.set(std::make_optional(status_msg_template));
        }
        catch (const std::exception & e)
        {
          RCLCPP_ERROR(
            get_logger(), "Exception during publisher/timer setup for hardware status: %s",
            e.what());
          return CallbackReturn::ERROR;
        }
      }
    }
    else
    {
      RCLCPP_WARN(
        get_logger(),
        "`status_publish_rate` was set to a non-zero value, but no hardware status message was "
        "configured. Publisher will not be created. Are you sure "
        "init_hardware_status_message() is set up properly?");
    }
  }

  hardware_interface::HardwareComponentInterfaceParams interface_params;
  interface_params.hardware_info = info_;
  interface_params.executor = params.executor;
  return on_init(interface_params);
}

CallbackReturn HardwareComponentInterface::init_hardware_status_message(
  control_msgs::msg::HardwareStatus & /*msg_template*/)
{
  // Default implementation does nothing, disabling the feature.
  return CallbackReturn::SUCCESS;
}

return_type HardwareComponentInterface::update_hardware_status_message(
  control_msgs::msg::HardwareStatus & /*msg*/)
{
  // Default implementation does nothing.
  return return_type::OK;
}

CallbackReturn HardwareComponentInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  info_ = params.hardware_info;
  if (info_.type == "actuator")
  {
    parse_state_interface_descriptions(info_.joints, joint_state_interfaces_);
    parse_command_interface_descriptions(info_.joints, joint_command_interfaces_);
  }
  else if (info_.type == "sensor")
  {
    parse_state_interface_descriptions(info_.joints, joint_state_interfaces_);
    parse_state_interface_descriptions(info_.sensors, sensor_state_interfaces_);
  }
  else if (info_.type == "system")
  {
    parse_state_interface_descriptions(info_.joints, joint_state_interfaces_);
    parse_state_interface_descriptions(info_.sensors, sensor_state_interfaces_);
    parse_state_interface_descriptions(info_.gpios, gpio_state_interfaces_);
    parse_command_interface_descriptions(info_.joints, joint_command_interfaces_);
    parse_command_interface_descriptions(info_.gpios, gpio_command_interfaces_);
  }
  return CallbackReturn::SUCCESS;
}

rclcpp::NodeOptions HardwareComponentInterface::define_custom_node_options() const
{
  rclcpp::NodeOptions node_options;
// \note The versions conditioning is added here to support the source-compatibility with Humble
#if RCLCPP_VERSION_MAJOR >= 21
  node_options.enable_logger_service(true);
#endif
  return node_options;
}

std::vector<hardware_interface::InterfaceDescription>
HardwareComponentInterface::export_unlisted_state_interface_descriptions()
{
  // return empty vector by default.
  return {};
}

std::vector<StateInterface::ConstSharedPtr> HardwareComponentInterface::on_export_state_interfaces()
{
  // import the unlisted interfaces
  std::vector<hardware_interface::InterfaceDescription> unlisted_interface_descriptions =
    export_unlisted_state_interface_descriptions();

  std::vector<StateInterface::ConstSharedPtr> state_interfaces;
  state_interfaces.reserve(
    unlisted_interface_descriptions.size() + joint_state_interfaces_.size() +
    sensor_state_interfaces_.size() + gpio_state_interfaces_.size());

  // add InterfaceDescriptions and create the StateInterfaces from the descriptions and add to
  // maps.
  for (const auto & description : unlisted_interface_descriptions)
  {
    auto name = description.get_name();
    unlisted_state_interfaces_.insert(std::make_pair(name, description));
    auto state_interface = std::make_shared<StateInterface>(description);
    impl_->hardware_states_.insert(std::make_pair(name, state_interface));
    unlisted_states_.push_back(state_interface);
    state_interfaces.push_back(std::const_pointer_cast<const StateInterface>(state_interface));
  }

  for (const auto & [name, descr] : joint_state_interfaces_)
  {
    auto state_interface = std::make_shared<StateInterface>(descr);
    impl_->hardware_states_.insert(std::make_pair(name, state_interface));
    joint_states_.push_back(state_interface);
    state_interfaces.push_back(std::const_pointer_cast<const StateInterface>(state_interface));
  }
  for (const auto & [name, descr] : sensor_state_interfaces_)
  {
    auto state_interface = std::make_shared<StateInterface>(descr);
    impl_->hardware_states_.insert(std::make_pair(name, state_interface));
    sensor_states_.push_back(state_interface);
    state_interfaces.push_back(std::const_pointer_cast<const StateInterface>(state_interface));
  }
  for (const auto & [name, descr] : gpio_state_interfaces_)
  {
    auto state_interface = std::make_shared<StateInterface>(descr);
    impl_->hardware_states_.insert(std::make_pair(name, state_interface));
    gpio_states_.push_back(state_interface);
    state_interfaces.push_back(std::const_pointer_cast<const StateInterface>(state_interface));
  }
  return state_interfaces;
}

std::vector<hardware_interface::InterfaceDescription>
HardwareComponentInterface::export_unlisted_command_interface_descriptions()
{
  // return empty vector by default.
  return {};
}

std::vector<CommandInterface::SharedPtr> HardwareComponentInterface::on_export_command_interfaces()
{
  // import the unlisted interfaces
  std::vector<hardware_interface::InterfaceDescription> unlisted_interface_descriptions =
    export_unlisted_command_interface_descriptions();

  std::vector<CommandInterface::SharedPtr> command_interfaces;
  command_interfaces.reserve(
    unlisted_interface_descriptions.size() + joint_command_interfaces_.size() +
    gpio_command_interfaces_.size());

  // add InterfaceDescriptions and create the CommandInterfaces from the descriptions and add to
  // maps.
  for (const auto & description : unlisted_interface_descriptions)
  {
    auto name = description.get_name();
    unlisted_command_interfaces_.insert(std::make_pair(name, description));
    auto command_interface = std::make_shared<CommandInterface>(description);
    impl_->hardware_commands_.insert(std::make_pair(name, command_interface));
    unlisted_commands_.push_back(command_interface);
    command_interfaces.push_back(command_interface);
  }

  for (const auto & [name, descr] : joint_command_interfaces_)
  {
    auto command_interface = std::make_shared<CommandInterface>(descr);
    impl_->hardware_commands_.insert(std::make_pair(name, command_interface));
    joint_commands_.push_back(command_interface);
    command_interfaces.push_back(command_interface);
  }

  for (const auto & [name, descr] : gpio_command_interfaces_)
  {
    auto command_interface = std::make_shared<CommandInterface>(descr);
    impl_->hardware_commands_.insert(std::make_pair(name, command_interface));
    gpio_commands_.push_back(command_interface);
    command_interfaces.push_back(command_interface);
  }
  return command_interfaces;
}

return_type HardwareComponentInterface::prepare_command_mode_switch(
  const std::vector<std::string> & /*start_interfaces*/,
  const std::vector<std::string> & /*stop_interfaces*/)
{
  return return_type::OK;
}

return_type HardwareComponentInterface::perform_command_mode_switch(
  const std::vector<std::string> & /*start_interfaces*/,
  const std::vector<std::string> & /*stop_interfaces*/)
{
  return return_type::OK;
}

HardwareComponentCycleStatus HardwareComponentInterface::trigger_read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  HardwareComponentCycleStatus status;
  status.result = return_type::ERROR;
  if (info_.is_async)
  {
    status.result = impl_->read_return_info_.load(std::memory_order_acquire);
    status.cycle_period = impl_->read_cycle_.consume();
    const auto result = async_handler_->trigger_async_callback(time, period);
    status.successful = result.first;
    if (!status.successful)
    {
      RCLCPP_WARN_EXPRESSION(
        get_logger(), info_.async_params.print_warnings,
        "Trigger read/write called while the previous async trigger is still in progress for "
        "hardware interface : '%s'. Failed to trigger read/write cycle!",
        info_.name.c_str());
      status.result = return_type::OK;
      return status;
    }
    // A detached or self-paced handler reports success on every call: only report the execution
    // time of a read completed since the last report, so a stalled async thread doesn't keep
    // feeding the statistics with its last one
    if (const auto completed_read = impl_->read_execution_record_.consume_new())
    {
      status.execution_time = completed_read->duration;
    }
  }
  else
  {
    impl_->read_cycle_.record(time);
    status.cycle_period = impl_->read_cycle_.consume();
    const auto start_time = std::chrono::steady_clock::now();
    status.successful = true;
    status.result = read(time, period);
    status.execution_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now() - start_time);
  }
  return status;
}

HardwareComponentCycleStatus HardwareComponentInterface::trigger_write(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  HardwareComponentCycleStatus status;
  status.result = return_type::ERROR;
  if (info_.is_async)
  {
    status.successful = true;
    // The write runs in the async read cycle: only report the execution time of a write completed
    // since the last call, so a stalled async thread doesn't keep feeding the statistics with it
    if (const auto completed_write = impl_->write_execution_record_.consume_new())
    {
      status.execution_time = completed_write->duration;
    }
    status.cycle_period = impl_->write_cycle_.consume();
    status.result = impl_->write_return_info_.load(std::memory_order_acquire);
  }
  else
  {
    impl_->write_cycle_.record(time);
    status.cycle_period = impl_->write_cycle_.consume();
    const auto start_time = std::chrono::steady_clock::now();
    status.successful = true;
    status.result = write(time, period);
    status.execution_time = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now() - start_time);
  }
  return status;
}

return_type HardwareComponentInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  return return_type::OK;
}

const std::string & HardwareComponentInterface::get_name() const { return info_.name; }

const std::string & HardwareComponentInterface::get_group_name() const { return info_.group; }

const rclcpp_lifecycle::State & HardwareComponentInterface::get_lifecycle_state() const
{
  return lifecycle_state_;
}

void HardwareComponentInterface::set_lifecycle_state(const rclcpp_lifecycle::State & new_state)
{
  lifecycle_state_ = new_state;
  impl_->lifecycle_id_cache_.store(new_state.id(), std::memory_order_release);
}

uint8_t HardwareComponentInterface::get_lifecycle_id() const
{
  return impl_->lifecycle_id_cache_.load(std::memory_order_acquire);
}

bool HardwareComponentInterface::has_state(const std::string & interface_name) const
{
  return impl_->hardware_states_.find(interface_name) != impl_->hardware_states_.end();
}

const StateInterface::SharedPtr & HardwareComponentInterface::get_state_interface_handle(
  const std::string & interface_name) const
{
  auto it = impl_->hardware_states_.find(interface_name);
  if (it == impl_->hardware_states_.end())
  {
    throw std::runtime_error(
      fmt::format(
        "The requested state interface not found: '{}' in hardware component: '{}'.",
        interface_name, info_.name));
  }
  return it->second;
}

bool HardwareComponentInterface::has_command(const std::string & interface_name) const
{
  return impl_->hardware_commands_.find(interface_name) != impl_->hardware_commands_.end();
}

const CommandInterface::SharedPtr & HardwareComponentInterface::get_command_interface_handle(
  const std::string & interface_name) const
{
  auto it = impl_->hardware_commands_.find(interface_name);
  if (it == impl_->hardware_commands_.end())
  {
    throw std::runtime_error(
      fmt::format(
        "The requested command interface not found: '{}' in hardware component: '{}'.",
        interface_name, info_.name));
  }
  return it->second;
}

rclcpp::Logger HardwareComponentInterface::get_logger() const { return impl_->logger_; }

rclcpp::Clock::SharedPtr HardwareComponentInterface::get_clock() const { return impl_->clock_; }

rclcpp::Node::SharedPtr HardwareComponentInterface::get_node() const
{
  return impl_->hardware_component_node_;
}

const HardwareInfo & HardwareComponentInterface::get_hardware_info() const { return info_; }

void HardwareComponentInterface::pause_async_operations()
{
  if (async_handler_)
  {
    async_handler_->pause_execution();
  }
  impl_->read_cycle_.reset();
  impl_->write_cycle_.reset();
}

void HardwareComponentInterface::stop_async_handler()
{
  if (async_handler_)
  {
    async_handler_->stop_thread();
    async_handler_.reset();
  }
}

void HardwareComponentInterface::prepare_for_activation()
{
  impl_->read_return_info_.store(return_type::OK, std::memory_order_release);
  impl_->read_execution_record_.discard();
  impl_->write_return_info_.store(return_type::OK, std::memory_order_release);
  impl_->write_execution_record_.discard();
}

void HardwareComponentInterface::enable_introspection(bool enable)
{
  if (enable)
  {
    stats_registrations_.enableAll();
  }
  else
  {
    stats_registrations_.disableAll();
  }
}

}  // namespace hardware_interface
