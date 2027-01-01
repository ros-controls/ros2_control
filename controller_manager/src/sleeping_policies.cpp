// Copyright 2026 ROS2-Control Development Team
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

#include "controller_manager/sleeping_policies.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <thread>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/logging.hpp"

namespace controller_manager
{
NominalTimestamp advance_nominal_timestamp(
  const rclcpp::Time & anchor, const rclcpp::Duration & elapsed,
  const std::chrono::nanoseconds & nominal_period)
{
  const double period_seconds = std::chrono::duration<double>(nominal_period).count();
  const double elapsed_seconds = elapsed.seconds();
  int64_t cycles = static_cast<int64_t>(std::llround(elapsed_seconds / period_seconds));
  if (cycles < 1)
  {
    cycles = 1;
  }
  const auto applied_period = std::chrono::nanoseconds(nominal_period.count() * cycles);
  return NominalTimestamp{
    anchor + rclcpp::Duration(applied_period), rclcpp::Duration(applied_period)};
}
}  // namespace controller_manager

bool sleep_for_sim_time(
  std::shared_ptr<controller_manager::ControllerManager> cm,
  controller_manager::ControlLoopState & state)
{
  // Implement sleep logic for simulated time
  try
  {
    cm->get_clock()->sleep_until(state.previous_time + state.period);
  }
  catch (const std::runtime_error & e)
  {
    RCLCPP_ERROR(
      cm->get_logger(), "sleep_until failed with error: %s. Exiting control loop and aborting....",
      e.what());
    return false;
  }
  return true;  // Placeholder return value
}

void sleep_for_blocking_read_write(
  std::shared_ptr<controller_manager::ControllerManager> cm,
  const controller_manager::ControlLoopTimingConfig & config,
  controller_manager::ControlLoopState & state)
{
  const bool cycle_too_short = (state.cycle_end_time - state.previous_time).nanoseconds() <
                               static_cast<rcl_duration_value_t>(config.minimum_cycle_time * 1e9);
  // Nothing blocked, but without ACTIVE hardware that is expected: write() is not called and an
  // INACTIVE or UNCONFIGURED component can't pace the loop, so keep update_rate silently.
  if (cycle_too_short && !cm->has_active_hardware_components())
  {
    sleep_for_periodic_cycle(cm, config, state);
    return;
  }
  if (cycle_too_short)
  {
    RCLCPP_WARN_THROTTLE(
      cm->get_logger(), *cm->get_clock(), 1000,
      "Last control cycle was shorter than the minimum cycle time while blocking read or "
      "write is configured. Is the hardware interface not blocking correctly?");
    std::this_thread::sleep_for(
      std::chrono::microseconds(static_cast<int>(config.minimum_cycle_time * 1e6)));
  }
  // Keep the periodic schedule current, so that a later fallback doesn't see a huge overrun
  state.next_iteration_time = std::chrono::steady_clock::now();
}

void sleep_for_periodic_cycle(
  std::shared_ptr<controller_manager::ControllerManager> cm,
  const controller_manager::ControlLoopTimingConfig & config,
  controller_manager::ControlLoopState & state)
{
  state.next_iteration_time += state.period;
  const auto time_now = std::chrono::steady_clock::now();
  if (config.manage_overruns && state.next_iteration_time < time_now)
  {
    const double time_diff =
      static_cast<double>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(time_now - state.next_iteration_time)
          .count()) /
      1.e6;
    const double cm_period = 1.e3 / static_cast<double>(cm->get_update_rate());
    const int overrun_count = static_cast<int>(std::ceil(time_diff / cm_period));
    RCLCPP_WARN_THROTTLE(
      cm->get_logger(), *cm->get_clock(), 1000,
      "Overrun detected! The controller manager missed its desired rate of %d Hz. The loop "
      "took %f ms (missed cycles : %d).",
      cm->get_update_rate(), time_diff + cm_period, overrun_count + 1);
    state.next_iteration_time += (overrun_count * state.period);
  }
  std::this_thread::sleep_until(state.next_iteration_time);
}
