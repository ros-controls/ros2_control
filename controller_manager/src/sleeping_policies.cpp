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
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/utilities.hpp"

bool sleep_for_sim_time(
  std::shared_ptr<controller_manager::ControllerManager> cm,
  controller_manager::ControlLoopState & state)
{
  auto clock = cm->get_clock();
  if (state.previous_time.get_clock_type() != clock->get_clock_type())
  {
    RCLCPP_ERROR(
      cm->get_logger(),
      "sleep_until failed: clock type mismatch between previous_time and controller manager "
      "clock.");
    return false;
  }

  auto deadline = state.previous_time + state.period;
  if (clock->get_clock_type() != RCL_ROS_TIME || !clock->ros_time_is_active())
  {
    try
    {
      clock->sleep_until(deadline);
    }
    catch (const std::runtime_error & e)
    {
      RCLCPP_ERROR(
        cm->get_logger(),
        "sleep_until failed with error: %s. Exiting control loop and aborting....", e.what());
      return false;
    }
    return true;
  }

  struct JumpState
  {
    std::mutex mtx;
    std::condition_variable cv;
    bool jumped_backward = false;
    bool clock_changed = false;
    bool clock_updated = false;
  };
  auto jump_state = std::make_shared<JumpState>();

  rcl_jump_threshold_t threshold;
  threshold.on_clock_change = true;
  threshold.min_forward.nanoseconds = 1;
  threshold.min_backward.nanoseconds = -1;

  auto jump_handler = clock->create_jump_callback(
    nullptr,
    [jump_state](const rcl_time_jump_t & jump)
    {
      std::lock_guard<std::mutex> lock(jump_state->mtx);
      if (jump.delta.nanoseconds < 0)
      {
        jump_state->jumped_backward = true;
      }
      if (
        jump.clock_change != RCL_ROS_TIME_NO_CHANGE &&
        jump.clock_change != RCL_SYSTEM_TIME_NO_CHANGE)
      {
        jump_state->clock_changed = true;
      }
      jump_state->clock_updated = true;
      jump_state->cv.notify_all();
    },
    threshold);

  while (rclcpp::ok())
  {
    {
      std::lock_guard<std::mutex> lock(jump_state->mtx);
      jump_state->clock_updated = false;
    }

    const auto now = clock->now();
    bool did_jump_backward = false;
    bool did_clock_change = false;
    {
      std::lock_guard<std::mutex> lock(jump_state->mtx);
      did_jump_backward = jump_state->jumped_backward;
      did_clock_change = jump_state->clock_changed;
    }

    if (did_jump_backward || now < state.previous_time)
    {
      RCLCPP_WARN_THROTTLE(
        cm->get_logger(), *clock, 1000,
        "Detected backward simulation time jump; rebasing control loop deadline.");
      {
        std::lock_guard<std::mutex> lock(jump_state->mtx);
        jump_state->jumped_backward = false;
      }
      if (!clock->started())
      {
        try
        {
          clock->wait_until_started();
        }
        catch (const std::runtime_error & e)
        {
          RCLCPP_ERROR(
            cm->get_logger(),
            "wait_until_started failed with error: %s. Exiting control loop and aborting....",
            e.what());
          return false;
        }
      }
      const auto rebased_time = clock->now();
      state.previous_time = rebased_time;
      deadline = rebased_time + state.period;
      continue;
    }

    if (did_clock_change || (now > state.previous_time && now >= deadline))
    {
      return true;
    }

    std::unique_lock<std::mutex> lock(jump_state->mtx);
    jump_state->cv.wait_for(
      lock, std::chrono::milliseconds(50),
      [jump_state]() {
        return jump_state->jumped_backward || jump_state->clock_changed ||
               jump_state->clock_updated;
      });
  }

  return false;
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
