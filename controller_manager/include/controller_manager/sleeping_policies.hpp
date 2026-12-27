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

#pragma once

#include <chrono>
#include <memory>

#include "rclcpp/time.hpp"

namespace controller_manager
{
class ControllerManager;

struct ControlLoopTimingConfig
{
  bool use_sim_time{false};
  bool manage_overruns{true};
  bool expect_blocking_read_write{false};
  double minimum_cycle_time{0.0001};
};

struct ControlLoopState
{
  rclcpp::Time previous_time;
  std::chrono::steady_clock::time_point next_iteration_time;
  std::chrono::nanoseconds period{0};
  rclcpp::Time cycle_end_time;  //< The time when work was done in the current cycle.
};

/// Timestamp and elapsed period computed on a nominal timeline.
struct NominalTimestamp
{
  rclcpp::Time time;
  rclcpp::Duration period;
};

/// Compute the next timestamp on a nominal timeline anchored at @p anchor.
/**
 * Rounds @p elapsed (time since the anchor) to the nearest multiple of @p nominal_period,
 * advancing at least one period. A missed cycle therefore advances the timestamp by multiple
 * nominal periods while small arrival jitter does not affect it.
 */
NominalTimestamp advance_nominal_timestamp(
  const rclcpp::Time & anchor, const rclcpp::Duration & elapsed,
  const std::chrono::nanoseconds & nominal_period);
}  // namespace controller_manager

bool sleep_for_sim_time(
  std::shared_ptr<controller_manager::ControllerManager> cm,
  controller_manager::ControlLoopState & state);

/// Sleep policy for hardware whose read() or write() blocks to pace the control loop.
/**
 * Doesn't sleep if the last cycle took at least config.minimum_cycle_time, as read() or write()
 * blocked. If it was shorter and a hardware component is ACTIVE, warns and sleeps for
 * minimum_cycle_time. If it was shorter and no component is ACTIVE (write() is not called, and an
 * UNCONFIGURED one isn't read either), falls back to sleep_for_periodic_cycle() without warning.
 */
void sleep_for_blocking_read_write(
  std::shared_ptr<controller_manager::ControllerManager> cm,
  const controller_manager::ControlLoopTimingConfig & config,
  controller_manager::ControlLoopState & state);

void sleep_for_periodic_cycle(
  std::shared_ptr<controller_manager::ControllerManager> cm,
  const controller_manager::ControlLoopTimingConfig & config,
  controller_manager::ControlLoopState & state);
