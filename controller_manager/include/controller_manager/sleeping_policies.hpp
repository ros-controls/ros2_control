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
}  // namespace controller_manager

/**
 * Sleep for one control period on the controller manager's (simulated) ROS clock.
 *
 * The wait is relative to the current clock reading, so a backward clock jump (e.g. a simulation
 * reset) does not block the control loop.
 *
 * \param cm Controller manager providing the clock.
 * \param state Control loop state; only `period` is used.
 * \return false if the sleep failed (e.g. the clock was shut down) and the loop should exit.
 */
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
