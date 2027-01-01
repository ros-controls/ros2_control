// Copyright 2026 Felix Exner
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

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "controller_manager/sleeping_policies.hpp"
#include "controller_manager_test_common.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr auto kMinimumCycleTimeS = 0.001;
constexpr int kUpdateRateHz = 100;
constexpr auto kTimingTolerance = 500us;

template <typename Func>
std::chrono::nanoseconds measure_execution(Func && func)
{
  const auto start = std::chrono::steady_clock::now();
  func();
  return std::chrono::steady_clock::now() - start;
}

void expect_sleep_for_period(std::chrono::nanoseconds elapsed, std::chrono::nanoseconds period)
{
  EXPECT_GE(elapsed, period - kTimingTolerance);
#if ROS2_CONTROL_STRICT_TIMING_TESTS
  // On a busy runner, the thread can be scheduled well after its wake-up time.
  EXPECT_LE(elapsed, period + kTimingTolerance);
#endif
}

class SleepingPoliciesTest : public ControllerManagerFixture<controller_manager::ControllerManager>
{
public:
  explicit SleepingPoliciesTest(std::vector<rclcpp::Parameter> extra_parameters = {})
  : ControllerManagerFixture(
      ros2_control_test_assets::minimal_robot_urdf, "",
      with_update_rate(std::move(extra_parameters)))
  {
  }

protected:
  void SetUp() override
  {
    ControllerManagerFixture::SetUp();
    pass_robot_description_to_cm_and_rm();
    executor_->add_node(cm_);
    executor_spin_future_ = std::async(std::launch::async, [this]() { executor_->spin(); });
    std::this_thread::sleep_for(50ms);
  }

  void TearDown() override
  {
    executor_->cancel();
    if (executor_spin_future_.valid())
    {
      executor_spin_future_.wait();
    }
    executor_->remove_node(cm_->get_node_base_interface());
    ControllerManagerFixture::TearDown();
  }

  std::future<void> executor_spin_future_;

private:
  static std::vector<rclcpp::Parameter> with_update_rate(std::vector<rclcpp::Parameter> parameters)
  {
    parameters.emplace_back("update_rate", kUpdateRateHz);
    return parameters;
  }
};

std::vector<rclcpp::Parameter> all_hardware_in(const std::string & state)
{
  return {rclcpp::Parameter(
    "hardware_components_initial_state." + state,
    std::vector<std::string>{"TestActuatorHardware", "TestSensorHardware", "TestSystemHardware"})};
}

class SleepingPoliciesWithUnconfiguredHardwareTest : public SleepingPoliciesTest
{
public:
  SleepingPoliciesWithUnconfiguredHardwareTest()
  : SleepingPoliciesTest(all_hardware_in("unconfigured"))
  {
  }
};

class SleepingPoliciesWithInactiveHardwareTest : public SleepingPoliciesTest
{
public:
  SleepingPoliciesWithInactiveHardwareTest() : SleepingPoliciesTest(all_hardware_in("inactive")) {}
};

/// A short cycle without active hardware must sleep for the period instead of minimum_cycle_time.
void expect_periodic_sleep_on_short_cycle(
  const std::shared_ptr<controller_manager::ControllerManager> & cm)
{
  ASSERT_FALSE(cm->has_active_hardware_components());
  const controller_manager::ControlLoopTimingConfig config{
    .expect_blocking_read_write = true, .minimum_cycle_time = kMinimumCycleTimeS};
  controller_manager::ControlLoopState state;
  state.period = std::chrono::nanoseconds(1'000'000'000 / kUpdateRateHz);
  state.next_iteration_time = std::chrono::steady_clock::now();
  state.previous_time = rclcpp::Time(1, 0);
  state.cycle_end_time =
    state.previous_time + rclcpp::Duration::from_seconds(kMinimumCycleTimeS / 2);

  const auto elapsed =
    measure_execution([&]() { sleep_for_blocking_read_write(cm, config, state); });

  expect_sleep_for_period(elapsed, state.period);
}

}  // namespace

TEST_F(SleepingPoliciesTest, sleep_for_blocking_read_write_does_not_sleep_when_cycle_is_long_enough)
{
  const controller_manager::ControlLoopTimingConfig config{
    .expect_blocking_read_write = true, .minimum_cycle_time = kMinimumCycleTimeS};
  controller_manager::ControlLoopState state;
  state.previous_time = rclcpp::Time(1, 0);
  state.cycle_end_time = state.previous_time + rclcpp::Duration::from_seconds(kMinimumCycleTimeS);

  const auto elapsed =
    measure_execution([&]() { sleep_for_blocking_read_write(cm_, config, state); });

  EXPECT_LT(elapsed, kTimingTolerance);
  // kept current so that falling back to the periodic sleep later doesn't report a huge overrun
  EXPECT_GE(state.next_iteration_time, std::chrono::steady_clock::now() - kTimingTolerance);
}

TEST_F(
  SleepingPoliciesWithUnconfiguredHardwareTest,
  sleep_for_blocking_read_write_sleeps_for_period_when_no_hardware_is_active)
{
  expect_periodic_sleep_on_short_cycle(cm_);
}

// write() is only called while ACTIVE, so hardware blocking in write() can't pace the loop
TEST_F(
  SleepingPoliciesWithInactiveHardwareTest,
  sleep_for_blocking_read_write_sleeps_for_period_when_inactive_hardware_does_not_block)
{
  expect_periodic_sleep_on_short_cycle(cm_);
}

// read() is called while INACTIVE, so hardware blocking in read() still paces the loop
TEST_F(
  SleepingPoliciesWithInactiveHardwareTest,
  sleep_for_blocking_read_write_does_not_sleep_when_inactive_hardware_blocks)
{
  const controller_manager::ControlLoopTimingConfig config{
    .expect_blocking_read_write = true, .minimum_cycle_time = kMinimumCycleTimeS};
  controller_manager::ControlLoopState state;
  state.period = std::chrono::nanoseconds(1'000'000'000 / kUpdateRateHz);
  state.previous_time = rclcpp::Time(1, 0);
  state.cycle_end_time = state.previous_time + rclcpp::Duration::from_seconds(kMinimumCycleTimeS);

  const auto elapsed =
    measure_execution([&]() { sleep_for_blocking_read_write(cm_, config, state); });

  EXPECT_LT(elapsed, kTimingTolerance);
}

TEST_F(SleepingPoliciesTest, sleep_for_blocking_read_write_sleeps_when_cycle_is_too_short)
{
  const controller_manager::ControlLoopTimingConfig config{
    .expect_blocking_read_write = true, .minimum_cycle_time = kMinimumCycleTimeS};
  controller_manager::ControlLoopState state;
  state.previous_time = rclcpp::Time(1, 0);
  state.cycle_end_time =
    state.previous_time + rclcpp::Duration::from_seconds(kMinimumCycleTimeS / 2);

  const auto elapsed =
    measure_execution([&]() { sleep_for_blocking_read_write(cm_, config, state); });

  EXPECT_GE(
    elapsed, std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::duration<double>(kMinimumCycleTimeS)) -
               kTimingTolerance);
}

TEST_F(SleepingPoliciesTest, sleep_for_periodic_cycle_sleeps_until_next_iteration)
{
  controller_manager::ControlLoopTimingConfig config{.manage_overruns = true};
  controller_manager::ControlLoopState state;
  state.period = std::chrono::nanoseconds(1'000'000'000 / kUpdateRateHz);
  state.next_iteration_time = std::chrono::steady_clock::now();
  auto expected_next_iteration_time = state.next_iteration_time + state.period;

  const auto elapsed = measure_execution([&]() { sleep_for_periodic_cycle(cm_, config, state); });

  expect_sleep_for_period(elapsed, state.period);
  EXPECT_GE(state.next_iteration_time, expected_next_iteration_time - kTimingTolerance);
  EXPECT_LE(state.next_iteration_time, expected_next_iteration_time + kTimingTolerance);
}

TEST_F(SleepingPoliciesTest, sleep_for_periodic_cycle_recovers_from_overrun)
{
  controller_manager::ControlLoopTimingConfig config{.manage_overruns = true};
  controller_manager::ControlLoopState state;
  state.period = std::chrono::nanoseconds(1'000'000'000 / kUpdateRateHz);
  // "next iteration time" is more or less the expected time at which THIS control cycle should
  // have been started. Since we overran, this is in the past
  state.next_iteration_time = std::chrono::steady_clock::now() - 200ms;

  const auto elapsed = measure_execution([&]() { sleep_for_periodic_cycle(cm_, config, state); });

  EXPECT_LT(elapsed, 100ms);
  EXPECT_GE(state.next_iteration_time, std::chrono::steady_clock::now() - kTimingTolerance);
}

TEST_F(
  SleepingPoliciesTest, sleep_for_periodic_cycle_does_not_recover_when_overrun_management_disabled)
{
  controller_manager::ControlLoopTimingConfig config{.manage_overruns = false};
  controller_manager::ControlLoopState state;
  state.period = std::chrono::nanoseconds(1'000'000'000 / kUpdateRateHz);
  // "next iteration time" is more or less the expected time at which THIS control cycle should
  // have been started. Since we overran, this is in the past
  state.next_iteration_time = std::chrono::steady_clock::now() - 200ms;

  auto expected_next_iteration_time = state.next_iteration_time + state.period;

  const auto elapsed = measure_execution([&]() { sleep_for_periodic_cycle(cm_, config, state); });

  EXPECT_LT(elapsed, kTimingTolerance);  // Since the next iteration time is in the past, we should
                                         // not sleep at all

  EXPECT_LE(state.next_iteration_time, expected_next_iteration_time + kTimingTolerance);
  EXPECT_GE(state.next_iteration_time, expected_next_iteration_time - kTimingTolerance);
}

TEST_F(SleepingPoliciesTest, sleep_for_sim_time_returns_true_and_sleeps_for_period)
{
  controller_manager::ControlLoopState state;
  state.period = std::chrono::milliseconds(20);
  state.previous_time = cm_->get_clock()->now();

  bool sleep_result = false;
  const auto elapsed = measure_execution([&]() { sleep_result = sleep_for_sim_time(cm_, state); });

  EXPECT_TRUE(sleep_result);
  expect_sleep_for_period(elapsed, state.period);
}

TEST_F(SleepingPoliciesTest, sleep_for_sim_time_returns_false_when_clock_types_mismatch)
{
  controller_manager::ControlLoopState state;
  state.period = std::chrono::milliseconds(20);
  state.previous_time = cm_->get_trigger_clock()->now();

  EXPECT_FALSE(sleep_for_sim_time(cm_, state));
}

TEST_F(SleepingPoliciesTest, nominal_timestamp_rounds_to_nearest_cycle)
{
  const rclcpp::Time anchor(100, 0, RCL_ROS_TIME);
  const auto nominal_period = std::chrono::milliseconds(4);

  // 4.1 ms after the anchor is one cycle, not two.
  auto nominal = controller_manager::advance_nominal_timestamp(
    anchor, rclcpp::Duration(0, 4'100'000), nominal_period);
  EXPECT_EQ(nominal.time, anchor + rclcpp::Duration(0, 4'000'000));
  EXPECT_EQ(nominal.period, rclcpp::Duration(0, 4'000'000));

  // 6 ms after the anchor (e.g. a delayed message) rounds to two cycles.
  nominal = controller_manager::advance_nominal_timestamp(
    anchor, rclcpp::Duration(0, 6'000'000), nominal_period);
  EXPECT_EQ(nominal.time, anchor + rclcpp::Duration(0, 8'000'000));
  EXPECT_EQ(nominal.period, rclcpp::Duration(0, 8'000'000));

  // More than two periods without a cycle advances by three periods.
  nominal = controller_manager::advance_nominal_timestamp(
    anchor, rclcpp::Duration(0, 12'100'000), nominal_period);
  EXPECT_EQ(nominal.time, anchor + rclcpp::Duration(0, 12'000'000));
  EXPECT_EQ(nominal.period, rclcpp::Duration(0, 12'000'000));

  // Time before the first nominal cycle still advances exactly one cycle.
  nominal = controller_manager::advance_nominal_timestamp(
    anchor, rclcpp::Duration(0, 400'000), nominal_period);
  EXPECT_EQ(nominal.time, anchor + rclcpp::Duration(0, 4'000'000));
  EXPECT_EQ(nominal.period, rclcpp::Duration(0, 4'000'000));
}
