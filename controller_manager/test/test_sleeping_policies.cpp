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

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "controller_manager/sleeping_policies.hpp"
#include "controller_manager_test_common.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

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

class SleepingPoliciesSimTimeTest : public SleepingPoliciesTest
{
public:
  SleepingPoliciesSimTimeTest() : SleepingPoliciesTest({rclcpp::Parameter("use_sim_time", true)}) {}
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

TEST_F(SleepingPoliciesSimTimeTest, sleep_for_sim_time_recovers_on_backward_clock_jump)
{
  auto clock_node = std::make_shared<rclcpp::Node>("test_clock_pub");
  auto clock_pub =
    clock_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());

  auto publish_clock = [&](int64_t sec, uint32_t nanosec = 0)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock.sec = static_cast<int32_t>(sec);
    msg.clock.nanosec = nanosec;
    clock_pub->publish(msg);
  };

  ASSERT_TRUE(cm_->get_clock()->get_clock_type() == RCL_ROS_TIME);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (cm_->get_clock()->now().seconds() < 5.0 && std::chrono::steady_clock::now() < deadline)
  {
    publish_clock(5);
    std::this_thread::sleep_for(10ms);
  }

  ASSERT_DOUBLE_EQ(cm_->get_clock()->now().seconds(), 5.0);

  controller_manager::ControlLoopState state;
  state.period = std::chrono::milliseconds(500);
  state.previous_time = cm_->get_clock()->now();

  std::atomic<bool> finished{false};
  bool sleep_result = false;
  std::thread sleep_thread(
    [&]()
    {
      sleep_result = sleep_for_sim_time(cm_, state);
      finished.store(true);
    });

  std::this_thread::sleep_for(50ms);
  const auto reset_deadline = std::chrono::steady_clock::now() + 500ms;
  while (cm_->get_clock()->now().seconds() > 1.0 &&
         std::chrono::steady_clock::now() < reset_deadline)
  {
    publish_clock(1);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_FALSE(finished.load());

  const auto wake_deadline_1 = std::chrono::steady_clock::now() + 500ms;
  while (!finished.load() && std::chrono::steady_clock::now() < wake_deadline_1)
  {
    publish_clock(1, 500000000);
    std::this_thread::sleep_for(5ms);
  }

  const auto wake_deadline_2 = std::chrono::steady_clock::now() + 1s;
  while (!finished.load() && std::chrono::steady_clock::now() < wake_deadline_2)
  {
    publish_clock(2);
    std::this_thread::sleep_for(5ms);
  }

  const bool woke_before_cleanup = finished.load();
  if (!woke_before_cleanup)
  {
    const auto cleanup_mid = std::chrono::steady_clock::now() + 200ms;
    while (!finished.load() && std::chrono::steady_clock::now() < cleanup_mid)
    {
      publish_clock(6);
      std::this_thread::sleep_for(5ms);
    }
    const auto cleanup_end = std::chrono::steady_clock::now() + 1s;
    while (!finished.load() && std::chrono::steady_clock::now() < cleanup_end)
    {
      publish_clock(7);
      std::this_thread::sleep_for(5ms);
    }
  }

  sleep_thread.join();

  EXPECT_TRUE(woke_before_cleanup);
  EXPECT_TRUE(sleep_result);
  EXPECT_GE(state.previous_time.seconds(), 1.0);
  EXPECT_LE(state.previous_time.seconds(), 1.5);
}

TEST_F(SleepingPoliciesSimTimeTest, sleep_for_sim_time_waits_for_clock_after_reset_to_zero)
{
  auto clock_node = std::make_shared<rclcpp::Node>("test_clock_zero_reset_pub");
  auto clock_pub =
    clock_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());

  auto publish_clock = [&](int64_t sec, uint32_t nanosec = 0)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock.sec = static_cast<int32_t>(sec);
    msg.clock.nanosec = nanosec;
    clock_pub->publish(msg);
  };

  ASSERT_TRUE(cm_->get_clock()->get_clock_type() == RCL_ROS_TIME);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (cm_->get_clock()->now().seconds() < 5.0 && std::chrono::steady_clock::now() < deadline)
  {
    publish_clock(5);
    std::this_thread::sleep_for(10ms);
  }

  ASSERT_DOUBLE_EQ(cm_->get_clock()->now().seconds(), 5.0);

  controller_manager::ControlLoopState state;
  state.period = std::chrono::milliseconds(500);
  state.previous_time = cm_->get_clock()->now();

  std::atomic<bool> finished{false};
  bool sleep_result = false;
  std::thread sleep_thread(
    [&]()
    {
      sleep_result = sleep_for_sim_time(cm_, state);
      finished.store(true);
    });

  std::this_thread::sleep_for(50ms);
  publish_clock(0);
  std::this_thread::sleep_for(50ms);
  const auto reset_deadline = std::chrono::steady_clock::now() + 500ms;
  while (cm_->get_clock()->now().nanoseconds() != 10000000 &&
         std::chrono::steady_clock::now() < reset_deadline)
  {
    publish_clock(0, 10000000);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_FALSE(finished.load());

  const auto wake_deadline_1 = std::chrono::steady_clock::now() + 500ms;
  while (!finished.load() && std::chrono::steady_clock::now() < wake_deadline_1)
  {
    publish_clock(0, 510000000);
    std::this_thread::sleep_for(5ms);
  }

  const auto wake_deadline_2 = std::chrono::steady_clock::now() + 1s;
  while (!finished.load() && std::chrono::steady_clock::now() < wake_deadline_2)
  {
    publish_clock(1, 10000000);
    std::this_thread::sleep_for(5ms);
  }

  const bool woke_before_cleanup = finished.load();
  if (!woke_before_cleanup)
  {
    const auto cleanup_mid = std::chrono::steady_clock::now() + 200ms;
    while (!finished.load() && std::chrono::steady_clock::now() < cleanup_mid)
    {
      publish_clock(6);
      std::this_thread::sleep_for(5ms);
    }
    const auto cleanup_end = std::chrono::steady_clock::now() + 1s;
    while (!finished.load() && std::chrono::steady_clock::now() < cleanup_end)
    {
      publish_clock(7);
      std::this_thread::sleep_for(5ms);
    }
  }

  sleep_thread.join();

  EXPECT_TRUE(woke_before_cleanup);
  EXPECT_TRUE(sleep_result);
  EXPECT_GT(state.previous_time.nanoseconds(), 0);
  EXPECT_GE(state.previous_time.seconds(), 0.01 - 1e-6);
  EXPECT_LE(state.previous_time.seconds(), 0.51 + 1e-6);
}
