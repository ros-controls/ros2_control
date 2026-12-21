// Copyright 2021 PAL Robotics SL.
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

/*
 * Authors: Subhas Das, Denis Stogl, Victor Lopez
 */

#include "test_imu_sensor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>
#include <vector>

void IMUSensorTest::TearDown() { imu_sensor_.reset(nullptr); }

TEST_F(IMUSensorTest, validate_all)
{
  // create the IMU sensor
  imu_sensor_ = std::make_unique<TestableIMUSensor>(sensor_name_);

  // validate the component name
  ASSERT_EQ(imu_sensor_->name_, sensor_name_);

  // validate the space reserved for interface_names_ and state_interfaces_
  // Note : Using capacity() for state_interfaces_ as no such interfaces are defined yet
  ASSERT_EQ(imu_sensor_->interface_names_.size(), size_);
  ASSERT_EQ(imu_sensor_->state_interfaces_.capacity(), size_);

  // validate the default interface_names_
  ASSERT_TRUE(
    std::equal(
      imu_sensor_->interface_names_.begin(), imu_sensor_->interface_names_.end(),
      full_interface_names_.begin(), full_interface_names_.end()));

  // get the interface names
  std::vector<std::string> interface_names = imu_sensor_->get_state_interface_names();

  // assign values to orientation
  auto orientation_x =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[0]);
  std::ignore = orientation_x->set_value(orientation_values_[0]);
  auto orientation_y =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[1]);
  std::ignore = orientation_y->set_value(orientation_values_[1]);
  auto orientation_z =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[2]);
  std::ignore = orientation_z->set_value(orientation_values_[2]);
  auto orientation_w =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[3]);
  std::ignore = orientation_w->set_value(orientation_values_[3]);

  // assign values to angular velocity
  auto angular_velocity_x =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[4]);
  std::ignore = angular_velocity_x->set_value(angular_velocity_values_[0]);
  auto angular_velocity_y =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[5]);
  std::ignore = angular_velocity_y->set_value(angular_velocity_values_[1]);
  auto angular_velocity_z =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[6]);
  std::ignore = angular_velocity_z->set_value(angular_velocity_values_[2]);

  // assign values to linear acceleration
  auto linear_acceleration_x =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[7]);
  std::ignore = linear_acceleration_x->set_value(linear_acceleration_values_[0]);
  auto linear_acceleration_y =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[8]);
  std::ignore = linear_acceleration_y->set_value(linear_acceleration_values_[1]);
  auto linear_acceleration_z =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, imu_interface_names_[9]);
  std::ignore = linear_acceleration_z->set_value(linear_acceleration_values_[2]);

  // create local state interface vector
  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.reserve(10);

  // insert the interfaces in jumbled sequence
  temp_state_interfaces.emplace_back(angular_velocity_y);
  temp_state_interfaces.emplace_back(orientation_y);
  temp_state_interfaces.emplace_back(linear_acceleration_y);
  temp_state_interfaces.emplace_back(orientation_x);
  temp_state_interfaces.emplace_back(linear_acceleration_z);
  temp_state_interfaces.emplace_back(angular_velocity_z);
  temp_state_interfaces.emplace_back(orientation_z);
  temp_state_interfaces.emplace_back(orientation_w);
  temp_state_interfaces.emplace_back(angular_velocity_x);
  temp_state_interfaces.emplace_back(linear_acceleration_x);

  // now call the function to make them in order like interface_names
  imu_sensor_->assign_loaned_state_interfaces(temp_state_interfaces);

  // validate the count of state_interfaces_
  ASSERT_EQ(imu_sensor_->state_interfaces_.size(), size_);

  // validate the orientation values
  std::array<double, 4> temp_orientation_values = imu_sensor_->get_orientation();
  ASSERT_EQ(temp_orientation_values, orientation_values_);

  // validate the angular_velocity values
  std::array<double, 3> temp_angular_velocity_values = imu_sensor_->get_angular_velocity();
  ASSERT_EQ(temp_angular_velocity_values, angular_velocity_values_);

  // validate the linear_acceleration values
  std::array<double, 3> temp_linear_acceleration_values = imu_sensor_->get_linear_acceleration();
  ASSERT_EQ(temp_linear_acceleration_values, linear_acceleration_values_);

  // validate get_values_as_message
  sensor_msgs::msg::Imu temp_message;
  ASSERT_TRUE(imu_sensor_->get_values_as_message(temp_message));
  ASSERT_EQ(temp_message.orientation.x, orientation_values_[0]);
  ASSERT_EQ(temp_message.orientation.y, orientation_values_[1]);
  ASSERT_EQ(temp_message.orientation.z, orientation_values_[2]);
  ASSERT_EQ(temp_message.orientation.w, orientation_values_[3]);
  ASSERT_EQ(temp_message.angular_velocity.x, angular_velocity_values_[0]);
  ASSERT_EQ(temp_message.angular_velocity.y, angular_velocity_values_[1]);
  ASSERT_EQ(temp_message.angular_velocity.z, angular_velocity_values_[2]);
  ASSERT_EQ(temp_message.linear_acceleration.x, linear_acceleration_values_[0]);
  ASSERT_EQ(temp_message.linear_acceleration.y, linear_acceleration_values_[1]);
  ASSERT_EQ(temp_message.linear_acceleration.z, linear_acceleration_values_[2]);

  // release the state_interfaces_
  imu_sensor_->release_interfaces();

  // validate the count of state_interfaces_
  ASSERT_EQ(imu_sensor_->state_interfaces_.size(), 0u);
}

TEST_F(IMUSensorTest, unavailable_field_starts_as_nan_and_keeps_its_last_value)
{
  semantic_components::IMUSensor sensor(sensor_name_);
  std::vector<hardware_interface::StateInterface::SharedPtr> states;
  std::vector<hardware_interface::LoanedStateInterface> interfaces;
  for (const auto & name : imu_interface_names_)
  {
    auto state = std::make_shared<hardware_interface::StateInterface>(sensor_name_, name);
    ASSERT_TRUE(state->set_value(2.0));
    interfaces.emplace_back(state);
    states.push_back(state);
  }
  ASSERT_TRUE(sensor.assign_loaned_state_interfaces(interfaces));

  sensor_msgs::msg::Imu message;
  auto read_with_unavailable_field = [&]()
  {
    // Release the lock before joining the reader if it unexpectedly blocks.
    std::future<bool> result;
    std::scoped_lock lock(states[3]->get_mutex());
    result =
      std::async(std::launch::async, [&]() { return sensor.get_values_as_message(message); });
    return result.wait_for(std::chrono::seconds(5)) == std::future_status::ready && result.get();
  };
  ASSERT_TRUE(read_with_unavailable_field());
  EXPECT_TRUE(std::isnan(message.orientation.w));
  EXPECT_DOUBLE_EQ(message.orientation.x, 2.0);

  ASSERT_TRUE(sensor.get_values_as_message(message));
  EXPECT_DOUBLE_EQ(message.orientation.w, 2.0);

  ASSERT_TRUE(states[3]->set_value(3.0));
  ASSERT_TRUE(read_with_unavailable_field());
  EXPECT_DOUBLE_EQ(message.orientation.w, 2.0);
  ASSERT_TRUE(sensor.get_values_as_message(message));
  EXPECT_DOUBLE_EQ(message.orientation.w, 3.0);
}

TEST(IMUSensorWithoutInterfacesTest, reports_nan_and_false)
{
  semantic_components::IMUSensor sensor("imu_sensor");
  sensor_msgs::msg::Imu message;
  EXPECT_FALSE(sensor.get_values_as_message(message));
  EXPECT_TRUE(std::isnan(message.orientation.w));
  EXPECT_TRUE(std::isnan(sensor.get_angular_velocity()[0]));
}
