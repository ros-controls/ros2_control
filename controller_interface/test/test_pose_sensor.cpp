// Copyright (c) 2024, FZI Forschungszentrum Informatik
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
#include "test_pose_sensor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <tuple>
#include <vector>

void PoseSensorTest::SetUp()
{
  full_interface_names_.reserve(size_);
  for (const auto & interface_name : interface_names_)
  {
    full_interface_names_.emplace_back(sensor_name_ + '/' + interface_name);
  }
}

void PoseSensorTest::TearDown() { pose_sensor_.reset(nullptr); }

TEST_F(PoseSensorTest, validate_all)
{
  // Create sensor
  pose_sensor_ = std::make_unique<TestablePoseSensor>(sensor_name_);
  EXPECT_EQ(pose_sensor_->name_, sensor_name_);

  // Validate reserved space for interface_names_ and state_interfaces_
  // As state_interfaces_ are not defined yet, use capacity()
  ASSERT_EQ(pose_sensor_->interface_names_.size(), size_);
  ASSERT_EQ(pose_sensor_->state_interfaces_.capacity(), size_);

  // Validate default interface_names_
  EXPECT_TRUE(
    std::equal(
      pose_sensor_->interface_names_.cbegin(), pose_sensor_->interface_names_.cend(),
      full_interface_names_.cbegin(), full_interface_names_.cend()));

  // Get interface names
  std::vector<std::string> interface_names = pose_sensor_->get_state_interface_names();

  // Assign values to position
  auto position_x =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, interface_names_[0]);
  std::ignore = position_x->set_value(position_values_[0]);
  auto position_y =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, interface_names_[1]);
  std::ignore = position_y->set_value(position_values_[1]);
  auto position_z =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, interface_names_[2]);
  std::ignore = position_z->set_value(position_values_[2]);

  // Assign values to orientation
  auto orientation_x =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, interface_names_[3]);
  std::ignore = orientation_x->set_value(orientation_values_[0]);
  auto orientation_y =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, interface_names_[4]);
  std::ignore = orientation_y->set_value(orientation_values_[1]);
  auto orientation_z =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, interface_names_[5]);
  std::ignore = orientation_z->set_value(orientation_values_[2]);
  auto orientation_w =
    std::make_shared<hardware_interface::StateInterface>(sensor_name_, interface_names_[6]);
  std::ignore = orientation_w->set_value(orientation_values_[3]);

  // Create state interface vector in jumbled order
  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.reserve(7);

  temp_state_interfaces.emplace_back(position_z);
  temp_state_interfaces.emplace_back(orientation_y);
  temp_state_interfaces.emplace_back(orientation_x);
  temp_state_interfaces.emplace_back(position_x);
  temp_state_interfaces.emplace_back(orientation_w);
  temp_state_interfaces.emplace_back(position_y);
  temp_state_interfaces.emplace_back(orientation_z);

  // Assign interfaces
  pose_sensor_->assign_loaned_state_interfaces(temp_state_interfaces);
  EXPECT_EQ(pose_sensor_->state_interfaces_.size(), size_);

  // Validate correct position and orientation
  EXPECT_EQ(pose_sensor_->get_position(), position_values_);
  EXPECT_EQ(pose_sensor_->get_orientation(), orientation_values_);

  // Validate generated message
  geometry_msgs::msg::Pose temp_message;
  ASSERT_TRUE(pose_sensor_->get_values_as_message(temp_message));
  EXPECT_EQ(temp_message.position.x, position_values_[0]);
  EXPECT_EQ(temp_message.position.y, position_values_[1]);
  EXPECT_EQ(temp_message.position.z, position_values_[2]);
  EXPECT_EQ(temp_message.orientation.x, orientation_values_[0]);
  EXPECT_EQ(temp_message.orientation.y, orientation_values_[1]);
  EXPECT_EQ(temp_message.orientation.z, orientation_values_[2]);
  EXPECT_EQ(temp_message.orientation.w, orientation_values_[3]);

  // Release state interfaces
  pose_sensor_->release_interfaces();
  ASSERT_EQ(pose_sensor_->state_interfaces_.size(), 0);
}

TEST_F(PoseSensorTest, unavailable_field_starts_as_nan_and_keeps_its_last_value)
{
  semantic_components::PoseSensor sensor(sensor_name_);
  std::vector<hardware_interface::StateInterface::SharedPtr> states;
  std::vector<hardware_interface::LoanedStateInterface> interfaces;
  for (const auto & name : interface_names_)
  {
    auto state = std::make_shared<hardware_interface::StateInterface>(sensor_name_, name);
    ASSERT_TRUE(state->set_value(2.0));
    interfaces.emplace_back(state);
    states.push_back(state);
  }
  ASSERT_TRUE(sensor.assign_loaned_state_interfaces(interfaces));

  geometry_msgs::msg::Pose message;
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
  EXPECT_TRUE(std::isnan(message.orientation.x));
  EXPECT_DOUBLE_EQ(message.orientation.y, 2.0);

  ASSERT_TRUE(sensor.get_values_as_message(message));
  EXPECT_DOUBLE_EQ(message.orientation.x, 2.0);

  ASSERT_TRUE(states[3]->set_value(3.0));
  ASSERT_TRUE(read_with_unavailable_field());
  EXPECT_DOUBLE_EQ(message.orientation.x, 2.0);
  ASSERT_TRUE(sensor.get_values_as_message(message));
  EXPECT_DOUBLE_EQ(message.orientation.x, 3.0);
}

TEST(PoseSensorWithoutInterfacesTest, reports_nan_and_false)
{
  semantic_components::PoseSensor sensor("pose_sensor");
  geometry_msgs::msg::Pose message;
  EXPECT_FALSE(sensor.get_values_as_message(message));
  EXPECT_TRUE(std::isnan(message.orientation.w));
  EXPECT_TRUE(std::isnan(sensor.get_position()[0]));
}
