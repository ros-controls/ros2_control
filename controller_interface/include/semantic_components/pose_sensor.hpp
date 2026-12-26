// Copyright 2024 FZI Forschungszentrum Informatik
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
#ifndef SEMANTIC_COMPONENTS__POSE_SENSOR_HPP_
#define SEMANTIC_COMPONENTS__POSE_SENSOR_HPP_

#include <algorithm>
#include <array>
#include <limits>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "semantic_components/semantic_component_interface.hpp"

namespace semantic_components
{

class PoseSensor : public SemanticComponentInterface<geometry_msgs::msg::Pose>
{
public:
  /**
   * @brief Constructor for a standard pose sensor with interface names set based on sensor name.
   */
  explicit PoseSensor(const std::string & name)
  : SemanticComponentInterface(
      name, {{name + '/' + "position.x"},
             {name + '/' + "position.y"},
             {name + '/' + "position.z"},
             {name + '/' + "orientation.x"},
             {name + '/' + "orientation.y"},
             {name + '/' + "orientation.z"},
             {name + '/' + "orientation.w"}})
  {
    data_.fill(std::numeric_limits<double>::quiet_NaN());
  }
  /**
   * @brief Update and return position.
   *
   * Update and return current pose position from state interfaces.
   *
   * @return Array of position coordinates.
   */
  std::array<double, 3> get_position() const
  {
    update_data_from_interfaces();
    std::array<double, 3> position;
    std::copy(data_.begin(), data_.begin() + 3, position.begin());
    return position;
  }

  /**
   * @brief Update and return orientation
   *
   * Update and return current pose orientation from state interfaces.
   *
   * @return Array of orientation coordinates in xyzw convention.
   */
  std::array<double, 4> get_orientation() const
  {
    update_data_from_interfaces();
    std::array<double, 4> orientation;
    std::copy(data_.begin() + 3, data_.end(), orientation.begin());
    return orientation;
  }

  /**
   * @brief Fill pose message with current values.
   *
   * Fill a pose message with current position and orientation from the state interfaces.
   *
   * @param[out] message Pose message from values
   * @return true if the state interfaces are assigned, false otherwise
   */
  bool get_values_as_message(geometry_msgs::msg::Pose & message) const
  {
    const bool assigned = update_data_from_interfaces();

    message.position.x = data_[0];
    message.position.y = data_[1];
    message.position.z = data_[2];
    message.orientation.x = data_[3];
    message.orientation.y = data_[4];
    message.orientation.z = data_[5];
    message.orientation.w = data_[6];

    return assigned;
  }

private:
  /**
   * @brief Update the data array from the state interfaces.
   * @note This method is thread-safe and non-blocking.
   * @return false, leaving the data untouched, if the state interfaces are not assigned.
   * @note Each field keeps its last successful reading, or NaN until its first successful read.
   */
  bool update_data_from_interfaces() const
  {
    if (state_interfaces_.size() != data_.size())
    {
      return false;
    }
    for (auto i = 0u; i < data_.size(); ++i)
    {
      const auto data = state_interfaces_[i].get().get_optional();
      if (data.has_value())
      {
        data_[i] = data.value();
      }
    }
    return true;
  }

  /**
   * @brief Array to store the data of the pose sensor
   */
  mutable std::array<double, 7> data_{};
};

}  // namespace semantic_components

#endif  // SEMANTIC_COMPONENTS__POSE_SENSOR_HPP_
