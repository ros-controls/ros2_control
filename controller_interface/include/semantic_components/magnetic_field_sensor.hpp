// Copyright 2025 Aarav Gupta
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

#ifndef SEMANTIC_COMPONENTS__MAGNETIC_FIELD_SENSOR_HPP_
#define SEMANTIC_COMPONENTS__MAGNETIC_FIELD_SENSOR_HPP_

#include <array>
#include <limits>
#include <string>

#include "semantic_components/semantic_component_interface.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"

namespace semantic_components
{
class MagneticFieldSensor : public SemanticComponentInterface<sensor_msgs::msg::MagneticField>
{
public:
  explicit MagneticFieldSensor(const std::string & name)
  : SemanticComponentInterface(
      name, {name + "/" + "magnetic_field.x", name + "/" + "magnetic_field.y",
             name + "/" + "magnetic_field.z"})
  {
    data_.fill(std::numeric_limits<double>::quiet_NaN());
  }

  /**
   * @brief Returns values as sensor_msgs::msg::MagneticField
   *
   * @param[out] message MagneticField message from values
   * @return true if the state interfaces are assigned, false otherwise
   */
  bool get_values_as_message(sensor_msgs::msg::MagneticField & message) const
  {
    const bool assigned = update_data_from_interfaces();
    message.magnetic_field.x = data_[0];
    message.magnetic_field.y = data_[1];
    message.magnetic_field.z = data_[2];
    return assigned;
  }

private:
  /**
   * @brief Update the data array from the state interfaces.
   * @note This method is thread-safe and non-blocking.
   * @return false, leaving the data untouched, if the state interfaces are not assigned.
   * @note Each axis keeps its last successful reading, or NaN until its first successful read.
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
   * @brief Array to store the data of the magnetic field sensor
   */
  mutable std::array<double, 3> data_{};
};

}  // namespace semantic_components

#endif  // SEMANTIC_COMPONENTS__MAGNETIC_FIELD_SENSOR_HPP_
