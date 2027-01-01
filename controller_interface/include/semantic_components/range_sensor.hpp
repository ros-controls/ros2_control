// Copyright 2023 flochre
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

#ifndef SEMANTIC_COMPONENTS__RANGE_SENSOR_HPP_
#define SEMANTIC_COMPONENTS__RANGE_SENSOR_HPP_

#include <limits>
#include <string>

#include "semantic_components/semantic_component_interface.hpp"
#include "sensor_msgs/msg/range.hpp"

namespace semantic_components
{
class RangeSensor : public SemanticComponentInterface<sensor_msgs::msg::Range>
{
public:
  explicit RangeSensor(const std::string & name)
  : SemanticComponentInterface(name, {name + "/" + "range"})
  {
  }
  /**
   * @brief Return Range reported by a sensor
   *
   * @return value of the range in meters, NaN if the interface is not assigned or cannot be read
   */
  float get_range() const
  {
    if (state_interfaces_.empty())
    {
      return std::numeric_limits<float>::quiet_NaN();
    }
    const auto data = state_interfaces_[0].get().get_optional();
    if (data.has_value())
    {
      return static_cast<float>(data.value());
    }
    return std::numeric_limits<float>::quiet_NaN();
  }

  /**
   * @brief Return Range message with range in meters
   *
   * Constructs and return a Range message from the current values.
   * @param[out] message Range message from values
   * @return true if the state interface is assigned, false otherwise
   */
  bool get_values_as_message(sensor_msgs::msg::Range & message) const
  {
    message.range = get_range();
    return !state_interfaces_.empty();
  }
};

}  // namespace semantic_components

#endif  // SEMANTIC_COMPONENTS__RANGE_SENSOR_HPP_
