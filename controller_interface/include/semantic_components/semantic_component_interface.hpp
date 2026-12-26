// Copyright (c) 2021, Stogl Robotics Consulting UG (haftungsbeschränkt)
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

#ifndef SEMANTIC_COMPONENTS__SEMANTIC_COMPONENT_INTERFACE_HPP_
#define SEMANTIC_COMPONENTS__SEMANTIC_COMPONENT_INTERFACE_HPP_

#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/loaned_state_interface.hpp"

namespace semantic_components
{
template <typename MessageReturnType>
class SemanticComponentInterface
{
public:
  SemanticComponentInterface(
    const std::string & name, const std::vector<std::string> & interface_names)
  : name_(name), interface_names_(interface_names)
  {
    state_interfaces_.reserve(interface_names.size());
  }

  explicit SemanticComponentInterface(const std::string & name, std::size_t size = 0) : name_(name)
  {
    interface_names_.reserve(size);
    state_interfaces_.reserve(size);
  }

  virtual ~SemanticComponentInterface() = default;

  /**
   * @brief Assign loaned state interfaces from the hardware.
   *
   * Assign loaned state interfaces on the controller start.
   *
   * @param[in] state_interfaces vector of interfaces provided by the controller.
   */
  bool assign_loaned_state_interfaces(
    std::vector<hardware_interface::LoanedStateInterface> & state_interfaces)
  {
    return controller_interface::get_ordered_interfaces(
      state_interfaces, interface_names_, "", state_interfaces_);
  }

  /**
   * @brief Release loaned interfaces from the hardware.
   */
  void release_interfaces() { state_interfaces_.clear(); }

  /**
   * @brief Definition of state interface names for the component.
   *
   * The function should be used in "state_interface_configuration()" of a controller to provide
   * standardized interface names for the semantic component.
   *
   * Default implementation defines state interfaces as "name/NR" where NR is a number
   * from 1 to the size given in the constructor.
   * @return list of strings with state interface names for the semantic component.
   */
  virtual std::vector<std::string> get_state_interface_names()
  {
    if (interface_names_.empty())
    {
      for (auto i = 0u; i < interface_names_.capacity(); ++i)
      {
        interface_names_.emplace_back(name_ + "/" + std::to_string(i + 1));
      }
    }
    return interface_names_;
  }

  /**
   * @brief Return all values.
   *
   * The vector's previous contents are replaced. Its capacity must equal the number of state
   * interfaces, so the call never allocates and the same vector can be reused every cycle.
   *
   * @param[out] values the values of the state interfaces, NaN for any that could not be read.
   * @return true if all values were read, false if the capacity does not match (values left
   * untouched) or if any interface could not be read.
   */
  bool get_values(std::vector<double> & values) const
  {
    if (values.capacity() != state_interfaces_.size())
    {
      return false;
    }
    values.clear();
    bool all_read = true;
    for (const auto & state_interface : state_interfaces_)
    {
      const auto data = state_interface.get().get_optional();
      all_read &= data.has_value();
      values.emplace_back(data.value_or(std::numeric_limits<double>::quiet_NaN()));
    }
    return all_read;
  }

  /**
   * @brief Return values as MessageReturnType
   *
   * @return false by default
   */
  bool get_values_as_message(MessageReturnType & /* message */) { return false; }

  // delete copy constructor, because
  // copy will change capacity of member variables
  SemanticComponentInterface(const SemanticComponentInterface &) = delete;

protected:
  std::string name_;
  std::vector<std::string> interface_names_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> state_interfaces_;
};

}  // namespace semantic_components

#endif  // SEMANTIC_COMPONENTS__SEMANTIC_COMPONENT_INTERFACE_HPP_
