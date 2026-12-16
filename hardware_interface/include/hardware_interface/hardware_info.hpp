// Copyright 2020 ros2_control Development Team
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

#ifndef HARDWARE_INTERFACE__HARDWARE_INFO_HPP_
#define HARDWARE_INTERFACE__HARDWARE_INFO_HPP_

#include <fmt/compile.h>

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include "joint_limits/joint_limits.hpp"

#ifdef TRUE
#undef TRUE
#endif

#ifdef FALSE
#undef FALSE
#endif

namespace hardware_interface
{
/**
 * This structure stores information about components defined for a specific hardware
 * in robot's URDF.
 */
struct InterfaceInfo
{
  /**
   * Name of the command interfaces that can be set, e.g. "position", "velocity", etc.
   * Used by joints and GPIOs.
   */
  std::string name;
  /// (Optional) Minimal allowed values of the interface.
  std::string min = "";
  /// (Optional) Maximal allowed values of the interface.
  std::string max = "";
  /// (Optional) Initial value of the interface.
  std::string initial_value = "";
  /// (Optional) The datatype of the interface, e.g. "bool", "int".
  std::string data_type = "double";
  /// (Optional) If the handle is an array, the size of the array.
  int size;
  /// (Optional) Key-value pairs of command/stateInterface parameters. This is
  /// useful for drivers that operate on protocols like modbus, where each
  /// interface needs own address(register), datatype, etc.
  std::unordered_map<std::string, std::string> parameters;
  /// (Optional) enable or disable the limits for the command interfaces
  bool enable_limits;
};

/// @brief This structure stores information about a joint that is mimicking another joint
struct MimicJoint
{
  std::size_t joint_index;
  std::size_t mimicked_joint_index;
  double multiplier = 1.0;
  double offset = 0.0;
};

/// @brief This enum is used to store the mimic attribute of a joint
enum class MimicAttribute
{
  NOT_SET,
  TRUE,
  FALSE
};

/**
 * This structure stores information about components defined for a specific hardware
 * in robot's URDF.
 */
struct ComponentInfo
{
  /// Name of the component.
  std::string name;
  /// Type of the component: sensor, joint, or GPIO.
  std::string type;

  ///  Hold the value of the mimic attribute if given, NOT_SET otherwise
  MimicAttribute is_mimic = MimicAttribute::NOT_SET;

  /// Whether limits are enabled for this component (set at joint level with <limits enable="..."/>)
  bool enable_limits = true;

  /**
   * Name of the command interfaces that can be set, e.g. "position", "velocity", etc.
   * Used by joints and GPIOs.
   */
  std::vector<InterfaceInfo> command_interfaces;
  /**
   * Name of the state interfaces that can be read, e.g. "position", "velocity", etc.
   * Used by joints, sensors and GPIOs.
   */
  std::vector<InterfaceInfo> state_interfaces;
  /// (Optional) Key-value pairs of component parameters, e.g. min/max values or serial number.
  std::unordered_map<std::string, std::string> parameters;
};

/// Contains semantic info about a given joint loaded from URDF for a transmission
struct JointInfo
{
  std::string name;
  std::vector<std::string> state_interfaces;
  std::vector<std::string> command_interfaces;
  std::string role;
  double mechanical_reduction = 1.0;
  double offset = 0.0;
  bool read_only = false;
};

/// Contains semantic info about a given actuator loaded from URDF for a transmission
struct ActuatorInfo
{
  std::string name;
  std::vector<std::string> state_interfaces;
  std::vector<std::string> command_interfaces;
  std::string role;
  double mechanical_reduction = 1.0;
  double offset = 0.0;
  bool read_only = false;
};

/// Contains semantic info about a given transmission loaded from URDF
struct TransmissionInfo
{
  std::string name;
  std::string type;
  std::vector<JointInfo> joints;
  std::vector<ActuatorInfo> actuators;
  /// (Optional) Key-value pairs of custom parameters
  std::unordered_map<std::string, std::string> parameters;
};

/**
 * Hardware handles supported types
 */

using HANDLE_DATATYPE = std::variant<
  std::monostate, double, float, bool, uint8_t, int8_t, uint16_t, int16_t, uint32_t, int32_t,
  uint64_t, int64_t>;
class HandleDataType
{
public:
  enum Value : int8_t
  {
    UNKNOWN = -1,
    DOUBLE,
    FLOAT32,
    BOOL,
    UINT8,
    INT8,
    UINT16,
    INT16,
    UINT32,
    INT32,
    UINT64,
    INT64,
  };

  HandleDataType() = default;
  constexpr HandleDataType(Value value) : value_(value) {}  // NOLINT(runtime/explicit)
  explicit HandleDataType(const std::string & data_type)
  {
    if (data_type == "double")
    {
      value_ = DOUBLE;
    }
    else if (data_type == "bool")
    {
      value_ = BOOL;
    }
    else if (data_type == "float32")
    {
      value_ = FLOAT32;
    }
    else if (data_type == "uint8")
    {
      value_ = UINT8;
    }
    else if (data_type == "int8")
    {
      value_ = INT8;
    }
    else if (data_type == "uint16")
    {
      value_ = UINT16;
    }
    else if (data_type == "int16")
    {
      value_ = INT16;
    }
    else if (data_type == "uint32")
    {
      value_ = UINT32;
    }
    else if (data_type == "int32")
    {
      value_ = INT32;
    }
    else if (data_type == "uint64")
    {
      value_ = UINT64;
    }
    else if (data_type == "int64")
    {
      value_ = INT64;
    }
    else
    {
      value_ = UNKNOWN;
    }
  }

  operator Value() const { return value_; }

  explicit operator bool() const = delete;

  constexpr bool operator==(HandleDataType other) const { return value_ == other.value_; }
  constexpr bool operator!=(HandleDataType other) const { return value_ != other.value_; }

  constexpr bool operator==(Value other) const { return value_ == other; }
  constexpr bool operator!=(Value other) const { return value_ != other; }

  std::string to_string() const
  {
    switch (value_)
    {
      case DOUBLE:
        return "double";
      case BOOL:
        return "bool";
      case FLOAT32:
        return "float32";
      case UINT8:
        return "uint8";
      case INT8:
        return "int8";
      case UINT16:
        return "uint16";
      case INT16:
        return "int16";
      case UINT32:
        return "uint32";
      case INT32:
        return "int32";
      case UINT64:
        return "uint64";
      case INT64:
        return "int64";
      default:
        return "unknown";
    }
  }

  /**
   * @brief Check if the HandleDataType can be casted to double.
   * @return True if the HandleDataType can be casted to double, false otherwise.
   * @note UINT64 and INT64 are not castable, as a double cannot represent all their values.
   * @note Once we add support for more data types, this function should be updated
   */
  bool is_castable_to_double() const
  {
    switch (value_)
    {
      case DOUBLE:   // fallthrough
      case FLOAT32:  // fallthrough
      case BOOL:     // fallthrough
      case UINT8:    // fallthrough
      case INT8:     // fallthrough
      case UINT16:   // fallthrough
      case INT16:    // fallthrough
      case UINT32:   // fallthrough
      case INT32:
        return true;
      default:
        return false;  // unknown type cannot be converted
    }
  }

  /**
   * @brief Cast the given value to double.
   * @param value The value to be casted.
   * @return The casted value.
   * @throw std::runtime_error if the HandleDataType cannot be casted to double.
   * @note Once we add support for more data types, this function should be updated
   */
  double cast_to_double(const HANDLE_DATATYPE & value) const
  {
    switch (value_)
    {
      case DOUBLE:
        return std::get<double>(value);
      case FLOAT32:
        return static_cast<double>(std::get<float>(value));
      case BOOL:
        return static_cast<double>(std::get<bool>(value));
      case UINT8:
        return static_cast<double>(std::get<uint8_t>(value));
      case INT8:
        return static_cast<double>(std::get<int8_t>(value));
      case UINT16:
        return static_cast<double>(std::get<uint16_t>(value));
      case INT16:
        return static_cast<double>(std::get<int16_t>(value));
      case UINT32:
        return static_cast<double>(std::get<uint32_t>(value));
      case INT32:
        return static_cast<double>(std::get<int32_t>(value));
      // UINT64 and INT64 are not castable, see is_castable_to_double().
      default:
        throw std::runtime_error(
          fmt::format(FMT_COMPILE("Data type : '{}' cannot be casted to double."), to_string()));
    }
  }

  /**
   * @brief Cast the given value from double to this data type, the inverse of cast_to_double().
   * @param value The value to be casted.
   * @return The casted value, holding the type of this HandleDataType. Pass it to
   * Handle::set_value() to write a double into an interface of any castable type.
   * @throw std::range_error if this is an integer type and value is NaN or out of its range.
   * @throw std::runtime_error if the HandleDataType cannot be casted from double.
   * @note Once we add support for more data types, this function should be updated
   */
  HANDLE_DATATYPE cast_from_double(double value) const
  {
    switch (value_)
    {
      case DOUBLE:
        return value;
      case FLOAT32:
        return static_cast<float>(value);
      case BOOL:
        return value != 0.0;
      case UINT8:
        return cast_integer_from_double<uint8_t>(value);
      case INT8:
        return cast_integer_from_double<int8_t>(value);
      case UINT16:
        return cast_integer_from_double<uint16_t>(value);
      case INT16:
        return cast_integer_from_double<int16_t>(value);
      case UINT32:
        return cast_integer_from_double<uint32_t>(value);
      case INT32:
        return cast_integer_from_double<int32_t>(value);
      // UINT64 and INT64 are not castable, see is_castable_to_double().
      default:
        throw std::runtime_error(
          fmt::format(FMT_COMPILE("Data type : '{}' cannot be casted from double."), to_string()));
    }
  }

  HandleDataType from_string(const std::string & data_type) { return HandleDataType(data_type); }

private:
  template <typename T>
  T cast_integer_from_double(double value) const
  {
    // casting NaN or an out-of-range double to an integer is undefined behavior
    if (!(value >= static_cast<double>(std::numeric_limits<T>::lowest()) &&
          value <= static_cast<double>(std::numeric_limits<T>::max())))
    {
      throw std::range_error(
        fmt::format(
          FMT_COMPILE("Value {} is out of range of data type '{}'."), value, to_string()));
    }
    return static_cast<T>(value);
  }

  Value value_ = UNKNOWN;
};

/**
 * This structure stores information about an interface for a specific hardware which should be
 * instantiated internally.
 */
struct InterfaceDescription
{
  InterfaceDescription(const std::string & prefix_name_in, const InterfaceInfo & interface_info_in)
  : prefix_name(prefix_name_in),
    interface_info(interface_info_in),
    interface_name(prefix_name + "/" + interface_info.name)
  {
  }

  /**
   * Name of the interface defined by the user.
   */
  std::string prefix_name;

  /**
   * Information about the Interface type (position, velocity,...) as well as limits and so on.
   */
  InterfaceInfo interface_info;

  /**
   * Name of the interface
   */
  std::string interface_name;

  const std::string & get_prefix_name() const { return prefix_name; }

  const std::string & get_interface_name() const { return interface_info.name; }

  const std::string & get_name() const { return interface_name; }

  const std::string & get_data_type_string() const { return interface_info.data_type; }

  HandleDataType get_data_type() const { return HandleDataType(interface_info.data_type); }
};

struct HardwareAsyncParams
{
  /// Thread priority for the async worker thread
  int thread_priority = 50;
  /// Scheduling policy for the async worker thread
  std::string scheduling_policy = "synchronized";
  /// CPU affinity cores for the async worker thread
  std::vector<int> cpu_affinity_cores = {};
  /// Whether to print warnings when the async thread doesn't meet its deadline
  bool print_warnings = true;
};

/// This structure stores information about hardware defined in a robot's URDF.
struct HardwareInfo
{
  /// Name of the hardware.
  std::string name;
  /// Type of the hardware: actuator, sensor or system.
  std::string type;
  ///  Hardware group to which the hardware belongs.
  std::string group;
  /// Component's read and write rates in Hz.
  unsigned int rw_rate;
  /// Component is async
  bool is_async;
  /// Async Parameters
  HardwareAsyncParams async_params;
  /// Name of the pluginlib plugin of the hardware that will be loaded.
  std::string hardware_plugin_name;
  /// (Optional) Key-value pairs for hardware parameters.
  std::unordered_map<std::string, std::string> hardware_parameters;
  /**
   * Vector of joints provided by the hardware.
   * Required for Actuator and System Hardware.
   */
  std::vector<ComponentInfo> joints;
  /**
   * Vector of mimic joints.
   */
  std::vector<MimicJoint> mimic_joints;
  /**
   * Vector of sensors provided by the hardware.
   * Required for Sensor and optional for System Hardware.
   */
  std::vector<ComponentInfo> sensors;
  /**
   * Vector of GPIOs provided by the hardware.
   * Optional for any hardware components.
   */
  std::vector<ComponentInfo> gpios;
  /**
   * Vector of transmissions to calculate ratio between joints and physical actuators.
   * Optional for Actuator and System Hardware.
   */
  std::vector<TransmissionInfo> transmissions;
  /**
   * The XML contents prior to parsing
   */
  std::string original_xml;
  /**
   * The URDF parsed limits of the hardware components joint command interfaces
   */
  std::unordered_map<std::string, joint_limits::JointLimits> limits;

  /**
   * Map of software joint limits used for clamping the command where the key is the joint name.
   * Optional If not specified or less restrictive than the JointLimits uses the previous
   * JointLimits.
   */
  std::unordered_map<std::string, joint_limits::SoftJointLimits> soft_limits;
};

}  // namespace hardware_interface
#endif  // HARDWARE_INTERFACE__HARDWARE_INFO_HPP_
