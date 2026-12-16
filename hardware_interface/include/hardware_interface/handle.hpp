// Copyright 2020 PAL Robotics S.L.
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

#ifndef HARDWARE_INTERFACE__HANDLE_HPP_
#define HARDWARE_INTERFACE__HANDLE_HPP_

#include <fmt/compile.h>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <variant>

#ifndef _WIN32
#include <cxxabi.h>
#endif

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/introspection.hpp"
#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/macros.hpp"

#include "rclcpp/logging.hpp"

namespace
{
#ifndef _WIN32
template <typename T>
std::string get_type_name()
{
  int status = 0;
  std::unique_ptr<char[], void (*)(void *)> res{
    abi::__cxa_demangle(typeid(T).name(), nullptr, nullptr, &status), std::free};
  return (status == 0) ? res.get() : typeid(T).name();
}
#else
// not supported on Windows, use typeid directly
template <typename T>
std::string get_type_name()
{
  return typeid(T).name();
}
#endif
}  // namespace

namespace hardware_interface
{

/// A handle used to get and set a value on a given interface.
class Handle
{
public:
  explicit Handle(
    const std::string & prefix_name, const std::string & interface_name,
    const std::string & data_type = "double", const std::string & initial_value = "")
  : prefix_name_(prefix_name),
    interface_name_(interface_name),
    handle_name_(prefix_name_ + "/" + interface_name_),
    data_type_(data_type)
  {
    // we need to initialize according the type passed in interface description
    if (data_type_ == hardware_interface::HandleDataType::DOUBLE)
    {
      try
      {
        value_ = initial_value.empty() ? std::numeric_limits<double>::quiet_NaN()
                                       : hardware_interface::stod(initial_value);
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::FLOAT32)
    {
      try
      {
        value_ = initial_value.empty()
                   ? std::numeric_limits<float>::quiet_NaN()
                   : static_cast<float>(hardware_interface::stof(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::BOOL)
    {
      try
      {
        value_ = initial_value.empty() ? false : hardware_interface::parse_bool(initial_value);
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::UINT8)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<uint8_t>(std::numeric_limits<uint8_t>::max())
                   : static_cast<uint8_t>(hardware_interface::stoui8(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::INT8)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<int8_t>(std::numeric_limits<int8_t>::max())
                   : static_cast<int8_t>(hardware_interface::stoi8(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::UINT16)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<uint16_t>(std::numeric_limits<uint16_t>::max())
                   : static_cast<uint16_t>(hardware_interface::stoui16(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::INT16)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<int16_t>(std::numeric_limits<int16_t>::max())
                   : static_cast<int16_t>(hardware_interface::stoi16(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::UINT32)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<uint32_t>(std::numeric_limits<uint32_t>::max())
                   : static_cast<uint32_t>(hardware_interface::stoui32(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::INT32)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<int32_t>(std::numeric_limits<int32_t>::max())
                   : static_cast<int32_t>(hardware_interface::stoi32(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::UINT64)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<uint64_t>(std::numeric_limits<uint64_t>::max())
                   : static_cast<uint64_t>(hardware_interface::stoui64(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else if (data_type_ == hardware_interface::HandleDataType::INT64)
    {
      try
      {
        value_ = initial_value.empty()
                   ? static_cast<int64_t>(std::numeric_limits<int64_t>::max())
                   : static_cast<int64_t>(hardware_interface::stoi64(initial_value));
      }
      catch (const std::invalid_argument & err)
      {
        throw std::invalid_argument(
          fmt::format(
            FMT_COMPILE("Invalid initial value: '{}' parsed for interface: '{}' with type: '{}'"),
            initial_value, handle_name_, data_type_.to_string()));
      }
    }
    else
    {
      throw std::runtime_error(
        fmt::format(
          FMT_COMPILE("Invalid data type: '{}' for interface: {}. Check supported types."),
          data_type, handle_name_));
    }
  }

  explicit Handle(const InterfaceDescription & interface_description)
  : Handle(
      interface_description.get_prefix_name(), interface_description.get_interface_name(),
      interface_description.get_data_type_string(),
      interface_description.interface_info.initial_value)
  {
  }

  [[deprecated("Use InterfaceDescription for initializing the Interface")]]

  explicit Handle(const std::string & interface_name)
  : interface_name_(interface_name), handle_name_("/" + interface_name_)
  {
  }

  [[deprecated("Use InterfaceDescription for initializing the Interface")]]

  explicit Handle(const char * interface_name)
  : interface_name_(interface_name), handle_name_("/" + interface_name_)
  {
  }

  Handle(const Handle & other) noexcept { copy(other); }

  Handle & operator=(const Handle & other)
  {
    if (this != &other)
    {
      copy(other);
    }
    return *this;
  }

  Handle(Handle && other) noexcept { swap(*this, other); }

  Handle & operator=(Handle && other)
  {
    swap(*this, other);
    return *this;
  }

  virtual ~Handle() = default;

  const std::string & get_name() const { return handle_name_; }

  const std::string & get_interface_name() const { return interface_name_; }

  const std::string & get_prefix_name() const { return prefix_name_; }

  /**
   * @brief Get the value of the handle.
   * @tparam T The type of the value to be retrieved.
   * @return The value of the handle if it accessed successfully, std::nullopt otherwise.
   *
   * @note The method is thread-safe and non-blocking.
   * @note When different threads access the same handle at same instance, and if they are unable to
   * lock the handle to access the value, the handle returns std::nullopt. If the operation is
   * successful, the value is returned.
   */
  template <typename T = double>
  [[nodiscard]] std::optional<T> get_optional() const
  {
    std::shared_lock<std::shared_mutex> lock(handle_mutex_, std::try_to_lock);
    return get_optional<T>(lock);
  }
  /**
   * @brief Get the value of the handle converted to double, for any data type castable to double.
   * @return The value of the handle as double if it accessed successfully, std::nullopt otherwise.
   * @throws std::runtime_error if the data type is not castable to double, see
   * is_castable_to_double().
   *
   * @note Unlike get_optional<double>(), this accepts every castable data type, e.g. bool or uint8.
   * @note The method is thread-safe and non-blocking.
   */
  [[nodiscard]] std::optional<double> get_optional_as_double() const
  {
    std::shared_lock<std::shared_mutex> lock(handle_mutex_, std::try_to_lock);
    if (!lock.owns_lock())
    {
      return std::nullopt;
    }
    return data_type_.cast_to_double(value_);
  }

  /**
   * @brief Get the value of the handle.
   * @tparam T The type of the value to be retrieved.
   * @param lock The lock to access the value.
   * @return The value of the handle if it accessed successfully, std::nullopt otherwise.
   *
   * @note The method is thread-safe and non-blocking.
   * @note When different threads access the same handle at same instance, and if they are unable to
   * lock the handle to access the value, the handle returns std::nullopt. If the operation is
   * successful, the value is returned.
   */
  template <typename T = double>
  [[nodiscard]] std::optional<T> get_optional(std::shared_lock<std::shared_mutex> & lock) const
  {
    if (!lock.owns_lock())
    {
      return std::nullopt;
    }
    // BEGIN (Handle export change): for backward compatibility
    // TODO(saikishor) return value_ if old functionality is removed
    if constexpr (std::is_same_v<T, double>)
    {
      switch (data_type_)
      {
        case HandleDataType::DOUBLE:
          return std::get<double>(value_);
        case HandleDataType::BOOL:
          // TODO(christophfroehlich): replace with RCLCPP_WARN_ONCE once
          // https://github.com/ros2/rclcpp/issues/2587
          // is fixed
          if (!notified_)
          {
            RCLCPP_WARN(
              rclcpp::get_logger(get_name()), "%s",
              fmt::format(
                FMT_COMPILE(
                  "Casting bool to double for interface '{}'. Better use get_optional<bool>()."),
                get_name())
                .c_str());
            notified_ = true;
          }
          return static_cast<double>(std::get<bool>(value_));
        case HandleDataType::FLOAT32:  // fallthrough
        case HandleDataType::UINT8:    // fallthrough
        case HandleDataType::INT8:     // fallthrough
        case HandleDataType::UINT16:   // fallthrough
        case HandleDataType::INT16:    // fallthrough
        case HandleDataType::UINT32:   // fallthrough
        case HandleDataType::INT32:    // fallthrough
        case HandleDataType::UINT64:   // fallthrough
        case HandleDataType::INT64:    // fallthrough
          throw std::runtime_error(
            fmt::format(
              FMT_COMPILE(
                "Data type: '{}' will not be casted to double for interface: {}. Use "
                "get_optional<{}>() instead."),
              data_type_.to_string(), get_name(), data_type_.to_string()));
        default:
          throw std::runtime_error(
            fmt::format(
              FMT_COMPILE("Data type: '{}' cannot be casted to double for interface: {}"),
              data_type_.to_string(), get_name()));
      }
    }
    try
    {
      return std::get<T>(value_);
    }
    catch (const std::bad_variant_access & err)
    {
      throw std::runtime_error(
        fmt::format(
          FMT_COMPILE("Invalid data type: '{}' access for interface: {} expected: '{}'"),
          get_type_name<T>(), get_name(), data_type_.to_string()));
    }
    // END
  }

  /**
   * @brief Get the value of the handle.
   * @tparam T The type of the value to be retrieved.
   * @param value The variable to store the retrieved value.
   * @param wait_for_lock If true, the method will wait for the lock to be available, else it will
   * try to get the lock without blocking.
   * @return true if the value is retrieved successfully, false otherwise.
   *
   * @note The method is thread-safe.
   * @note This method is real-time safe or non-blocking, only if wait_for_lock is set to false.
   * @note Ideal for the data types that are large in size to avoid copy during return.
   */
  template <
    typename T, typename = std::enable_if_t<
                  !std::is_same_v<std::decay_t<T>, std::shared_lock<std::shared_mutex>>>>
  [[nodiscard]] bool get_value(T & value, bool wait_for_lock) const
  {
    if (wait_for_lock)
    {
      std::shared_lock<std::shared_mutex> lock(handle_mutex_);
      return get_value(lock, value);
    }
    else
    {
      std::shared_lock<std::shared_mutex> lock(handle_mutex_, std::try_to_lock);
      return get_value(lock, value);
    }
  }

  /**
   * @brief Set the value of the handle.
   * @tparam T The type of the value to be set, or HANDLE_DATATYPE holding the handle's type,
   * e.g. from HandleDataType::cast_from_double().
   * @throws std::runtime_error if the type of the value does not match the handle's data type.
   * @param value The value to be set.
   * @param wait_for_lock If true, the method will wait for the lock to be available, else it will
   * try to get the lock without blocking.
   * @return true if the value is set successfully, false otherwise.
   *
   * @note The method is thread-safe.
   * @note This method is real-time safe or non-blocking, only if wait_for_lock is set to false.
   */
  template <typename T>
  [[nodiscard]] bool set_value(const T & value, bool wait_for_lock)
  {
    if (wait_for_lock)
    {
      std::unique_lock<std::shared_mutex> lock(handle_mutex_);
      return set_value(lock, value);
    }
    else
    {
      std::unique_lock<std::shared_mutex> lock(handle_mutex_, std::try_to_lock);
      return set_value(lock, value);
    }
  }

  /**
   * @brief Set the value of the handle.
   * @tparam T The type of the value to be set, or HANDLE_DATATYPE holding the handle's type,
   * e.g. from HandleDataType::cast_from_double().
   * @throws std::runtime_error if the type of the value does not match the handle's data type.
   * @param value The value to be set.
   * @return true if the value is set successfully, false otherwise.
   *
   * @note The method is thread-safe and non-blocking.
   * @note When different threads access the same handle at same instance, and if they are unable to
   * lock the handle to set the value, the handle returns false. If the operation is successful, the
   * handle is updated and returns true.
   */
  template <typename T>
  [[nodiscard]] bool set_value(const T & value)
  {
    std::unique_lock<std::shared_mutex> lock(handle_mutex_, std::try_to_lock);
    return set_value(lock, value);
  }

  /**
   * @brief Set the value of the handle.
   * @tparam T The type of the value to be set, or HANDLE_DATATYPE holding the handle's type,
   * e.g. from HandleDataType::cast_from_double().
   * @throws std::runtime_error if the type of the value does not match the handle's data type.
   * @param lock The lock to set the value.
   * @param value The value to be set.
   * @return true if the value is set successfully, false otherwise.
   *
   * @note The method is thread-safe and non-blocking.
   * @note When different threads access the same handle at same instance, and if they are unable to
   * lock the handle to set the value, the handle returns false. If the operation is successful, the
   * handle is updated and returns true.
   */
  template <typename T>
  [[nodiscard]] bool set_value(std::unique_lock<std::shared_mutex> & lock, const T & value)
  {
    if (!lock.owns_lock())
    {
      return false;
    }
    if constexpr (std::is_same_v<T, HANDLE_DATATYPE>)
    {
      if (value.index() != value_.index())
      {
        throw std::runtime_error(
          fmt::format(
            FMT_COMPILE("Invalid data type of the value for interface: {} expected: '{}'"),
            get_name(), data_type_.to_string()));
      }
    }
    else if (!std::holds_alternative<T>(value_))
    {
      throw std::runtime_error(
        fmt::format(
          FMT_COMPILE("Invalid data type: '{}' access for interface: {} expected: '{}'"),
          get_type_name<T>(), get_name(), data_type_.to_string()));
    }
    value_ = value;
    return true;
  }

  std::shared_mutex & get_mutex() const { return handle_mutex_; }

  HandleDataType get_data_type() const { return data_type_; }

  /// Returns true if the handle data type can be casted to double.
  bool is_castable_to_double() const { return data_type_.is_castable_to_double(); }

  bool is_valid() const { return !std::holds_alternative<std::monostate>(value_); }

protected:
  /**
   * @brief Get the value of the handle.
   * @tparam T The type of the value to be retrieved.
   * @param lock The lock to access the value.
   * @param value The variable to store the retrieved value.
   * @return true if the value is retrieved successfully, false otherwise.
   * @note The method is thread-safe and non-blocking.
   * @note Ideal for the data types that are large in size to avoid copy during return.
   */
  template <typename T>
  [[nodiscard]] bool get_value(std::shared_lock<std::shared_mutex> & lock, T & value) const
  {
    if (!lock.owns_lock())
    {
      return false;
    }
    // BEGIN (Handle export change): for backward compatibility
    // TODO(saikishor) get value_ if old functionality is removed
    if constexpr (std::is_same_v<T, double>)
    {
      switch (data_type_)
      {
        case HandleDataType::DOUBLE:
          value = std::get<double>(value_);
          return true;
        case HandleDataType::BOOL:
          // TODO(christophfroehlich): replace with RCLCPP_WARN_ONCE once
          // https://github.com/ros2/rclcpp/issues/2587
          // is fixed
          if (!notified_)
          {
            RCLCPP_WARN(
              rclcpp::get_logger(get_name()),
              "Casting bool to double for interface: %s. Better use get_optional<bool>().",
              get_name().c_str());
            notified_ = true;
          }
          value = static_cast<double>(std::get<bool>(value_));
          return true;
        case HandleDataType::FLOAT32:  // fallthrough
        case HandleDataType::UINT8:    // fallthrough
        case HandleDataType::INT8:     // fallthrough
        case HandleDataType::UINT16:   // fallthrough
        case HandleDataType::INT16:    // fallthrough
        case HandleDataType::UINT32:   // fallthrough
        case HandleDataType::INT32:    // fallthrough
        case HandleDataType::UINT64:   // fallthrough
        case HandleDataType::INT64:    // fallthrough
          throw std::runtime_error(
            fmt::format(
              FMT_COMPILE(
                "Data type: '{}' will not be casted to double for interface: {}. Use "
                "get_optional<{}>() instead."),
              data_type_.to_string(), get_name(), data_type_.to_string()));
        default:
          throw std::runtime_error(
            fmt::format(
              FMT_COMPILE("Data type: '{}' cannot be casted to double for interface: {}"),
              data_type_.to_string(), get_name()));
      }
    }
    try
    {
      value = std::get<T>(value_);
      return true;
    }
    catch (const std::bad_variant_access & err)
    {
      throw std::runtime_error(
        fmt::format(
          FMT_COMPILE("Invalid data type: '{}' access for interface: {} expected: '{}'"),
          get_type_name<T>(), get_name(), data_type_.to_string()));
    }
  }

private:
  void copy(const Handle & other) noexcept
  {
    std::scoped_lock lock(other.handle_mutex_, handle_mutex_);
    prefix_name_ = other.prefix_name_;
    interface_name_ = other.interface_name_;
    handle_name_ = other.handle_name_;
    value_ = other.value_;
    data_type_ = other.data_type_;
  }

  void swap(Handle & first, Handle & second) noexcept
  {
    std::scoped_lock lock(first.handle_mutex_, second.handle_mutex_);
    std::swap(first.prefix_name_, second.prefix_name_);
    std::swap(first.interface_name_, second.interface_name_);
    std::swap(first.handle_name_, second.handle_name_);
    std::swap(first.value_, second.value_);
    std::swap(first.data_type_, second.data_type_);
  }

protected:
  /// @note The methods copy and swap need to be updated, if new members are added.
  std::string prefix_name_;
  std::string interface_name_;
  std::string handle_name_;
  HANDLE_DATATYPE value_ = std::monostate{};
  HandleDataType data_type_ = HandleDataType::DOUBLE;
  // END
  mutable std::shared_mutex handle_mutex_;

private:
  // TODO(christophfroehlich): remove once
  // https://github.com/ros2/rclcpp/issues/2587
  // is fixed
  mutable bool notified_ = false;
};

class StateInterface : public Handle
{
public:
  explicit StateInterface(const InterfaceDescription & interface_description)
  : Handle(interface_description)
  {
  }

  void registerIntrospection() const
  {
    if (!is_valid())
    {
      RCLCPP_WARN(
        rclcpp::get_logger(get_name()),
        "Cannot register state introspection for state interface: %s without a valid value "
        "pointer or initialized value.",
        get_name().c_str());
      return;
    }
    if (data_type_.is_castable_to_double())
    {
      std::function<double()> f = [this]() { return data_type_.cast_to_double(value_); };
      DEFAULT_REGISTER_ROS2_CONTROL_INTROSPECTION("state_interface." + get_name(), f);
    }
  }

  void unregisterIntrospection() const
  {
    if (is_valid() && (data_type_.is_castable_to_double()))
    {
      DEFAULT_UNREGISTER_ROS2_CONTROL_INTROSPECTION("state_interface." + get_name());
    }
  }

  StateInterface(const StateInterface & other) = default;

  StateInterface(StateInterface && other) = default;

  using Handle::Handle;

  using SharedPtr = std::shared_ptr<StateInterface>;
  using ConstSharedPtr = std::shared_ptr<const StateInterface>;
};

class CommandInterface : public Handle
{
public:
  explicit CommandInterface(const InterfaceDescription & interface_description)
  : Handle(interface_description)
  {
  }
  /// CommandInterface copy constructor is actively deleted.
  /**
   * Command interfaces are having a unique ownership and thus
   * can't be copied in order to avoid simultaneous writes to
   * the same resource.
   */
  CommandInterface(const CommandInterface & other) = delete;

  CommandInterface(CommandInterface && other) noexcept
  : Handle(std::move(other)),
    is_command_limited_(other.is_command_limited_.load()),
    on_set_command_limiter_(std::move(other.on_set_command_limiter_))
  {
  }

  void set_on_set_command_limiter(std::function<double(double, bool &)> on_set_command_limiter)
  {
    on_set_command_limiter_ = on_set_command_limiter;
  }

  /// A setter for the value of the command interface that triggers the limiter.
  /**
   * @param value The value to be set.
   * @return True if the value was set successfully, false otherwise.
   */
  template <typename T>
  [[nodiscard]] bool set_limited_value(const T & value)
  {
    if constexpr (std::is_same_v<T, double>)
    {
      // The limiter writes to a local flag that is then published atomically, as the flag is
      // read concurrently by the introspection sampler and is_limited() outside handle_mutex_
      bool is_limited = false;
      const double limited_value = on_set_command_limiter_(value, is_limited);
      is_command_limited_.store(is_limited, std::memory_order_relaxed);
      return set_value(limited_value);
    }
    else if constexpr (std::is_same_v<T, HANDLE_DATATYPE>)
    {
      // a double must not bypass the limiter by being wrapped in the variant
      if (const auto * double_value = std::get_if<double>(&value))
      {
        return set_limited_value(*double_value);
      }
      return set_value(value);
    }
    else
    {
      return set_value(value);
    }
  }

  /// Returns whether the last value set through set_limited_value() was limited.
  /**
   * @note The method is thread-safe and non-blocking.
   */
  bool is_limited() const { return is_command_limited_.load(std::memory_order_relaxed); }

  void registerIntrospection() const
  {
    if (!is_valid())
    {
      RCLCPP_WARN(
        rclcpp::get_logger(get_name()),
        "Cannot register command introspection for command interface: %s without a valid value "
        "pointer or initialized value.",
        get_name().c_str());
      return;
    }
    if (data_type_.is_castable_to_double())
    {
      std::function<double()> f = [this]() { return data_type_.cast_to_double(value_); };
      DEFAULT_REGISTER_ROS2_CONTROL_INTROSPECTION("command_interface." + get_name(), f);
      std::function<bool()> is_limited_fn = [this]() { return is_limited(); };
      DEFAULT_REGISTER_ROS2_CONTROL_INTROSPECTION(
        "command_interface." + get_name() + ".is_limited", is_limited_fn);
    }
  }

  void unregisterIntrospection() const
  {
    if (is_valid() && data_type_.is_castable_to_double())
    {
      DEFAULT_UNREGISTER_ROS2_CONTROL_INTROSPECTION("command_interface." + get_name());
      DEFAULT_UNREGISTER_ROS2_CONTROL_INTROSPECTION(
        "command_interface." + get_name() + ".is_limited");
    }
  }

  using Handle::Handle;

  using SharedPtr = std::shared_ptr<CommandInterface>;

private:
  std::atomic<bool> is_command_limited_ = false;
  std::function<double(double, bool &)> on_set_command_limiter_ =
    [](double value, bool & is_limited)
  {
    is_limited = false;
    return value;
  };
};

}  // namespace hardware_interface

#endif  // HARDWARE_INTERFACE__HANDLE_HPP_
