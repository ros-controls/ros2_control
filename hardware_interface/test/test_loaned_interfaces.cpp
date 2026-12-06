// Copyright 2026 ros2_control Development Team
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

#include <memory>
#include <string>

#include "gmock/gmock.h"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"

using hardware_interface::CommandInterface;
using hardware_interface::InterfaceDescription;
using hardware_interface::InterfaceInfo;
using hardware_interface::LoanedCommandInterface;
using hardware_interface::LoanedStateInterface;
using hardware_interface::StateInterface;

namespace
{
InterfaceDescription make_description(const std::string & prefix, const std::string & name)
{
  InterfaceInfo info{};
  info.name = name;
  info.data_type = "double";
  return InterfaceDescription(prefix, info);
}
}  // namespace

TEST(TestLoanedInterfaces, command_interface_without_alias_reports_handle_names)
{
  auto handle = std::make_shared<CommandInterface>(make_description("joint1", "torque"));
  LoanedCommandInterface loan(handle);
  EXPECT_EQ(loan.get_name(), "joint1/torque");
  EXPECT_EQ(loan.get_prefix_name(), "joint1");
  EXPECT_EQ(loan.get_interface_name(), "torque");
  EXPECT_EQ(loan.get_handle_name(), "joint1/torque");
}

TEST(TestLoanedInterfaces, command_interface_with_alias_reports_alias_and_writes_handle)
{
  auto handle = std::make_shared<CommandInterface>(make_description("joint1", "torque"));
  LoanedCommandInterface loan(handle, "joint1/effort", nullptr);
  EXPECT_EQ(loan.get_name(), "joint1/effort");
  EXPECT_EQ(loan.get_prefix_name(), "joint1");
  EXPECT_EQ(loan.get_interface_name(), "effort");
  EXPECT_EQ(loan.get_handle_name(), "joint1/torque");

  ASSERT_TRUE(loan.set_value(3.5));
  EXPECT_DOUBLE_EQ(handle->get_optional().value(), 3.5);
  EXPECT_DOUBLE_EQ(loan.get_optional().value(), 3.5);
}

TEST(TestLoanedInterfaces, alias_prefix_splits_at_last_slash)
{
  auto handle = std::make_shared<CommandInterface>(make_description("joint1", "torque"));
  LoanedCommandInterface loan(handle, "pid/joint1/effort", nullptr);
  EXPECT_EQ(loan.get_prefix_name(), "pid/joint1");
  EXPECT_EQ(loan.get_interface_name(), "effort");
}

TEST(TestLoanedInterfaces, state_interface_with_alias_reports_alias_and_reads_handle)
{
  auto handle = std::make_shared<StateInterface>(make_description("joint1", "torque"));
  ASSERT_TRUE(handle->set_value(1.5));
  LoanedStateInterface loan(handle, "joint1/effort", nullptr);
  EXPECT_EQ(loan.get_name(), "joint1/effort");
  EXPECT_EQ(loan.get_prefix_name(), "joint1");
  EXPECT_EQ(loan.get_interface_name(), "effort");
  EXPECT_EQ(loan.get_handle_name(), "joint1/torque");
  EXPECT_DOUBLE_EQ(loan.get_optional().value(), 1.5);
}

TEST(TestLoanedInterfaces, deleter_runs_with_alias)
{
  auto handle = std::make_shared<StateInterface>(make_description("joint1", "torque"));
  bool released = false;
  {
    LoanedStateInterface loan(handle, "joint1/effort", [&released]() { released = true; });
  }
  EXPECT_TRUE(released);
}

TEST(TestLoanedInterfaces, alias_equal_to_handle_name_keeps_handle_prefix)
{
  // reference interfaces of chained controllers have a prefix without the joint name
  auto handle = std::make_shared<CommandInterface>(make_description("pid", "joint1/effort"));
  LoanedCommandInterface loan(handle, "pid/joint1/effort", nullptr);
  EXPECT_EQ(loan.get_prefix_name(), "pid");
  EXPECT_EQ(loan.get_interface_name(), "joint1/effort");
}
