# Copyright 2026 Jeet Pratap Singh Rajput
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import argparse
import unittest

from rclpy.duration import Duration

from ros2controlcli.verb.switch_controllers import SwitchControllersVerb


class TestSwitchControllers(unittest.TestCase):
    def setUp(self):
        self.parser = argparse.ArgumentParser()
        SwitchControllersVerb().add_arguments(self.parser, "switch_controllers")

    def test_switch_timeout_default_is_float(self):
        args = self.parser.parse_args([])
        self.assertEqual(args.switch_timeout, 5.0)
        self.assertIsInstance(args.switch_timeout, float)

    def test_switch_timeout_parses_numeric_value(self):
        for raw, expected in [("10", 10.0), ("2.5", 2.5)]:
            with self.subTest(raw=raw):
                args = self.parser.parse_args(["--switch-timeout", raw])
                self.assertEqual(args.switch_timeout, expected)
                self.assertIsInstance(args.switch_timeout, float)
                self.assertEqual(
                    Duration(seconds=args.switch_timeout).nanoseconds,
                    int(expected * 1e9),
                )

    def test_switch_timeout_rejects_non_numeric_value(self):
        with self.assertRaises(SystemExit):
            self.parser.parse_args(["--switch-timeout", "abc"])
