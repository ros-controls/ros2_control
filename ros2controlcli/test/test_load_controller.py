# Copyright 2027 ROS-Control Development Team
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

from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import SwitchController

from ros2controlcli.verb import load_controller as load_controller_module
from ros2controlcli.verb.load_controller import LoadControllerVerb


class TestLoadController(unittest.TestCase):
    def _make_args(self, set_state):
        return SimpleNamespace(
            controller_name="ctrl_1",
            param_file=None,
            set_state=set_state,
            controller_manager="controller_manager",
        )

    def _call_main(
        self,
        args,
        controllers,
        switch_ok=True,
        switch_message="",
        controllers_after_switch=None,
    ):
        node = MagicMock()
        node.get_namespace.return_value = "/"
        switch_response = MagicMock(ok=switch_ok, message=switch_message)
        configure_response = MagicMock(ok=True)

        with (
            patch.object(load_controller_module, "NodeStrategy") as strategy_cls,
            patch.object(load_controller_module, "list_controllers") as list_mock,
            patch.object(load_controller_module, "load_controller") as load_mock,
            patch.object(load_controller_module, "configure_controller") as configure_mock,
            patch.object(load_controller_module, "switch_controllers") as switch_mock,
            patch.object(
                load_controller_module, "set_controller_parameters_from_param_files"
            ) as set_params_mock,
            patch("builtins.print") as print_mock,
        ):
            strategy_cls.return_value.direct_node.__enter__.return_value = node
            if controllers_after_switch is None:
                list_mock.return_value.controller = controllers
            else:
                list_mock.side_effect = [
                    MagicMock(controller=controllers),
                    MagicMock(controller=controllers_after_switch),
                ]
            switch_mock.return_value = switch_response
            configure_mock.return_value = configure_response
            rc = LoadControllerVerb().main(args=args)

        return (
            rc,
            switch_mock,
            configure_mock,
            load_mock,
            set_params_mock,
            print_mock,
            node,
        )

    def test_set_state_inactive_deactivates_active_controller(self):
        args = self._make_args("inactive")
        controllers = [ControllerState(name="ctrl_1", state="active")]
        rc, switch_mock, configure_mock, load_mock, _, print_mock, node = self._call_main(
            args,
            controllers,
            controllers_after_switch=[ControllerState(name="ctrl_1", state="inactive")],
        )

        self.assertEqual(rc, 0)
        configure_mock.assert_not_called()
        load_mock.assert_not_called()
        switch_mock.assert_called_once_with(
            node,
            "controller_manager",
            ["ctrl_1"],
            [],
            SwitchController.Request.STRICT,
            True,
            5.0,
        )
        printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
        self.assertIn("into state inactive", printed)

    def test_set_state_inactive_reports_deactivation_failure(self):
        args = self._make_args("inactive")
        controllers = [ControllerState(name="ctrl_1", state="active")]
        rc, switch_mock, _, _, _, print_mock, node = self._call_main(
            args, controllers, switch_ok=False
        )

        switch_mock.assert_called_once_with(
            node,
            "controller_manager",
            ["ctrl_1"],
            [],
            SwitchController.Request.STRICT,
            True,
            5.0,
        )
        self.assertEqual(rc, 1)
        printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
        self.assertIn("Error deactivating controller", printed)
        self.assertNotIn("Successfully loaded controller", printed)

    def test_set_state_inactive_fails_when_blocked_by_preceding_controller(self):
        args = self._make_args("inactive")
        controllers = [ControllerState(name="ctrl_1", state="active")]
        rc, switch_mock, _, _, _, print_mock, node = self._call_main(
            args,
            controllers,
            switch_ok=False,
            switch_message=(
                "Unable to deactivate controller with name 'ctrl_1' because preceding "
                "controller with name 'leader' is currently active and will not be deactivated."
            ),
        )

        switch_mock.assert_called_once_with(
            node,
            "controller_manager",
            ["ctrl_1"],
            [],
            SwitchController.Request.STRICT,
            True,
            5.0,
        )
        self.assertEqual(rc, 1)
        printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
        self.assertIn("Error deactivating controller", printed)
        self.assertNotIn("Successfully loaded controller", printed)

    def test_set_state_inactive_fails_when_controller_not_inactive_after_switch(self):
        for state in ("unconfigured", "finalized"):
            with self.subTest(state=state):
                args = self._make_args("inactive")
                controllers = [ControllerState(name="ctrl_1", state="active")]
                rc, switch_mock, _, _, _, print_mock, node = self._call_main(
                    args,
                    controllers,
                    controllers_after_switch=[ControllerState(name="ctrl_1", state=state)],
                )

                switch_mock.assert_called_once_with(
                    node,
                    "controller_manager",
                    ["ctrl_1"],
                    [],
                    SwitchController.Request.STRICT,
                    True,
                    5.0,
                )
                self.assertEqual(rc, 1)
                printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
                self.assertIn("Error deactivating controller", printed)
                self.assertNotIn("Successfully loaded controller", printed)

    def test_set_state_inactive_keeps_already_inactive_controller(self):
        args = self._make_args("inactive")
        controllers = [ControllerState(name="ctrl_1", state="inactive")]
        rc, switch_mock, configure_mock, _, _, print_mock, _ = self._call_main(args, controllers)

        self.assertEqual(rc, 0)
        configure_mock.assert_not_called()
        switch_mock.assert_not_called()
        printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
        self.assertIn("into state inactive", printed)

    def test_set_state_inactive_configures_unconfigured_controller(self):
        args = self._make_args("inactive")
        controllers = [ControllerState(name="ctrl_1", state="unconfigured")]
        rc, switch_mock, configure_mock, _, _, print_mock, node = self._call_main(
            args, controllers
        )

        self.assertEqual(rc, 0)
        configure_mock.assert_called_once_with(node, "controller_manager", "ctrl_1")
        switch_mock.assert_not_called()
        printed = " ".join(str(call.args[0]) for call in print_mock.call_args_list)
        self.assertIn("into state inactive", printed)


if __name__ == "__main__":
    unittest.main()
