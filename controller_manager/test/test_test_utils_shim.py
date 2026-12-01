# Copyright 2026 ros2_control Development Team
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

import importlib.abc
import inspect
import subprocess
import sys
import unittest
from unittest import mock

import controller_manager_testing.test_utils

# signatures of controller_manager.test_utils before it moved to controller_manager_testing
SIGNATURES = {
    "check_controllers_running": "(node, cnames, namespace='', state='active', timeout=10.0)",
    "check_if_js_published": "(topic, joint_names)",
    "check_node_running": "(node, node_name, timeout=5.0)",
}

# launch_testing_ros is installed in every ros_core based CI image, so only this catches a
# runtime module that starts importing it again
RUNTIME_IMPORTS = """
import sys
import controller_manager
import controller_manager.hardware_spawner
import controller_manager.launch_utils
import controller_manager.spawner
import controller_manager.unspawner
test_only = {"controller_manager_testing", "launch_testing", "launch_testing_ros", "pytest"}
loaded = sorted(
    m for m in sys.modules if m.split(".")[0] in test_only or m == "controller_manager.test_utils"
)
assert not loaded, loaded
"""


class HideControllerManagerTesting(importlib.abc.MetaPathFinder):
    """Behaves as if controller_manager_testing was not installed."""

    def find_spec(self, name, path=None, target=None):
        if name.split(".")[0] == "controller_manager_testing":
            raise ModuleNotFoundError(f"No module named '{name}'", name=name)
        return None


class TestTestUtilsShim(unittest.TestCase):
    def setUp(self):
        sys.modules.pop("controller_manager.test_utils", None)

    def test_reexports_with_future_warning(self):
        with self.assertWarns(FutureWarning) as warning:
            import controller_manager.test_utils
        self.assertIn(
            "<test_depend>controller_manager_testing</test_depend>", str(warning.warning)
        )
        self.assertEqual(sorted(controller_manager.test_utils.__all__), sorted(SIGNATURES))
        for name, signature in SIGNATURES.items():
            function = getattr(controller_manager.test_utils, name)
            # check_controllers_running is wrapped to keep raising ServiceNotFoundError
            if name != "check_controllers_running":
                self.assertIs(function, getattr(controller_manager_testing.test_utils, name))
            self.assertEqual(str(inspect.signature(function)), signature)

    def unreachable_node(self):
        node = mock.Mock()
        node.get_node_names_and_namespaces.return_value = [("ctrl", "/")]
        node.resolve_service_name.return_value = "/controller_manager/list_controllers"
        client = node.create_client.return_value
        client.srv_name = "/controller_manager/list_controllers"
        client.service_is_ready.return_value = False
        client.wait_for_service.return_value = False
        return node

    def test_unreachable_service_raises_service_not_found_error(self):
        from controller_manager.controller_manager_services import ServiceNotFoundError

        with self.assertWarns(FutureWarning):
            import controller_manager.test_utils
        # goes through the real controller_manager_testing code, so its message is pinned
        with self.assertRaisesRegex(
            ServiceNotFoundError,
            "^Could not contact service /controller_manager/list_controllers$",
        ):
            controller_manager.test_utils.check_controllers_running(
                self.unreachable_node(), ["ctrl"]
            )
        with self.assertRaises(RuntimeError):
            controller_manager_testing.test_utils.check_controllers_running(
                self.unreachable_node(), ["ctrl"]
            )

    def test_other_runtime_errors_are_not_converted(self):
        with self.assertWarns(FutureWarning):
            import controller_manager.test_utils
        error = RuntimeError("Could not successfully call service x after 3 attempts.")
        with mock.patch.object(
            controller_manager_testing.test_utils, "_list_controllers", side_effect=error
        ):
            with self.assertRaises(RuntimeError) as raised:
                controller_manager.test_utils.check_controllers_running(
                    self.unreachable_node(), ["ctrl"]
                )
        self.assertIs(raised.exception, error)

    def test_hint_when_controller_manager_testing_is_not_installed(self):
        with mock.patch.dict(sys.modules), mock.patch.object(
            sys, "meta_path", [HideControllerManagerTesting(), *sys.meta_path]
        ):
            for module in [m for m in sys.modules if m.startswith("controller_manager_testing")]:
                del sys.modules[module]
            with self.assertRaises(ModuleNotFoundError) as error:
                import controller_manager.test_utils  # noqa: F401
        self.assertEqual(error.exception.name, "controller_manager_testing")
        self.assertIn(
            "<test_depend>controller_manager_testing</test_depend>", str(error.exception)
        )

    def test_hint_when_controller_manager_testing_test_utils_is_missing(self):
        with mock.patch.dict(sys.modules, {"controller_manager_testing.test_utils": None}):
            with self.assertRaisesRegex(
                ModuleNotFoundError, "<test_depend>controller_manager_testing</test_depend>"
            ):
                import controller_manager.test_utils  # noqa: F401

    def test_other_missing_module_is_not_masked(self):
        with mock.patch.dict(sys.modules):
            del sys.modules["controller_manager_testing.test_utils"]
            sys.modules["launch_testing_ros"] = None
            with self.assertRaises(ModuleNotFoundError) as error:
                import controller_manager.test_utils  # noqa: F401
        self.assertEqual(error.exception.name, "launch_testing_ros")
        self.assertNotIn("test_depend", str(error.exception))

    def test_warning_is_shown_by_default(self):
        # DeprecationWarning would be hidden by the default filters, e.g., under launch_test
        result = self.run_python("-c", "import controller_manager.test_utils")
        self.assertIn("<string>:1: FutureWarning: controller_manager.test_utils", result.stderr)

    def test_runtime_modules_do_not_load_test_packages(self):
        self.run_python("-c", RUNTIME_IMPORTS)

    def run_python(self, *args):
        result = subprocess.run([sys.executable, *args], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        return result
